// encoder.c — SteadyDrive HAL: quadrature encoder on the motor (FIT0186)
//
// Encoder A → level shifter → header pin 15 = GPIO22 = gpiochip2 line 41
// Encoder B → level shifter → header pin 16 = GPIO23 = gpiochip1 line 7
//
// The two lines are on different gpiochips, so each gets its own libgpiod
// request. A thread polls both, merges their edge events by kernel
// timestamp so the A/B sequence is decoded in true order, and every
// ENCODER_SPEED_PERIOD_MS turns the count change into RPM.

#include "hal/encoder.h"

#include <gpiod.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

// ---------------- configuration ----------------

#define ENC_A_CHIP  "/dev/gpiochip2"
#define ENC_A_LINE  41
#define ENC_B_CHIP  "/dev/gpiochip1"
#define ENC_B_LINE  7

// Counts per output-shaft revolution with full 4x quadrature decoding.
// DFRobot lists 16 per motor revolution (per channel) and a 43.8:1 gearbox:
// 16 x 4 x 43.8 = 2803.2. MEASURE IT: turn the output shaft exactly one
// turn with test/encoder_demo and put the real number here.
#define ENCODER_COUNTS_PER_REV  2803.2f

// If the motor spins the "wrong" way for your setup, flip this to -1.
#define ENCODER_DIRECTION       1    // 2026-11-30: encoder_phase with healthy A/B: forward power → raw +1032 counts
                                     // (the earlier -1 was set while A and B were shorted together)

#define ENCODER_SPEED_PERIOD_MS 10       // speed update rate (100 Hz)
#define ENCODER_FILTER_ALPHA    0.3f     // 0..1, higher = less smoothing
#define BUF_EVENTS              64
// SCHED_FIFO priority, highest in the program: at 249 RPM each channel has an
// edge every ~170 µs, and the kernel only buffers a few ms of them. If this
// thread is held off longer, edges are lost and the count can go backwards.
#define ENCODER_THREAD_PRIORITY 80

// ---------------- internal state ----------------

typedef struct {
    struct gpiod_chip *chip;
    struct gpiod_line_request *req;
    struct gpiod_edge_event_buffer *buf;
    unsigned int line;
} EncLine;

typedef struct {
    uint64_t ts;
    int which;   // 0 = A, 1 = B
    int level;   // 1 = now high
} Edge;

static const int QUAD_TABLE[16] = {
     0, -1, +1,  0,
    +1,  0,  0, -1,
    -1,  0,  0, +1,
     0, +1, -1,  0
};

static EncLine s_a, s_b;
static pthread_t s_thread;
static bool s_running = false;
static volatile bool s_stop = false;

static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER;
static long  s_count = 0;
static long  s_missed = 0;
static float s_rpm = 0.0f;
static float s_rawRpm = 0.0f;
static struct timespec s_lastChange;

// ---------------- helpers ----------------

static double ts_diff_s(const struct timespec *a, const struct timespec *b)
{
    return (double)(a->tv_sec - b->tv_sec) + (double)(a->tv_nsec - b->tv_nsec) / 1e9;
}

static int open_line(EncLine *e, const char *chip_path, unsigned int line, const char *name)
{
    memset(e, 0, sizeof *e);
    e->line = line;
    e->chip = gpiod_chip_open(chip_path);
    if (!e->chip) { fprintf(stderr, "encoder: open %s: ", chip_path); perror(""); return -1; }

    struct gpiod_line_settings *s = gpiod_line_settings_new();
    struct gpiod_line_config *lc = gpiod_line_config_new();
    struct gpiod_request_config *rc = gpiod_request_config_new();
    int ok = s && lc && rc;

    if (ok) {
        gpiod_line_settings_set_direction(s, GPIOD_LINE_DIRECTION_INPUT);
        gpiod_line_settings_set_edge_detection(s, GPIOD_LINE_EDGE_BOTH);
        gpiod_line_settings_set_event_clock(s, GPIOD_LINE_CLOCK_MONOTONIC);
        ok = gpiod_line_config_add_line_settings(lc, &line, 1, s) == 0;
    }
    if (ok) {
        gpiod_request_config_set_consumer(rc, name);
        e->req = gpiod_chip_request_lines(e->chip, rc, lc);
        ok = e->req != NULL;
        if (!ok) { fprintf(stderr, "encoder: request %s line %u: ", chip_path, line); perror(""); }
    }
    if (ok) {
        e->buf = gpiod_edge_event_buffer_new(BUF_EVENTS);
        ok = e->buf != NULL;
    }

    if (rc) gpiod_request_config_free(rc);
    if (lc) gpiod_line_config_free(lc);
    if (s)  gpiod_line_settings_free(s);
    return ok ? 0 : -1;
}

static void close_line(EncLine *e)
{
    if (e->buf)  gpiod_edge_event_buffer_free(e->buf);
    if (e->req)  gpiod_line_request_release(e->req);
    if (e->chip) gpiod_chip_close(e->chip);
    memset(e, 0, sizeof *e);
}

static int drain(EncLine *e, int which, Edge *out)
{
    int n = gpiod_line_request_read_edge_events(e->req, e->buf, BUF_EVENTS);
    if (n < 0) return -1;
    for (int i = 0; i < n; i++) {
        struct gpiod_edge_event *ev = gpiod_edge_event_buffer_get_event(e->buf, i);
        out[i].ts = gpiod_edge_event_get_timestamp_ns(ev);
        out[i].which = which;
        out[i].level = gpiod_edge_event_get_event_type(ev) == GPIOD_EDGE_EVENT_RISING_EDGE;
    }
    return n;
}

// ---------------- thread ----------------

static void *encoder_thread(void *arg)
{
    (void)arg;

    int a = gpiod_line_request_get_value(s_a.req, s_a.line) == GPIOD_LINE_VALUE_ACTIVE;
    int b = gpiod_line_request_get_value(s_b.req, s_b.line) == GPIOD_LINE_VALUE_ACTIVE;
    int prev = (a << 1) | b;

    struct pollfd fds[2] = {
        { .fd = gpiod_line_request_get_fd(s_a.req), .events = POLLIN },
        { .fd = gpiod_line_request_get_fd(s_b.req), .events = POLLIN },
    };

    struct timespec windowStart, now;
    clock_gettime(CLOCK_MONOTONIC, &windowStart);
    long windowStartCount = 0;
    bool firstWindow = true;

    while (!s_stop) {
        // Wait at most until the end of the current speed window.
        clock_gettime(CLOCK_MONOTONIC, &now);
        int elapsedMs = (int)(ts_diff_s(&now, &windowStart) * 1000.0);
        int timeout = ENCODER_SPEED_PERIOD_MS - elapsedMs;
        if (timeout < 0) timeout = 0;

        int ret = poll(fds, 2, timeout);
        if (ret < 0) continue;   // interrupted; loop re-checks s_stop

        if (ret > 0) {
            Edge ea[BUF_EVENTS], eb[BUF_EVENTS];
            int na = 0, nb = 0;
            if (fds[0].revents & POLLIN) na = drain(&s_a, 0, ea);
            if (fds[1].revents & POLLIN) nb = drain(&s_b, 1, eb);
            if (na < 0) na = 0;
            if (nb < 0) nb = 0;

            long delta = 0, missed = 0;
            int i = 0, j = 0;
            while (i < na || j < nb) {
                Edge *e;
                if (j >= nb || (i < na && ea[i].ts <= eb[j].ts)) e = &ea[i++];
                else                                              e = &eb[j++];

                if (e->which == 0) a = e->level; else b = e->level;
                int state = (a << 1) | b;
                int step = QUAD_TABLE[(prev << 2) | state];
                if (step == 0 && state != prev) missed++;
                delta += step;
                prev = state;
            }

            if (delta != 0 || missed != 0) {
                pthread_mutex_lock(&s_lock);
                s_count += ENCODER_DIRECTION * delta;
                s_missed += missed;
                if (delta != 0) clock_gettime(CLOCK_MONOTONIC, &s_lastChange);
                pthread_mutex_unlock(&s_lock);
            }
        }

        // Speed update at the end of each window.
        clock_gettime(CLOCK_MONOTONIC, &now);
        double dt = ts_diff_s(&now, &windowStart);
        if (dt * 1000.0 >= ENCODER_SPEED_PERIOD_MS) {
            pthread_mutex_lock(&s_lock);
            long countNow = s_count;
            long d = countNow - windowStartCount;
            float raw = (float)((double)d / ENCODER_COUNTS_PER_REV / dt * 60.0);
            s_rawRpm = raw;
            if (firstWindow) { s_rpm = raw; firstWindow = false; }
            else             s_rpm += ENCODER_FILTER_ALPHA * (raw - s_rpm);
            pthread_mutex_unlock(&s_lock);

            windowStart = now;
            windowStartCount = countNow;
        }
    }
    return NULL;
}

// ---------------- public API ----------------

int encoder_init(void)
{
    if (s_running) return 0;

    if (open_line(&s_a, ENC_A_CHIP, ENC_A_LINE, "steadydrive-encA") < 0 ||
        open_line(&s_b, ENC_B_CHIP, ENC_B_LINE, "steadydrive-encB") < 0) {
        close_line(&s_a);
        close_line(&s_b);
        return -1;
    }

    pthread_mutex_lock(&s_lock);
    s_count = 0;
    s_missed = 0;
    s_rpm = 0.0f;
    s_rawRpm = 0.0f;
    clock_gettime(CLOCK_MONOTONIC, &s_lastChange);
    pthread_mutex_unlock(&s_lock);

    s_stop = false;
    if (pthread_create(&s_thread, NULL, encoder_thread, NULL) != 0) {
        perror("encoder: pthread_create");
        close_line(&s_a);
        close_line(&s_b);
        return -1;
    }
    struct sched_param sp = { .sched_priority = ENCODER_THREAD_PRIORITY };
    pthread_setschedparam(s_thread, SCHED_FIFO, &sp);   // best effort: needs root
    s_running = true;
    return 0;
}

void encoder_cleanup(void)
{
    if (!s_running) return;
    s_stop = true;
    pthread_join(s_thread, NULL);   // poll() times out within one speed period
    close_line(&s_a);
    close_line(&s_b);
    s_running = false;
}

long encoder_getCount(void)
{
    pthread_mutex_lock(&s_lock);
    long c = s_count;
    pthread_mutex_unlock(&s_lock);
    return c;
}

void encoder_resetCount(void)
{
    pthread_mutex_lock(&s_lock);
    s_count = 0;
    pthread_mutex_unlock(&s_lock);
}

float encoder_getRpm(void)
{
    pthread_mutex_lock(&s_lock);
    float r = s_rpm;
    pthread_mutex_unlock(&s_lock);
    return r;
}

float encoder_getRawRpm(void)
{
    pthread_mutex_lock(&s_lock);
    float r = s_rawRpm;
    pthread_mutex_unlock(&s_lock);
    return r;
}

long encoder_getMissedSteps(void)
{
    pthread_mutex_lock(&s_lock);
    long m = s_missed;
    pthread_mutex_unlock(&s_lock);
    return m;
}

bool encoder_isStalled(int ms)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    pthread_mutex_lock(&s_lock);
    double idle = ts_diff_s(&now, &s_lastChange);
    pthread_mutex_unlock(&s_lock);
    return idle * 1000.0 > ms;
}
