// test_encoder_v2.c — SteadyDrive, Member 2 (motor and speed)
//
// Encoder test for libgpiod v2 (Debian 13 "trixie" on the BeagleY-AI).
// Turn the motor's output shaft BY HAND and watch the count change.
// No motor driver or 12V needed.
//
// Encoder A and B may be on DIFFERENT gpiochips (on your board GPIO22 is on
// gpiochip2 and GPIO23 on gpiochip1), so each line gets its own request.
// Events from both are merged in timestamp order before decoding, so the
// quadrature sequence stays correct.
//
// Build on the board:  gcc -O2 -Wall -o test_encoder test_encoder_v2.c -lgpiod
// Run:                 sudo ./test_encoder          (Ctrl+C to quit)
//
// Find chip/line with:  gpioinfo GPIO22   and   gpioinfo GPIO23

#include <gpiod.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

// From your gpioinfo output:
//   gpiochip2 41 "GPIO22"   → header pin 15 → encoder A (yellow, via LV1)
//   gpiochip1 7  "GPIO23"   → header pin 16 → encoder B (white,  via LV2)
#define ENC_A_CHIP  "/dev/gpiochip2"
#define ENC_A_LINE  41
#define ENC_B_CHIP  "/dev/gpiochip1"
#define ENC_B_LINE  7

#define PRINT_MS    100
#define BUF_EVENTS  64

static volatile sig_atomic_t stop = 0;
static void on_signal(int sig) { (void)sig; stop = 1; }

// index = (previous AB << 2) | current AB  →  +1, -1, or 0 (no change / skipped state)
static const int QUAD_TABLE[16] = {
     0, -1, +1,  0,
    +1,  0,  0, -1,
    -1,  0,  0, +1,
     0, +1, -1,  0
};

typedef struct {
    struct gpiod_chip *chip;
    struct gpiod_line_request *req;
    struct gpiod_edge_event_buffer *buf;
    unsigned int line;
} EncLine;

typedef struct {
    uint64_t ts;    // kernel timestamp, ns
    int which;      // 0 = A, 1 = B
    int level;      // 1 = rising (now high), 0 = falling (now low)
} Edge;

static int open_line(EncLine *e, const char *chip_path, unsigned int line, const char *name)
{
    e->line = line;
    e->chip = gpiod_chip_open(chip_path);
    if (!e->chip) { fprintf(stderr, "open %s: ", chip_path); perror(""); return -1; }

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
        if (!ok) { fprintf(stderr, "request %s line %u: ", chip_path, line); perror(""); }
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
}

// Read all pending events from one line into out[]; returns count or -1.
static int drain(EncLine *e, int which, Edge *out, int max)
{
    int n = gpiod_line_request_read_edge_events(e->req, e->buf, max);
    if (n < 0) return -1;
    for (int i = 0; i < n; i++) {
        struct gpiod_edge_event *ev = gpiod_edge_event_buffer_get_event(e->buf, i);
        out[i].ts = gpiod_edge_event_get_timestamp_ns(ev);
        out[i].which = which;
        out[i].level = gpiod_edge_event_get_event_type(ev) == GPIOD_EDGE_EVENT_RISING_EDGE;
    }
    return n;
}

static long ms_since(const struct timespec *t0)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return (now.tv_sec - t0->tv_sec) * 1000L + (now.tv_nsec - t0->tv_nsec) / 1000000L;
}

int main(void)
{
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    int rc = 1;
    EncLine A = {0}, B = {0};
    if (open_line(&A, ENC_A_CHIP, ENC_A_LINE, "steadydrive-encA") < 0) goto out;
    if (open_line(&B, ENC_B_CHIP, ENC_B_LINE, "steadydrive-encB") < 0) goto out;

    int a = gpiod_line_request_get_value(A.req, A.line) == GPIOD_LINE_VALUE_ACTIVE;
    int b = gpiod_line_request_get_value(B.req, B.line) == GPIOD_LINE_VALUE_ACTIVE;
    int prev = (a << 1) | b;

    long count = 0, lastPrinted = 0, missed = 0;
    struct timespec lastPrint;
    clock_gettime(CLOCK_MONOTONIC, &lastPrint);

    struct pollfd fds[2] = {
        { .fd = gpiod_line_request_get_fd(A.req), .events = POLLIN },
        { .fd = gpiod_line_request_get_fd(B.req), .events = POLLIN },
    };

    printf("Turn the output shaft by hand. Ctrl+C to quit.\n");
    printf("Start state: A=%d B=%d\n", a, b);

    while (!stop) {
        int ret = poll(fds, 2, PRINT_MS);
        if (ret < 0) { if (stop) break; perror("poll"); goto out; }

        if (ret > 0) {
            Edge ea[BUF_EVENTS], eb[BUF_EVENTS];
            int na = 0, nb = 0;
            if (fds[0].revents & POLLIN) na = drain(&A, 0, ea, BUF_EVENTS);
            if (fds[1].revents & POLLIN) nb = drain(&B, 1, eb, BUF_EVENTS);
            if (na < 0 || nb < 0) { perror("read edge events"); goto out; }

            // Merge the two time-ordered lists so edges are decoded in the
            // order they really happened.
            int i = 0, j = 0;
            while (i < na || j < nb) {
                Edge *e;
                if (j >= nb || (i < na && ea[i].ts <= eb[j].ts)) e = &ea[i++];
                else                                              e = &eb[j++];

                if (e->which == 0) a = e->level; else b = e->level;
                int state = (a << 1) | b;
                int step = QUAD_TABLE[(prev << 2) | state];
                if (step == 0 && state != prev) missed++;
                count += step;
                prev = state;
            }
        }

        if (ms_since(&lastPrint) >= PRINT_MS) {
            if (count != lastPrinted) {
                printf("count = %8ld   (A=%d B=%d)   missed-step warnings: %ld\n",
                       count, a, b, missed);
                fflush(stdout);
                lastPrinted = count;
            }
            clock_gettime(CLOCK_MONOTONIC, &lastPrint);
        }
    }

    printf("\nFinal count: %ld   missed-step warnings: %ld\n", count, missed);
    printf("If you turned the output shaft exactly one turn from 0, this is your counts-per-revolution.\n");
    rc = 0;

out:
    close_line(&A);
    close_line(&B);
    return rc;
}