// encoder_phase.c — checks the encoder A/B wiring by running the motor slowly
// each way and recording the raw edges on both channels.
//
// For each direction it prints:
//   - edges seen on A and on B (should be about equal and non-zero)
//   - the level of B at each rising edge of A (one direction should show
//     B=0 almost always, the other B=1 almost always)
//   - the median delay from an A edge to the next B edge, as a fraction of
//     the A period (healthy quadrature is about 0.25; a few µs / ~0.0 means
//     B is only picking up crosstalk from A, i.e. a loose wire)
//   - the net decoded count and missed steps
//
// SAFETY: same as motor_demo (wheel off, hand on e-stop). Runs at 15 %.
//
// Before running (every boot):  sudo beagle-pwm-export --pin hat-32
// Run:  sudo ./encoder_phase

#include "hal/motor.h"

#include <gpiod.h>
#include <poll.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

// Same lines as hal/src/encoder.c
#define ENC_A_CHIP  "/dev/gpiochip2"
#define ENC_A_LINE  41
#define ENC_B_CHIP  "/dev/gpiochip1"
#define ENC_B_LINE  7

#define TEST_PCT     15.0f
#define SETTLE_MS    1500
#define CAPTURE_MS   500
#define MAX_EDGES    40000
#define BUF_EVENTS   256

typedef struct { uint64_t ts; int which; int level; } Edge;

typedef struct {
    struct gpiod_chip *chip;
    struct gpiod_line_request *req;
    struct gpiod_edge_event_buffer *buf;
} Line;

static volatile sig_atomic_t stop = 0;
static void on_signal(int sig) { (void)sig; stop = 1; }

static const int QUAD_TABLE[16] = {
     0, -1, +1,  0,
    +1,  0,  0, -1,
    -1,  0,  0, +1,
     0, +1, -1,  0
};

static int open_line(Line *l, const char *path, unsigned int off, const char *name)
{
    memset(l, 0, sizeof *l);
    l->chip = gpiod_chip_open(path);
    if (!l->chip) { perror(path); return -1; }
    struct gpiod_line_settings *s = gpiod_line_settings_new();
    struct gpiod_line_config *lc = gpiod_line_config_new();
    struct gpiod_request_config *rc = gpiod_request_config_new();
    gpiod_line_settings_set_direction(s, GPIOD_LINE_DIRECTION_INPUT);
    gpiod_line_settings_set_edge_detection(s, GPIOD_LINE_EDGE_BOTH);
    gpiod_line_settings_set_event_clock(s, GPIOD_LINE_CLOCK_MONOTONIC);
    gpiod_line_config_add_line_settings(lc, &off, 1, s);
    gpiod_request_config_set_consumer(rc, name);
    l->req = gpiod_chip_request_lines(l->chip, rc, lc);
    gpiod_request_config_free(rc);
    gpiod_line_config_free(lc);
    gpiod_line_settings_free(s);
    if (!l->req) { fprintf(stderr, "request %s line %u: ", path, off); perror(""); return -1; }
    l->buf = gpiod_edge_event_buffer_new(BUF_EVENTS);
    return l->buf ? 0 : -1;
}

static void close_line(Line *l)
{
    if (l->buf) gpiod_edge_event_buffer_free(l->buf);
    if (l->req) gpiod_line_request_release(l->req);
    if (l->chip) gpiod_chip_close(l->chip);
}

static int initial_level(Line *l, unsigned int off)
{
    return gpiod_line_request_get_value(l->req, off) == GPIOD_LINE_VALUE_ACTIVE;
}

static void flush_events(Line *l)
{
    struct pollfd p = { .fd = gpiod_line_request_get_fd(l->req), .events = POLLIN };
    while (poll(&p, 1, 0) > 0 && (p.revents & POLLIN))
        gpiod_line_request_read_edge_events(l->req, l->buf, BUF_EVENTS);
}

static double now_ms(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return t.tv_sec * 1000.0 + t.tv_nsec / 1e6;
}

// Hold the motor at `pct` for `ms`, calling setPower every 10 ms.
static void run_for(float pct, int ms)
{
    double end = now_ms() + ms;
    while (!stop && now_ms() < end) { motor_setPower(pct); usleep(10000); }
}

static int cmp_double(const void *a, const void *b)
{
    double x = *(const double *)a, y = *(const double *)b;
    return (x > y) - (x < y);
}

static Edge s_edges[MAX_EDGES];
static Edge s_ea[MAX_EDGES / 2], s_eb[MAX_EDGES / 2];

static void capture_and_report(Line *a, Line *b, const char *label)
{
    int na = 0, nb = 0;
    int a0 = initial_level(a, ENC_A_LINE), b0 = initial_level(b, ENC_B_LINE);
    flush_events(a);
    flush_events(b);

    struct pollfd fds[2] = {
        { .fd = gpiod_line_request_get_fd(a->req), .events = POLLIN },
        { .fd = gpiod_line_request_get_fd(b->req), .events = POLLIN },
    };
    double end = now_ms() + CAPTURE_MS;
    while (!stop && now_ms() < end) {
        motor_setPower(label[0] == 'F' ? TEST_PCT : -TEST_PCT);
        if (poll(fds, 2, 5) <= 0) continue;
        for (int k = 0; k < 2; k++) {
            if (!(fds[k].revents & POLLIN)) continue;
            Line *l = k ? b : a;
            int n = gpiod_line_request_read_edge_events(l->req, l->buf, BUF_EVENTS);
            for (int i = 0; i < n; i++) {
                struct gpiod_edge_event *ev = gpiod_edge_event_buffer_get_event(l->buf, i);
                Edge e = { gpiod_edge_event_get_timestamp_ns(ev), k,
                           gpiod_edge_event_get_event_type(ev) == GPIOD_EDGE_EVENT_RISING_EDGE };
                if (k == 0 && na < MAX_EDGES / 2) s_ea[na++] = e;
                if (k == 1 && nb < MAX_EDGES / 2) s_eb[nb++] = e;
            }
        }
    }

    // Merge by timestamp.
    int n = 0, i = 0, j = 0;
    while (i < na || j < nb) {
        if (j >= nb || (i < na && s_ea[i].ts <= s_eb[j].ts)) s_edges[n++] = s_ea[i++];
        else                                                  s_edges[n++] = s_eb[j++];
    }

    // Decode, and sample B at each rising edge of A.
    int la = a0, lb = b0, prev = (la << 1) | lb;
    long delta = 0, missed = 0, bLowAtArise = 0, bHighAtArise = 0;
    for (int k = 0; k < n; k++) {
        if (s_edges[k].which == 0) {
            la = s_edges[k].level;
            if (la) { if (lb) bHighAtArise++; else bLowAtArise++; }
        } else {
            lb = s_edges[k].level;
        }
        int state = (la << 1) | lb;
        int step = QUAD_TABLE[(prev << 2) | state];
        if (step == 0 && state != prev) missed++;
        delta += step;
        prev = state;
    }

    // Delay from each A edge to the next B edge, as a fraction of the A
    // full period (time between consecutive A rising edges).
    static double frac[MAX_EDGES / 2], delayUs[MAX_EDGES / 2];
    int nf = 0;
    uint64_t lastARise = 0, period = 0;
    for (int k = 0; k < n; k++) {
        if (s_edges[k].which != 0) continue;
        if (s_edges[k].level) {
            if (lastARise) period = s_edges[k].ts - lastARise;
            lastARise = s_edges[k].ts;
        }
        if (!period) continue;
        for (int m = k + 1; m < n; m++) {
            if (s_edges[m].which == 1) {
                uint64_t d = s_edges[m].ts - s_edges[k].ts;
                delayUs[nf] = d / 1000.0;
                frac[nf++] = (double)d / (double)period;
                break;
            }
            if (s_edges[m].which == 0) break;   // another A edge first
        }
    }
    double medFrac = 0, medUs = 0;
    if (nf) {
        qsort(frac, nf, sizeof frac[0], cmp_double);
        qsort(delayUs, nf, sizeof delayUs[0], cmp_double);
        medFrac = frac[nf / 2];
        medUs = delayUs[nf / 2];
    }

    printf("\n%s at %.0f %%  (%d ms capture)\n", label, TEST_PCT, CAPTURE_MS);
    printf("  edges:   A %d   B %d\n", na, nb);
    printf("  B at A rising:  low %ld   high %ld\n", bLowAtArise, bHighAtArise);
    printf("  A->B delay:  median %.1f us  = %.2f of a period  (healthy ~0.25)\n", medUs, medFrac);
    printf("  decoded:  net %+ld   missed %ld\n", delta, missed);

    // Raw edge dump: 24 edges from the first rising edge of A.
    int start = 0;
    while (start < n && !(s_edges[start].which == 0 && s_edges[start].level)) start++;
    if (start < n) {
        printf("  first edges (time from first A rise):\n");
        for (int k = start; k < n && k < start + 24; k++)
            printf("    %9.1f us   %s %s\n",
                   (s_edges[k].ts - s_edges[start].ts) / 1000.0,
                   s_edges[k].which ? "B" : "A",
                   s_edges[k].level ? "rise" : "fall");
    }
    fflush(stdout);
}

int main(void)
{
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    Line a, b;
    if (open_line(&a, ENC_A_CHIP, ENC_A_LINE, "encphase-A") < 0 ||
        open_line(&b, ENC_B_CHIP, ENC_B_LINE, "encphase-B") < 0) return 1;
    if (motor_init() != 0) { close_line(&a); close_line(&b); return 1; }

    printf("Encoder phase check at %.0f %%. Ctrl+C or e-stop to stop.\n", TEST_PCT);

    run_for(TEST_PCT, SETTLE_MS);
    if (!stop) capture_and_report(&a, &b, "Forward");
    run_for(0.0f, 1000);

    if (!stop) run_for(-TEST_PCT, SETTLE_MS);
    if (!stop) capture_and_report(&a, &b, "Reverse");

    motor_stop();
    motor_cleanup();
    close_line(&a);
    close_line(&b);
    printf("\nDone.\n");
    return 0;
}
