// hx711.c 
// HX711 load-cell amplifier (bit-banged GPIO)
//
// The thread runs at normal priority on purpose. At real-time priority, a
// stream of failed reads turned into a tight loop that starved the encoder
// thread and kept SCK (pin 13, next to encoder A on pin 15) toggling, which
// made the encoder count backwards.

#define _DEFAULT_SOURCE
#include "hal/hx711.h"

#include <gpiod.h>
#include <pthread.h>
#include <sched.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

// ---------------- configuration ----------------

#define DATA_CHIP        "/dev/gpiochip3"
#define DATA_LINE        8U
#define CLOCK_CHIP       "/dev/gpiochip2"
#define CLOCK_LINE       33U

#define TARE_SAMPLES     30
#define FILTER_SIZE      10
#define SETTLE_NS        1000000000LL  // ignore readings for 1 s after reset (chip settling)
#define COUNTS_PER_GRAM  128.7     // calibrated 2026-11-30: 221 g read steadily as ~1005 g at 28.29

#define READY_TIMEOUT_NS 2000000000LL
#define MAX_PULSE_NS     50000LL
#define ERROR_BACKOFF_US 10000      // pause after a failed read

// ---------------- internal state ----------------

static struct gpiod_line_request *s_clk = NULL, *s_data = NULL;
static pthread_t s_thread;
static bool s_running = false;
static volatile bool s_stop = false;

static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER;
static double  s_grams = 0.0;
static bool    s_tared = false;
static int64_t s_lastValidNs = 0;
static Hx711Counts s_counts;

// ---------------- helpers ----------------

static int64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static void delay_us(unsigned int us)
{
    int64_t end = now_ns() + (int64_t)us * 1000;
    while (now_ns() < end) { /* short busy wait */ }
}

static struct gpiod_line_request *request_pin(const char *path, unsigned int offset,
                                              enum gpiod_line_direction dir)
{
    struct gpiod_chip *chip = gpiod_chip_open(path);
    if (!chip) return NULL;

    struct gpiod_line_settings *s = gpiod_line_settings_new();
    struct gpiod_line_config *lc = gpiod_line_config_new();
    struct gpiod_request_config *rc = gpiod_request_config_new();
    struct gpiod_line_request *req = NULL;

    if (s && lc && rc &&
        gpiod_line_settings_set_direction(s, dir) == 0 &&
        (dir != GPIOD_LINE_DIRECTION_OUTPUT ||
         gpiod_line_settings_set_output_value(s, GPIOD_LINE_VALUE_INACTIVE) == 0) &&
        gpiod_line_config_add_line_settings(lc, &offset, 1, s) == 0) {
        gpiod_request_config_set_consumer(rc, "steadydrive-hx711");
        req = gpiod_chip_request_lines(chip, rc, lc);
    }
    if (rc) gpiod_request_config_free(rc);
    if (lc) gpiod_line_config_free(lc);
    if (s)  gpiod_line_settings_free(s);
    gpiod_chip_close(chip);   // the request stays valid on its own
    return req;
}

static int set_clock(int high)
{
    return gpiod_line_request_set_value(s_clk, CLOCK_LINE,
        high ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE);
}

// 0 ok, -1 GPIO error, -2 pulse too long.
static int pulse(void)
{
    int64_t start = now_ns();
    if (set_clock(1) < 0) return -1;
    delay_us(1);
    if (set_clock(0) < 0) return -1;
    int64_t elapsed = now_ns() - start;
    delay_us(1);
    return elapsed > MAX_PULSE_NS ? -2 : 0;
}

// 0 valid, 1 saturated, -1 GPIO error, -2 timing error, -3 ready timeout, -4 stopping.
static int read_raw(int32_t *out)
{
    int64_t deadline = now_ns() + READY_TIMEOUT_NS;
    for (;;) {
        if (s_stop) return -4;
        int v = gpiod_line_request_get_value(s_data, DATA_LINE);
        if (v < 0) return -1;
        if (v == 0) break;                       // DATA low = conversion ready
        if (now_ns() >= deadline) return -3;
        usleep(1000);
    }

    uint32_t raw = 0;
    for (int bit = 0; bit < 24; bit++) {
        int st = pulse();
        if (st != 0) return st;
        int v = gpiod_line_request_get_value(s_data, DATA_LINE);
        if (v < 0) return -1;
        raw = (raw << 1) | (uint32_t)v;
    }
    int st = pulse();                            // 25th: channel A, gain 128
    if (st != 0) return st;

    if (raw == 0x7FFFFFU || raw == 0x800000U) return 1;
    *out = (int32_t)raw;
    if (raw & 0x800000U) *out -= 16777216;
    return 0;
}

// Median of n values (n <= TARE_SAMPLES). A median ignores single wild
// readings (bit errors), where a mean would be dragged by them.
static double median(const double *v, int n)
{
    double tmp[TARE_SAMPLES];
    for (int i = 0; i < n; i++) {               // insertion sort into tmp
        double x = v[i];
        int j = i;
        while (j > 0 && tmp[j - 1] > x) { tmp[j] = tmp[j - 1]; j--; }
        tmp[j] = x;
    }
    return (n % 2) ? tmp[n / 2] : 0.5 * (tmp[n / 2 - 1] + tmp[n / 2]);
}

// ---------------- thread ----------------

static void *hx711_thread(void *arg)
{
    (void)arg;

    // Reset: SCK high > 60 µs powers the chip down, low powers it back up.
    set_clock(1);
    usleep(1000);
    set_clock(0);
    usleep(500000);
    int64_t settleUntil = now_ns() + SETTLE_NS;

    double tareSamples[TARE_SAMPLES];
    double tareOffset = 0.0;
    int tareCount = 0;
    double history[FILTER_SIZE] = { 0 };
    int filterCount = 0, filterIndex = 0;

    while (!s_stop) {
        int32_t raw;
        int st = read_raw(&raw);
        if (st == -4) break;
        pthread_mutex_lock(&s_lock);
        if      (st == 0)  s_counts.ok++;
        else if (st == 1)  s_counts.saturated++;
        else if (st == -1) s_counts.gpio++;
        else if (st == -2) s_counts.timing++;
        else               s_counts.timeout++;
        pthread_mutex_unlock(&s_lock);

        if (st != 0) {                  // saturated / GPIO / timing / timeout
            set_clock(0);               // never leave SCK high
            usleep(ERROR_BACKOFF_US);   // never spin on a failing chip
            continue;
        }

        if (now_ns() < settleUntil) continue;       // first readings after reset are off

        if (tareCount < TARE_SAMPLES) {             // tare = median of 30 readings
            tareSamples[tareCount++] = raw;
            if (tareCount == TARE_SAMPLES) tareOffset = median(tareSamples, TARE_SAMPLES);
            continue;
        }

        // Weight = median of the last FILTER_SIZE readings (rejects single spikes).
        history[filterIndex] = (raw - tareOffset) / COUNTS_PER_GRAM;
        filterIndex = (filterIndex + 1) % FILTER_SIZE;
        if (filterCount < FILTER_SIZE) filterCount++;

        pthread_mutex_lock(&s_lock);
        s_grams = median(history, filterCount);
        s_tared = true;
        s_lastValidNs = now_ns();
        pthread_mutex_unlock(&s_lock);
    }
    return NULL;
}

// ---------------- public API ----------------

int hx711_init(void)
{
    if (s_running) return 0;

    s_clk = request_pin(CLOCK_CHIP, CLOCK_LINE, GPIOD_LINE_DIRECTION_OUTPUT);
    if (!s_clk) { perror("hx711: request SCK"); return -1; }
    s_data = request_pin(DATA_CHIP, DATA_LINE, GPIOD_LINE_DIRECTION_INPUT);
    if (!s_data) {
        perror("hx711: request DATA");
        gpiod_line_request_release(s_clk);
        s_clk = NULL;
        return -1;
    }

    pthread_mutex_lock(&s_lock);
    s_grams = 0.0;
    s_tared = false;
    s_lastValidNs = 0;
    memset(&s_counts, 0, sizeof s_counts);
    pthread_mutex_unlock(&s_lock);

    s_stop = false;
    if (pthread_create(&s_thread, NULL, hx711_thread, NULL) != 0) {
        perror("hx711: pthread_create");
        gpiod_line_request_release(s_data);
        gpiod_line_request_release(s_clk);
        s_data = s_clk = NULL;
        return -1;
    }
    s_running = true;
    return 0;
}

void hx711_cleanup(void)
{
    if (!s_running) return;
    s_stop = true;
    pthread_join(s_thread, NULL);   // read_raw polls s_stop every 1 ms
    set_clock(0);
    gpiod_line_request_release(s_data);
    gpiod_line_request_release(s_clk);
    s_data = s_clk = NULL;
    s_running = false;
}

float hx711_getKg(void)
{
    pthread_mutex_lock(&s_lock);
    float kg = s_tared ? (float)(s_grams / 1000.0) : 0.0f;
    pthread_mutex_unlock(&s_lock);
    return kg;
}

void hx711_getCounts(Hx711Counts *out)
{
    pthread_mutex_lock(&s_lock);
    *out = s_counts;
    pthread_mutex_unlock(&s_lock);
}

bool hx711_isFresh(int max_age_ms)
{
    pthread_mutex_lock(&s_lock);
    bool fresh = s_tared && (now_ns() - s_lastValidNs) <= (int64_t)max_age_ms * 1000000LL;
    pthread_mutex_unlock(&s_lock);
    return fresh;
}
