// pid_demo.c — closed-loop PID tests on the real motor with a simulated load.
//
// Control law (PROGRAM_GUIDELINES §5, PID-only mode, no feedforward):
//   sp     += clamp(target − sp, ±RAMP·dt)          setpoint ramp
//   u       = pid_update(sp, rpm, 0, dt)            0..100 %
//   load    = k_load · weight                       simulated load, %
//   sent    = clamp(u − load, 0, 100)               → motor_setPower()
//
// The weight stands in for the load cell until the HX711 thread exists. It
// is random each run (whole 5 g load-cell steps); the PID never sees it.
//
// Scenarios (-m, default "all" runs them in this order):
//   ramp      weight starts random and rises +5 g every 500 ms   (slow drift)
//   step      sudden load: +J g at 5 s, removed at 12 s (J random)
//   target    target steps base → base+50 → base−40 → base
//   saturate  weight at load-cell max the whole time; at 4 s the target is
//             raised to base+50, which the motor can't reach (PID output
//             pinned at 100 %); at 10 s it drops back to base. Checks
//             anti-windup: the speed must come down promptly with little
//             undershoot, instead of staying stuck high while a wound-up
//             integrator unwinds
//
// Each scenario writes pid_<name>.csv (every 10 ms tick) and gets PASS/FAIL.
//
// SAFETY: wheel off / motor clamped, hand on the e-stop. Ctrl+C stops at once.
// Stops on its own on stall, overspeed, or the encoder reading backwards.
//
// Before running (every boot):  sudo beagle-pwm-export --pin hat-32
// Run:  sudo ./pid_demo                        all four scenarios (~90 s)
//       sudo ./pid_demo -m step -S 1234        one scenario, repeatable seed
//   -m ramp|step|target|saturate|all
//   -t base target RPM   -p Kp [%/RPM]   -i Ki [%/(RPM·s)]   -d Kd [%·s/RPM]
//   -k k_load [%/g]      -S random seed

#define _GNU_SOURCE
#include "hal/encoder.h"
#include "hal/motor.h"
#include "pid.h"

#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

// ---------------- defaults ----------------

#define DEF_TARGET_RPM   100.0f
#define DEF_KP           0.20f     // %/RPM   (plant ≈ 2.5 RPM per %)
#define DEF_KI           1.00f     // %/(RPM·s)
#define DEF_KD           0.00f
#define DEF_K_LOAD       0.05f     // %/g     (5 g step = 0.25 % load)

#define LOADCELL_MAX_G   1000.0f   // load-cell capacity (TBD, §11 Q6)
#define WEIGHT_STEP_G    5.0f      // one load-cell step
#define WEIGHT_STEP_MS   500       // ramp scenario: how often weight steps up
#define BASE_MIN_G       100.0f    // random base weight range
#define BASE_MAX_G       500.0f
#define JUMP_MIN_G       200.0f    // random sudden-load size
#define JUMP_MAX_G       400.0f

#define LOOP_MS          10        // 100 Hz
#define RAMP_RPM_PER_S   100.0f
#define PRINT_MS         500
#define SETTLE_S         3.0f      // ramp scenario: ignore start-up in stats
#define REST_S           2.0f      // motor off between scenarios

// Pass limits
#define BAND_RPM         3.0f      // "on target" band
#define HOLD_S           0.5f      // must stay in band this long to count as settled
#define RAMP_MEAN_ERR    3.0f
#define RAMP_MAX_ERR     10.0f
#define RECOVER_S        2.0f      // load step / release recovery (§10)
#define TARGET_EXTRA_S   1.5f      // target step: setpoint ramp time + this
#define MAX_OVERSHOOT    5.0f      // RPM past the target
#define SAT_OVERSHOOT    5.0f      // RPM below the target after leaving saturation

// Safety
#define STALL_PCT        20.0f
#define STALL_MS         500
#define MIN_RPM_FWD      -20.0f
#define MAX_RPM          300.0f

#define MAX_SAMPLES      4000      // 40 s at 100 Hz
#define MAX_EVENTS       4

// ---------------- types ----------------

typedef enum { SC_RAMP, SC_STEP, SC_TARGET, SC_SAT, SC_COUNT } Scenario;
static const char *SC_NAME[SC_COUNT] = { "ramp", "step", "target", "saturate" };
static const float SC_DURATION[SC_COUNT] = { 30.0f, 18.0f, 22.0f, 16.0f };

typedef struct { float t, weight, target, sp, rpm, u, load, sent; } Sample;
typedef struct { float t; const char *label; } Event;

typedef struct {
    float base_target, kp, ki, kd, k_load;
    float base_g, jump_g;
} Params;

static volatile sig_atomic_t stop = 0;
static void on_signal(int sig) { (void)sig; stop = 1; }

static Sample s_log[MAX_SAMPLES];

static float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }
static double ts_s(const struct timespec *t) { return t->tv_sec + t->tv_nsec / 1e9; }
static void add_ms(struct timespec *t, long ms)
{
    t->tv_nsec += ms * 1000000L;
    while (t->tv_nsec >= 1000000000L) { t->tv_nsec -= 1000000000L; t->tv_sec++; }
}

// ---------------- scenario profiles ----------------

static float profile_target(Scenario sc, const Params *p, double t)
{
    float b = p->base_target;
    switch (sc) {
    case SC_TARGET:
        if (t < 4.0)  return b;
        if (t < 10.0) return b + 50.0f;
        if (t < 16.0) return b - 40.0f;
        return b;
    case SC_SAT:
        return (t >= 4.0 && t < 10.0) ? b + 50.0f : b;
    default:
        return b;
    }
}

static float profile_weight(Scenario sc, const Params *p, double t)
{
    switch (sc) {
    case SC_RAMP:
        return fminf(p->base_g + WEIGHT_STEP_G * floorf((float)t * 1000.0f / WEIGHT_STEP_MS),
                     LOADCELL_MAX_G);
    case SC_STEP:
        return (t >= 5.0 && t < 12.0) ? fminf(p->base_g + p->jump_g, LOADCELL_MAX_G) : p->base_g;
    case SC_SAT:
        return LOADCELL_MAX_G;
    default:
        return p->base_g;
    }
}

static int profile_events(Scenario sc, Event *ev)
{
    switch (sc) {
    case SC_STEP:
        ev[0] = (Event){ 5.0f,  "load added" };
        ev[1] = (Event){ 12.0f, "load removed" };
        return 2;
    case SC_TARGET:
        ev[0] = (Event){ 4.0f,  "target up" };
        ev[1] = (Event){ 10.0f, "target down" };
        ev[2] = (Event){ 16.0f, "target back" };
        return 3;
    case SC_SAT:
        ev[0] = (Event){ 4.0f,  "unreachable" };
        ev[1] = (Event){ 10.0f, "target back" };
        return 2;
    default:
        return 0;
    }
}

// ---------------- analysis ----------------

// Index of the first sample at or after time t.
static int idx_at(int n, float t)
{
    for (int k = 0; k < n; k++) if (s_log[k].t >= t) return k;
    return n;
}

// Time from s_log[i0] until rpm is within BAND of the target and stays there
// for HOLD_S, searching up to i1. Returns -1 if it never settles.
static float settle_time(int i0, int i1)
{
    int start = -1;
    for (int k = i0; k < i1; k++) {
        int in = fabsf(s_log[k].target - s_log[k].rpm) <= BAND_RPM;
        if (in && start < 0) start = k;
        if (!in) start = -1;
        if (start >= 0 && s_log[k].t - s_log[start].t >= HOLD_S)
            return s_log[start].t - s_log[i0].t;
    }
    return -1.0f;
}

// Largest |target − rpm| in [i0, i1).
static float peak_err(int i0, int i1)
{
    float m = 0.0f;
    for (int k = i0; k < i1; k++) m = fmaxf(m, fabsf(s_log[k].target - s_log[k].rpm));
    return m;
}

// Largest excursion past the target in direction dir (+1 above, −1 below).
static float overshoot(int i0, int i1, int dir)
{
    float m = 0.0f;
    for (int k = i0; k < i1; k++) m = fmaxf(m, dir * (s_log[k].rpm - s_log[k].target));
    return m;
}

static int analyse(Scenario sc, int n, char *summary, size_t len)
{
    int pass = 1;
    size_t off = 0;
#define OUT(...) do { int w_ = snprintf(summary + off, len - off, __VA_ARGS__); \
                      if (w_ > 0 && (size_t)w_ < len - off) off += (size_t)w_; } while (0)

    if (sc == SC_RAMP) {
        double sum = 0, mx = 0; long m = 0, within = 0;
        for (int k = idx_at(n, SETTLE_S); k < n; k++) {
            double e = fabs(s_log[k].target - s_log[k].rpm);
            sum += e; if (e > mx) mx = e; if (e <= BAND_RPM) within++; m++;
        }
        double mean = m ? sum / m : 0;
        pass = m > 0 && mean <= RAMP_MEAN_ERR && mx <= RAMP_MAX_ERR;
        OUT("  mean |err| %.2f RPM (<= %.1f)   max |err| %.2f RPM (<= %.1f)   within ±%.0f: %.1f %%\n",
            mean, RAMP_MEAN_ERR, mx, RAMP_MAX_ERR, BAND_RPM, m ? 100.0 * within / m : 0.0);
        return pass;
    }

    Event ev[MAX_EVENTS];
    int ne = profile_events(sc, ev);
    for (int e = 0; e < ne; e++) {
        int i0 = idx_at(n, ev[e].t);
        int i1 = (e + 1 < ne) ? idx_at(n, ev[e + 1].t) : n;
        if (i0 >= n) { OUT("  %-13s not reached\n", ev[e].label); pass = 0; continue; }

        float st = settle_time(i0, i1);
        float pk = peak_err(i0, i1);
        float tgt0 = i0 > 0 ? s_log[i0 - 1].target : s_log[i0].target;
        float tgt1 = s_log[i0].target;

        if (sc == SC_TARGET) {
            int dir = tgt1 > tgt0 ? 1 : -1;
            float limit = fabsf(tgt1 - tgt0) / RAMP_RPM_PER_S + TARGET_EXTRA_S;
            float os = overshoot(i0, i1, dir);
            int ok = st >= 0 && st <= limit && os <= MAX_OVERSHOOT;
            pass &= ok;
            OUT("  %-13s %3.0f→%3.0f RPM   settle %s%.2f s (<= %.2f)   overshoot %.1f RPM (<= %.0f)   %s\n",
                ev[e].label, tgt0, tgt1, st < 0 ? ">" : "", st < 0 ? s_log[i1 - 1].t - s_log[i0].t : st,
                limit, os, MAX_OVERSHOOT, ok ? "ok" : "FAIL");
        } else if (sc == SC_STEP) {
            float os = overshoot(i0, i1, e == 0 ? 1 : -1);   // swing past target after recovering
            int ok = st >= 0 && st <= RECOVER_S && os <= MAX_OVERSHOOT;
            pass &= ok;
            OUT("  %-13s peak err %5.1f RPM   recover %s%.2f s (<= %.1f)   overshoot %.1f RPM (<= %.0f)   %s\n",
                ev[e].label, pk, st < 0 ? ">" : "", st < 0 ? s_log[i1 - 1].t - s_log[i0].t : st,
                RECOVER_S, os, MAX_OVERSHOOT, ok ? "ok" : "FAIL");
        } else { // SC_SAT
            if (e == 0) {
                // Before the event the base target must be reachable; during it, saturated.
                float upre = 0, umax = 0, rmax = 0;
                for (int k = idx_at(n, 2.0f); k < i0; k++) upre = fmaxf(upre, s_log[k].u);
                for (int k = i0; k < i1; k++) { umax = fmaxf(umax, s_log[k].u); rmax = fmaxf(rmax, s_log[k].rpm); }
                int reach = upre < 99.9f, sat = umax >= 99.9f;
                OUT("  %-13s %3.0f→%3.0f RPM   PID output max %.1f %%   top speed %.1f RPM   %s\n",
                    ev[e].label, tgt0, tgt1, umax, rmax,
                    !reach ? "BASE TARGET ALREADY SATURATED — lower -k or -t" :
                    sat ? "saturated (expected)" : "DID NOT SATURATE — raise -k");
                pass &= reach && sat;
            } else {
                float limit = fabsf(tgt1 - tgt0) / RAMP_RPM_PER_S + TARGET_EXTRA_S;
                float us = overshoot(i0, i1, -1);
                int ok = st >= 0 && st <= limit && us <= SAT_OVERSHOOT;
                pass &= ok;
                OUT("  %-13s %3.0f→%3.0f RPM   settle %s%.2f s (<= %.2f)   undershoot %.1f RPM (<= %.0f)   %s\n",
                    ev[e].label, tgt0, tgt1, st < 0 ? ">" : "", st < 0 ? s_log[i1 - 1].t - s_log[i0].t : st,
                    limit, us, SAT_OVERSHOOT, ok ? "ok" : "FAIL");
            }
        }
    }
    return pass;
#undef OUT
}

// ---------------- run one scenario ----------------

// Returns sample count, or -1 on abort (reason in *why).
static int run_scenario(Scenario sc, const Params *p, const char **why)
{
    char path[64];
    snprintf(path, sizeof path, "pid_%s.csv", SC_NAME[sc]);
    FILE *csv = fopen(path, "w");
    if (csv) fprintf(csv, "t_s,weight_g,target_rpm,setpoint_rpm,rpm,error_rpm,u_pid,load_pct,power_sent\n");

    pid_config_t cfg = { .kp = p->kp, .ki = p->ki, .kd = p->kd, .tau = 0.02f,
                         .out_min = 0.0f, .out_max = 100.0f };
    pid_ctrl_t pid;
    pid_init(&pid, &cfg);

    Event ev[MAX_EVENTS];
    int ne = profile_events(sc, ev), nextEv = 0;

    printf("\n=== %s (%.0f s) ===\n", SC_NAME[sc], SC_DURATION[sc]);
    printf("   t s  weight g  target  setpt    rpm    err   u_pid  load %%  sent %%\n");

    struct timespec t0, next, now, prev;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    next = prev = t0;

    float sp = 0.0f;
    double nextPrint = 0.0;
    int n = 0;
    *why = NULL;

    while (!stop) {
        add_ms(&next, LOOP_MS);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        clock_gettime(CLOCK_MONOTONIC, &now);

        double t = ts_s(&now) - ts_s(&t0);
        float dt = clampf((float)(ts_s(&now) - ts_s(&prev)),
                          0.5f * LOOP_MS / 1000.0f, 2.0f * LOOP_MS / 1000.0f);
        prev = now;
        if (t >= SC_DURATION[sc] || n >= MAX_SAMPLES) break;

        float target = profile_target(sc, p, t);
        float weight = profile_weight(sc, p, t);
        float rpm = encoder_getRpm();

        sp += clampf(target - sp, -RAMP_RPM_PER_S * dt, RAMP_RPM_PER_S * dt);
        float u = pid_update(&pid, sp, rpm, 0.0f, dt);
        float load = p->k_load * weight;
        float sent = clampf(u - load, 0.0f, 100.0f);
        motor_setPower(sent);
        float applied = motor_getPower();

        if (rpm > MAX_RPM)                                       *why = "OVERSPEED";
        if (t > 1.0 && rpm < MIN_RPM_FWD)                        *why = "rpm negative while driving forward (sign)";
        if (applied >= STALL_PCT && encoder_isStalled(STALL_MS)) *why = "STALL";
        if (*why) break;

        s_log[n++] = (Sample){ (float)t, weight, target, sp, rpm, u, load, sent };
        if (csv) fprintf(csv, "%.3f,%.0f,%.1f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",
                         t, weight, target, sp, rpm, target - rpm, u, load, sent);

        int evNow = nextEv < ne && t >= ev[nextEv].t;
        if (evNow) { printf("  --- %.2f s: %s ---\n", t, ev[nextEv].label); nextEv++; }
        if (evNow || t >= nextPrint) {
            printf("%6.2f  %7.0f  %6.1f  %6.1f  %6.1f  %+5.1f  %6.1f  %5.1f  %5.1f\n",
                   t, weight, target, sp, rpm, target - rpm, u, load, sent);
            fflush(stdout);
            if (!evNow) nextPrint += PRINT_MS / 1000.0;
        }
    }

    motor_stop();
    if (csv) fclose(csv);
    return *why ? -1 : n;
}

// ---------------- main ----------------

int main(int argc, char **argv)
{
    Params p = { DEF_TARGET_RPM, DEF_KP, DEF_KI, DEF_KD, DEF_K_LOAD, 0, 0 };
    unsigned seed = (unsigned)time(NULL) ^ (unsigned)getpid();
    int only = -1;   // -1 = all

    int opt;
    while ((opt = getopt(argc, argv, "m:t:p:i:d:k:S:h")) != -1) {
        switch (opt) {
        case 'm':
            if (strcmp(optarg, "all") == 0) { only = -1; break; }
            only = -2;
            for (int s = 0; s < SC_COUNT; s++) if (strcmp(optarg, SC_NAME[s]) == 0) only = s;
            if (only == -2) { fprintf(stderr, "unknown scenario '%s'\n", optarg); return 1; }
            break;
        case 't': p.base_target = strtof(optarg, NULL); break;
        case 'p': p.kp = strtof(optarg, NULL); break;
        case 'i': p.ki = strtof(optarg, NULL); break;
        case 'd': p.kd = strtof(optarg, NULL); break;
        case 'k': p.k_load = strtof(optarg, NULL); break;
        case 'S': seed = (unsigned)strtoul(optarg, NULL, 10); break;
        default:
            fprintf(stderr, "usage: %s [-m ramp|step|target|saturate|all] [-t rpm] [-p kp] [-i ki] [-d kd] [-k k_load] [-S seed]\n", argv[0]);
            return opt == 'h' ? 0 : 1;
        }
    }
    // target scenario goes to base+50 and base−40
    if (p.base_target < 60.0f || p.base_target > 190.0f) {
        fprintf(stderr, "base target must be 60..190 RPM (scenarios go to +50 / −40)\n");
        return 1;
    }

    // Random weights in whole load-cell steps.
    srand(seed);
    int nb = (int)((BASE_MAX_G - BASE_MIN_G) / WEIGHT_STEP_G);
    int nj = (int)((JUMP_MAX_G - JUMP_MIN_G) / WEIGHT_STEP_G);
    p.base_g = BASE_MIN_G + WEIGHT_STEP_G * (float)(rand() % (nb + 1));
    p.jump_g = JUMP_MIN_G + WEIGHT_STEP_G * (float)(rand() % (nj + 1));

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    if (encoder_init() != 0) return 1;
    if (motor_init() != 0) { encoder_cleanup(); return 1; }

    printf("PID tests: base target %.0f RPM, Kp %.3f Ki %.3f Kd %.3f, k_load %.3f %%/g\n",
           p.base_target, p.kp, p.ki, p.kd, p.k_load);
    printf("Weights (seed %u): base %.0f g, sudden load +%.0f g, load-cell max %.0f g\n",
           seed, p.base_g, p.jump_g, LOADCELL_MAX_G);

    int results[SC_COUNT];
    char summaries[SC_COUNT][768];
    for (int s = 0; s < SC_COUNT; s++) { results[s] = -1; summaries[s][0] = 0; }

    const char *why = NULL;
    for (int s = 0; s < SC_COUNT && !stop; s++) {
        if (only >= 0 && s != only) continue;
        int n = run_scenario((Scenario)s, &p, &why);
        if (n < 0 || stop) break;
        results[s] = analyse((Scenario)s, n, summaries[s], sizeof summaries[s]);
        printf("%s", summaries[s]);
        printf("  %s\n", results[s] ? "PASS" : "FAIL");

        // Rest between scenarios so each starts from standstill.
        if (only < 0 && s + 1 < SC_COUNT) {
            printf("  (resting %.0f s)\n", REST_S);
            for (int k = 0; k < (int)(REST_S * 100) && !stop; k++) usleep(10000);
        }
    }

    motor_stop();
    motor_cleanup();
    encoder_cleanup();

    printf("\n");
    if (why)  { printf("ABORTED: %s\n", why); return 2; }
    if (stop) { printf("Stopped by user.\n"); }

    printf("===== Summary (seed %u) =====\n", seed);
    int all = 1, ran = 0;
    for (int s = 0; s < SC_COUNT; s++) {
        if (results[s] < 0) continue;
        ran++;
        all &= results[s];
        printf("  %-9s %s   (pid_%s.csv)\n", SC_NAME[s], results[s] ? "PASS" : "FAIL", SC_NAME[s]);
    }
    if (ran) printf("%s\n", all ? "ALL PASS" : "SOME FAILED");
    return (ran && all) ? 0 : 3;
}
