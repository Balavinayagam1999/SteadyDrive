// control.c — the 100 Hz control thread (PROGRAM_GUIDELINES §4–5). See control.h.
//
// Each 10 ms cycle:
//   rpm    = encoder_getRpm()
//   weight = hx711_getKg() if the load cell is fresh, else 0
//   ff     = k_ff × weight                              weight feedforward, %
//   power  = pid_update(target, rpm, ff)                ff + P + I + D, clamped 0..100 %
//   motor_setPower(power); results → state
//
// The load cell measures how hard the felt pad presses on the wheel — a REAL
// friction load. More force needs more power to hold the speed, so the weight
// is fed FORWARD: k_ff × weight is added up front, before the speed drops, and
// the PID only corrects what's left. With k_ff = 0 it is plain PID, which
// still holds speed, just after a dip. pid.c's anti-windup already includes
// the feedforward in its saturation check, so no extra handling is needed.
//
// Direction / overspeed (guidelines §7 OVERSPEED): while running, rpm below
// −20 means the motor or encoder is wired backwards — the PID would see
// "too slow" and drive to 100 %, a runaway. rpm above 300 is beyond the
// motor's reach. Either → motor_stop() and latch the fault at once.
//
// Stall: power applied > 30 % for at least 300 ms while the encoder hasn't
// moved for 300 ms → motor_stop(), latch FAULT_STALL (forces STOPPED).
// The 300 ms "power has been high" condition stops a false trip at start-up,
// when the motor has been idle (so "stalled") just before power is applied.

#define _GNU_SOURCE
#include "control.h"

#include "hal/encoder.h"
#include "hal/hx711.h"
#include "hal/motor.h"
#include "pid.h"
#include "state.h"

#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#define PERIOD_MS          10
#define THREAD_PRIORITY    70          // SCHED_FIFO; encoder thread is 80, HX711 normal
#define PID_TAU_S          0.02f       // derivative filter (only matters if kd > 0)
#define HX711_MAX_AGE_MS   500
#define STALL_POWER_PCT    30.0f
#define STALL_MS           300
#define MIN_RPM            -20.0f
#define MAX_RPM            300.0f

static pthread_t s_thread;
static bool s_running = false;
static volatile bool s_stop = false;

static float clampf(float x, float lo, float hi) { return x < lo ? lo : x > hi ? hi : x; }
static double ts_s(const struct timespec *t) { return t->tv_sec + t->tv_nsec / 1e9; }

static void add_ms(struct timespec *t, long ms)
{
    t->tv_nsec += ms * 1000000L;
    while (t->tv_nsec >= 1000000000L) { t->tv_nsec -= 1000000000L; t->tv_sec++; }
}

static void *control_thread(void *arg)
{
    (void)arg;

    SystemState st;
    state_get(&st);
    pid_config_t cfg = { .kp = st.kp, .ki = st.ki, .kd = st.kd, .tau = PID_TAU_S,
                         .out_min = 0.0f, .out_max = 100.0f };
    pid_ctrl_t pid;
    pid_init(&pid, &cfg);

    ControlMode prevMode = MODE_STOPPED;
    unsigned long overruns = 0;
    double highPowerSince = -1.0;      // when applied power first went above STALL_POWER_PCT

    struct timespec next, now, prev;
    clock_gettime(CLOCK_MONOTONIC, &next);
    prev = next;

    while (!s_stop) {
        add_ms(&next, PERIOD_MS);
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
        clock_gettime(CLOCK_MONOTONIC, &now);

        double t = ts_s(&now);
        float dt = (float)(t - ts_s(&prev));
        prev = now;
        if (dt > 2.0f * PERIOD_MS / 1000.0f) overruns++;
        // Far behind (e.g. the board stalled)? Resync instead of a burst of catch-up cycles.
        if (t - ts_s(&next) > 0.1) next = now;
        dt = clampf(dt, 0.5f * PERIOD_MS / 1000.0f, 2.0f * PERIOD_MS / 1000.0f);

        state_get(&st);
        float rpm = encoder_getRpm();
        bool weightValid = hx711_isFresh(HX711_MAX_AGE_MS);
        float weight = weightValid ? fmaxf(0.0f, hx711_getKg()) : 0.0f;

        if (st.mode != MODE_PID_ONLY) {
            motor_stop();
            pid_reset(&pid);
            highPowerSince = -1.0;
            prevMode = st.mode;
            state_setMeasurements(rpm, weight, weightValid, 0.0f, 0.0f, 0.0f, overruns);
            continue;
        }
        if (prevMode != MODE_PID_ONLY) pid_reset(&pid);   // fresh start from STOPPED
        prevMode = st.mode;

        if (st.kp != pid.kp || st.ki != pid.ki || st.kd != pid.kd)
            pid_set_gains(&pid, st.kp, st.ki, st.kd);     // bumpless

        unsigned fault = rpm < MIN_RPM ? FAULT_DIRECTION : rpm > MAX_RPM ? FAULT_OVERSPEED : 0;
        if (fault) {
            motor_stop();
            state_latchFault(fault);
            pid_reset(&pid);
            highPowerSince = -1.0;
            prevMode = MODE_STOPPED;
            state_setMeasurements(rpm, weight, weightValid, 0.0f, 0.0f, 0.0f, overruns);
            continue;
        }

        float ff = st.k_ff * weight;
        float power = pid_update(&pid, st.target_rpm, rpm, ff, dt);   // already 0..100 %
        float feedback = power - ff;                                  // the PID's own share

        motor_setPower(power);

        // Stall check on the power actually applied (after the motor's rate limit).
        float applied = motor_getPower();
        if (applied > STALL_POWER_PCT) { if (highPowerSince < 0.0) highPowerSince = t; }
        else highPowerSince = -1.0;

        if (highPowerSince >= 0.0 && t - highPowerSince >= STALL_MS / 1000.0 &&
            encoder_isStalled(STALL_MS)) {
            motor_stop();
            state_latchFault(FAULT_STALL);
            pid_reset(&pid);
            highPowerSince = -1.0;
            prevMode = MODE_STOPPED;
            state_setMeasurements(rpm, weight, weightValid, 0.0f, 0.0f, 0.0f, overruns);
            continue;
        }

        state_setMeasurements(rpm, weight, weightValid, feedback, ff, power, overruns);
    }

    motor_stop();
    return NULL;
}

int control_start(void)
{
    if (s_running) return 0;
    s_stop = false;

    // Try real-time priority first (needs root); fall back to a normal thread.
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
    struct sched_param sp = { .sched_priority = THREAD_PRIORITY };
    pthread_attr_setschedparam(&attr, &sp);
    int err = pthread_create(&s_thread, &attr, control_thread, NULL);
    pthread_attr_destroy(&attr);

    if (err == EPERM) {
        fprintf(stderr, "control: no permission for real-time priority, running as a normal thread\n");
        err = pthread_create(&s_thread, NULL, control_thread, NULL);
    }
    if (err != 0) {
        fprintf(stderr, "control: pthread_create: %s\n", strerror(err));
        return -1;
    }
    s_running = true;
    return 0;
}

void control_stop(void)
{
    if (!s_running) return;
    s_stop = true;
    pthread_join(s_thread, NULL);   // wakes within one 10 ms period
    s_running = false;
}
