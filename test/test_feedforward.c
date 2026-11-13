#include "feedforward.h"
#include "pid.h"

#include <math.h>
#include <stdio.h>

static int failures = 0;

#define CHECK(cond, msg)                                         \
    do {                                                         \
        if (!(cond)) {                                           \
            printf("FAIL: %s (line %d)\n", msg, __LINE__);       \
            failures++;                                          \
        }                                                        \
    } while (0)

#define NEAR(a, b) (fabsf((a) - (b)) < 1e-4f)

static ff_t make_ff(float ks, float kv, float ka)
{
    ff_config_t cfg = { .ks = ks, .kv = kv, .ka = ka,
                        .v_deadband = 0.1f, .accel_tau = 0.0f };
    ff_t ff;
    ff_init(&ff, &cfg);
    return ff;
}

static void test_compute_terms(void)
{
    ff_t ff = make_ff(0.5f, 0.02f, 0.001f);

    CHECK(NEAR(ff_compute(&ff, 100.0f, 0.0f),   0.5f + 2.0f),  "kS + kV forward");
    CHECK(NEAR(ff_compute(&ff, -100.0f, 0.0f), -0.5f - 2.0f),  "kS + kV reverse");
    CHECK(NEAR(ff_compute(&ff, 100.0f, 500.0f), 2.5f + 0.5f),  "kA term");
}

static void test_deadband(void)
{
    ff_t ff = make_ff(0.5f, 0.02f, 0.0f);

    CHECK(NEAR(ff_compute(&ff, 0.0f, 0.0f), 0.0f),   "zero at rest");
    CHECK(NEAR(ff_compute(&ff, 0.05f, 0.0f), 0.001f), "no kS inside deadband");
}

static void test_update_derives_accel(void)
{
    ff_t ff = make_ff(0.0f, 0.0f, 1.0f);
    const float dt = 0.01f;

    CHECK(NEAR(ff_update(&ff, 0.0f, dt), 0.0f), "first call: no accel spike");
    /* Ramp at 50 units/s^2 */
    float v = 0.0f, out = 0.0f;
    for (int i = 0; i < 10; i++) {
        v += 50.0f * dt;
        out = ff_update(&ff, v, dt);
    }
    CHECK(NEAR(out, 50.0f), "accel estimated from setpoint ramp");
}

static void test_duty_conversion(void)
{
    CHECK(NEAR(ff_volts_to_duty(6.0f, 12.0f), 0.5f),   "6 V on 12 V bus");
    CHECK(NEAR(ff_volts_to_duty(20.0f, 12.0f), 1.0f),  "clamped high");
    CHECK(NEAR(ff_volts_to_duty(-20.0f, 12.0f), -1.0f), "clamped low");
    CHECK(NEAR(ff_volts_to_duty(5.0f, 0.0f), 0.0f),    "no bus = 0 duty");
}

static void test_ff_with_pid_tracks_ramp(void)
{
    /* Simulated motor: V = kS*sign(w) + kV*w + kA*dw/dt  (plant matches model) */
    const float ks = 0.3f, kv = 0.01f, ka = 0.002f;
    const float dt = 0.001f;

    ff_t ff = make_ff(ks, kv, ka);
    pid_config_t pcfg = { .kp = 0.05f, .ki = 0.5f, .kd = 0.0f, .tau = 0.0f,
                          .out_min = -12.0f, .out_max = 12.0f };
    pid_ctrl_t pid;
    pid_init(&pid, &pcfg);

    float w = 0.0f, sp = 0.0f, max_err = 0.0f;
    for (int i = 0; i < 2000; i++) {
        sp = (i < 1000) ? sp + 500.0f * dt : sp;   /* ramp to 500 then hold */
        float v_ff = ff_update(&ff, sp, dt);
        float v    = pid_update(&pid, sp, w, v_ff, dt);

        float fric = (w > 0.1f) ? ks : (w < -0.1f) ? -ks : 0.0f;
        float dw   = (v - fric - kv * w) / ka;
        w += dw * dt;

        if (i > 10) {
            float e = fabsf(sp - w);
            if (e > max_err) max_err = e;
        }
    }
    CHECK(max_err < 5.0f, "FF + PID tracks ramp tightly");
    CHECK(fabsf(sp - w) < 0.5f, "settles at final setpoint");
}

int main(void)
{
    test_compute_terms();
    test_deadband();
    test_update_derives_accel();
    test_duty_conversion();
    test_ff_with_pid_tracks_ramp();

    if (failures == 0) {
        printf("All feedforward tests passed\n");
        return 0;
    }
    printf("%d feedforward test(s) failed\n", failures);
    return 1;
}
