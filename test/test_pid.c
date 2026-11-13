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

static pid_config_t base_cfg(void)
{
    pid_config_t cfg = {
        .kp = 1.0f, .ki = 0.0f, .kd = 0.0f,
        .tau = 0.0f,
        .out_min = -100.0f, .out_max = 100.0f,
    };
    return cfg;
}

static void test_proportional_only(void)
{
    pid_config_t cfg = base_cfg();
    cfg.kp = 2.0f;
    pid_ctrl_t pid;
    pid_init(&pid, &cfg);

    float u = pid_update(&pid, 10.0f, 4.0f, 0.0f, 0.01f);
    CHECK(fabsf(u - 12.0f) < 1e-5f, "P output = Kp * error");
}

static void test_feedforward_added(void)
{
    pid_config_t cfg = base_cfg();
    pid_ctrl_t pid;
    pid_init(&pid, &cfg);

    float u = pid_update(&pid, 5.0f, 5.0f, 7.5f, 0.01f);
    CHECK(fabsf(u - 7.5f) < 1e-5f, "feedforward passes through at zero error");
}

static void test_output_clamped(void)
{
    pid_config_t cfg = base_cfg();
    cfg.kp = 1000.0f;
    pid_ctrl_t pid;
    pid_init(&pid, &cfg);

    CHECK(pid_update(&pid, 1.0f, 0.0f, 0.0f, 0.01f) == 100.0f, "clamped high");
    CHECK(pid_update(&pid, -1.0f, 0.0f, 0.0f, 0.01f) == -100.0f, "clamped low");
}

static void test_no_derivative_kick(void)
{
    pid_config_t cfg = base_cfg();
    cfg.kp = 0.0f;
    cfg.kd = 1.0f;
    pid_ctrl_t pid;
    pid_init(&pid, &cfg);

    pid_update(&pid, 0.0f, 0.0f, 0.0f, 0.01f);
    float u = pid_update(&pid, 50.0f, 0.0f, 0.0f, 0.01f);
    CHECK(fabsf(u) < 1e-5f, "setpoint step gives no D kick");
}

static void test_anti_windup(void)
{
    pid_config_t cfg = base_cfg();
    cfg.kp = 0.0f;
    cfg.ki = 10.0f;
    cfg.out_min = -1.0f;
    cfg.out_max = 1.0f;
    pid_ctrl_t pid;
    pid_init(&pid, &cfg);

    /* Saturate for a long time */
    for (int i = 0; i < 10000; i++) {
        pid_update(&pid, 100.0f, 0.0f, 0.0f, 0.01f);
    }
    CHECK(pid.integrator <= 1.0f + 1e-5f, "integrator bounded while saturated");

    /* Reverse the error: output should come off the rail quickly */
    int steps = 0;
    while (pid_update(&pid, -100.0f, 0.0f, 0.0f, 0.01f) >= 1.0f && steps < 1000) {
        steps++;
    }
    CHECK(steps < 5, "recovers from saturation quickly");
}

static void test_closed_loop_converges(void)
{
    /* First-order plant: dy/dt = (u - y) / T */
    pid_config_t cfg = {
        .kp = 2.0f, .ki = 5.0f, .kd = 0.05f,
        .tau = 0.01f,
        .out_min = -10.0f, .out_max = 10.0f,
    };
    pid_ctrl_t pid;
    pid_init(&pid, &cfg);

    const float dt = 0.001f, T = 0.1f, sp = 3.0f;
    float y = 0.0f;
    for (int i = 0; i < 5000; i++) {   /* 5 s */
        float u = pid_update(&pid, sp, y, 0.0f, dt);
        y += dt * (u - y) / T;
    }
    CHECK(fabsf(y - sp) < 0.01f, "closed loop reaches setpoint");
}

static void test_bumpless_gain_change(void)
{
    pid_config_t cfg = base_cfg();
    cfg.kp = 0.0f;
    cfg.ki = 1.0f;
    pid_ctrl_t pid;
    pid_init(&pid, &cfg);

    for (int i = 0; i < 100; i++) {
        pid_update(&pid, 1.0f, 0.0f, 0.0f, 0.01f);
    }
    float before = pid_update(&pid, 0.0f, 0.0f, 0.0f, 0.01f);
    pid_set_gains(&pid, 0.0f, 50.0f, 0.0f);
    float after = pid_update(&pid, 0.0f, 0.0f, 0.0f, 0.01f);
    CHECK(fabsf(after - before) < 1e-5f, "Ki change does not jump output");
}

int main(void)
{
    test_proportional_only();
    test_feedforward_added();
    test_output_clamped();
    test_no_derivative_kick();
    test_anti_windup();
    test_closed_loop_converges();
    test_bumpless_gain_change();

    if (failures == 0) {
        printf("All PID tests passed\n");
        return 0;
    }
    printf("%d PID test(s) failed\n", failures);
    return 1;
}
