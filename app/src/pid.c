#include "pid.h"

#include <stddef.h>

static float clampf(float x, float lo, float hi)
{
    if (x < lo) return lo;
    if (x > hi) return hi;
    return x;
}

void pid_init(pid_ctrl_t *pid, const pid_config_t *cfg)
{
    if (pid == NULL || cfg == NULL) {
        return;
    }

    pid->kp  = cfg->kp;
    pid->ki  = cfg->ki;
    pid->kd  = cfg->kd;
    pid->tau = (cfg->tau > 0.0f) ? cfg->tau : 0.0f;

    pid_reset(pid);
    pid_set_limits(pid, cfg->out_min, cfg->out_max);
}

void pid_reset(pid_ctrl_t *pid)
{
    if (pid == NULL) {
        return;
    }

    pid->integrator       = 0.0f;
    pid->derivative       = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->prev_error       = 0.0f;
    pid->output           = 0.0f;
    pid->initialized      = false;
}

void pid_set_gains(pid_ctrl_t *pid, float kp, float ki, float kd)
{
    if (pid == NULL) {
        return;
    }

    /* Integrator is stored in output units (already scaled by Ki),
     * so changing Ki does not cause an output jump. */
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

void pid_set_limits(pid_ctrl_t *pid, float out_min, float out_max)
{
    if (pid == NULL || out_min >= out_max) {
        return;
    }

    pid->out_min = out_min;
    pid->out_max = out_max;
    pid->int_min = out_min;
    pid->int_max = out_max;

    pid->integrator = clampf(pid->integrator, pid->int_min, pid->int_max);
    pid->output     = clampf(pid->output, pid->out_min, pid->out_max);
}

float pid_update(pid_ctrl_t *pid, float setpoint, float measurement,
                 float feedforward, float dt)
{
    if (pid == NULL) {
        return 0.0f;
    }
    if (dt <= 0.0f) {
        return pid->output;
    }

    const float error = setpoint - measurement;

    /* First call: seed history so the derivative doesn't spike. */
    if (!pid->initialized) {
        pid->prev_measurement = measurement;
        pid->prev_error       = error;
        pid->derivative       = 0.0f;
        pid->initialized      = true;
    }

    /* Proportional */
    const float p = pid->kp * error;

    /* Derivative on measurement, first-order low-pass filtered:
     *   d[k] = (tau*d[k-1] - (m[k]-m[k-1])) / (tau + dt)            */
    const float dmeas = measurement - pid->prev_measurement;
    pid->derivative = (pid->tau * pid->derivative - dmeas) / (pid->tau + dt);
    const float d = pid->kd * pid->derivative;

    /* Integral (trapezoidal), tentatively */
    float integrator = pid->integrator +
                       0.5f * pid->ki * dt * (error + pid->prev_error);
    integrator = clampf(integrator, pid->int_min, pid->int_max);

    float unclamped = feedforward + p + integrator + d;

    /* Anti-windup: if the output saturates and the error would push it
     * further into saturation, keep the previous integrator value. */
    if ((unclamped > pid->out_max && error > 0.0f) ||
        (unclamped < pid->out_min && error < 0.0f)) {
        integrator = pid->integrator;
        unclamped  = feedforward + p + integrator + d;
    }

    pid->integrator       = integrator;
    pid->prev_measurement = measurement;
    pid->prev_error       = error;
    pid->output           = clampf(unclamped, pid->out_min, pid->out_max);

    return pid->output;
}
