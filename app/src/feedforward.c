#include "feedforward.h"

#include <stddef.h>

void ff_init(ff_t *ff, const ff_config_t *cfg)
{
    if (ff == NULL || cfg == NULL) {
        return;
    }

    ff->cfg = *cfg;
    if (ff->cfg.v_deadband < 0.0f) ff->cfg.v_deadband = -ff->cfg.v_deadband;
    if (ff->cfg.accel_tau  < 0.0f) ff->cfg.accel_tau  = 0.0f;

    ff_reset(ff);
}

void ff_reset(ff_t *ff)
{
    if (ff == NULL) {
        return;
    }

    ff->prev_velocity = 0.0f;
    ff->accel         = 0.0f;
    ff->initialized   = false;
}

void ff_set_gains(ff_t *ff, float ks, float kv, float ka)
{
    if (ff == NULL) {
        return;
    }

    ff->cfg.ks = ks;
    ff->cfg.kv = kv;
    ff->cfg.ka = ka;
}

float ff_compute(const ff_t *ff, float velocity, float accel)
{
    if (ff == NULL) {
        return 0.0f;
    }

    float static_term = 0.0f;
    if (velocity > ff->cfg.v_deadband) {
        static_term = ff->cfg.ks;
    } else if (velocity < -ff->cfg.v_deadband) {
        static_term = -ff->cfg.ks;
    }

    return static_term + ff->cfg.kv * velocity + ff->cfg.ka * accel;
}

float ff_update(ff_t *ff, float velocity_setpoint, float dt)
{
    if (ff == NULL) {
        return 0.0f;
    }

    if (!ff->initialized) {
        ff->prev_velocity = velocity_setpoint;
        ff->accel         = 0.0f;
        ff->initialized   = true;
    } else if (dt > 0.0f) {
        const float raw = (velocity_setpoint - ff->prev_velocity) / dt;
        const float tau = ff->cfg.accel_tau;
        /* First-order low-pass: a += (raw - a) * dt / (tau + dt) */
        ff->accel += (raw - ff->accel) * dt / (tau + dt);
        ff->prev_velocity = velocity_setpoint;
    }

    return ff_compute(ff, velocity_setpoint, ff->accel);
}

float ff_volts_to_duty(float volts, float v_bus)
{
    if (v_bus <= 0.0f) {
        return 0.0f;
    }

    float duty = volts / v_bus;
    if (duty >  1.0f) duty =  1.0f;
    if (duty < -1.0f) duty = -1.0f;
    return duty;
}
