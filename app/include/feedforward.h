#ifndef FEEDFORWARD_H
#define FEEDFORWARD_H

#include <stdbool.h>

/*
 * Motor feedforward (permanent-magnet DC motor model):
 *
 *   V = kS * sign(v) + kV * v + kA * a
 *
 *   kS  static friction voltage [V]
 *   kV  velocity gain           [V / (unit/s)]
 *   kA  acceleration gain       [V / (unit/s^2)]
 *
 * Output is in volts, so gains stay valid as supply voltage changes.
 * Use ff_volts_to_duty() with the measured bus voltage to get PWM duty.
 *
 * Velocity units are whatever you choose (rad/s, RPM, counts/s);
 * just identify the gains in the same units.
 */

typedef struct {
    float ks;
    float kv;
    float ka;

    /* |v| below this is treated as "stopped": the kS term is dropped so the
     * motor doesn't chatter around zero. Same units as velocity. */
    float v_deadband;

    /* Low-pass time constant [s] for the acceleration estimate derived from
     * the velocity setpoint in ff_update(). 0 = unfiltered. */
    float accel_tau;
} ff_config_t;

typedef struct {
    ff_config_t cfg;

    /* State for ff_update() */
    float prev_velocity;
    float accel;
    bool  initialized;
} ff_t;

void  ff_init(ff_t *ff, const ff_config_t *cfg);
void  ff_reset(ff_t *ff);
void  ff_set_gains(ff_t *ff, float ks, float kv, float ka);

/* Stateless: voltage for a given velocity and acceleration. */
float ff_compute(const ff_t *ff, float velocity, float accel);

/*
 * Stateful: derives acceleration from successive velocity setpoints
 * (filtered by accel_tau) and returns the feedforward voltage.
 * Call once per control period with the velocity *setpoint*.
 */
float ff_update(ff_t *ff, float velocity_setpoint, float dt);

/* Convert a voltage command to PWM duty in [-1, 1] given bus voltage. */
float ff_volts_to_duty(float volts, float v_bus);

#endif /* FEEDFORWARD_H */
