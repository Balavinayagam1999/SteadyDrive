#ifndef PID_H
#define PID_H

#include <stdbool.h>

/*
 * Discrete PID controller.
 *
 *   u = ff + Kp*e + I - Kd * d(measurement)/dt   (D filtered)
 *
 * - Derivative is taken on the measurement, not the error, so setpoint
 *   steps don't produce a derivative kick.
 * - The derivative term is low-pass filtered (first order, time constant tau).
 * - The integrator is stored already multiplied by Ki, so gains can be
 *   changed at runtime without a jump in output.
 * - Anti-windup: the integrator is clamped and stops accumulating while
 *   the output is saturated in the same direction as the error.
 */

typedef struct {
    /* Gains */
    float kp;
    float ki;
    float kd;

    /* Derivative low-pass filter time constant [s]. 0 = unfiltered. */
    float tau;

    /* Output limits */
    float out_min;
    float out_max;

    /* Integrator limits (in output units) */
    float int_min;
    float int_max;

    /* State */
    float integrator;
    float derivative;
    float prev_measurement;
    float prev_error;
    float output;
    bool  initialized;
} pid_ctrl_t;

typedef struct {
    float kp, ki, kd;
    float tau;
    float out_min, out_max;
} pid_config_t;

/* Initialise the controller. Integrator limits default to the output limits. */
void  pid_init(pid_ctrl_t *pid, const pid_config_t *cfg);

/* Clear internal state (integrator, derivative, history). Gains are kept. */
void  pid_reset(pid_ctrl_t *pid);

/* Change gains at runtime (bumpless). */
void  pid_set_gains(pid_ctrl_t *pid, float kp, float ki, float kd);

/* Change output limits; integrator limits follow. */
void  pid_set_limits(pid_ctrl_t *pid, float out_min, float out_max);

/*
 * Run one controller step.
 *   setpoint     desired value
 *   measurement  measured value
 *   feedforward  open-loop term added to output (pass 0 if unused)
 *   dt           time since last call [s], must be > 0
 * Returns the clamped control output.
 */
float pid_update(pid_ctrl_t *pid, float setpoint, float measurement,
                 float feedforward, float dt);

#endif /* PID_H */
