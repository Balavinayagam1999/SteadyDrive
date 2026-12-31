// motor.h — SteadyDrive HAL: DC motor through the DFRobot DRI0041 driver
//
// Power:     hardware PWM on header pin 32 (GPIO12) → driver ENA
// Direction: header pin 36 (GPIO16) → IN1, header pin 38 (GPIO20) → IN2
//
// One-time setup on the board (see docs or the course PWM guide):
//   1. In /boot/firmware/extlinux/extlinux.conf, under "label microSD (default)", add
//        fdtoverlays /overlays/k3-am67a-beagley-ai-pwm-epwm0-gpio12.dtbo
//      then reboot.
//   2. Every boot:  sudo beagle-pwm-export --pin hat-32
//      (check: ls /dev/hat/pwm/GPIO12)

#ifndef HAL_MOTOR_H
#define HAL_MOTOR_H

// Open the PWM channel and direction pins, motor stopped.
// Returns 0 on success, -1 on error (message printed).
int   motor_init(void);

// Stop the motor and release everything. Safe to call twice.
void  motor_cleanup(void);

// Power in percent, -100..100. Positive = forward, negative = reverse,
// 0 = stop. Values outside the range are clamped. Changes are rate-limited
// (see MOTOR_MAX_STEP_PCT in motor.c) to avoid current spikes.
void  motor_setPower(float percent);

// Last power actually applied (after clamping and rate limiting).
float motor_getPower(void);

// Immediately cut power (no rate limit) and set both direction pins low.
void  motor_stop(void);

#endif // HAL_MOTOR_H