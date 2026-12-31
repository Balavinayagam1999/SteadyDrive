
// motor_demo.c — first powered spin through the motor driver, with the encoder.
//
// Steps power 10 → 20 → 30 → 40 % forward (2 s each), stops, then the same in
// reverse, printing encoder RPM as it goes. Ctrl+C stops the motor at once.
//
// SAFETY: wheel OFF the first time, motor clamped, hand on the e-stop.
//
// Before running (every boot):  sudo beagle-pwm-export --pin hat-32
//
// Build (on the board, from the repo root):
//   gcc -O2 -Wall -Ihal/include -o motor_demo test/motor_demo.c hal/src/motor.c hal/src/encoder.c -lgpiod -lpthread -lm
// Run:
//   sudo ./motor_demo
 
#include "hal/encoder.h"
#include "hal/motor.h"
 
#include <signal.h>
#include <stdio.h>
#include <unistd.h>
 
#define MAX_TEST_PCT 100
#define STEP_PCT     10
#define HOLD_MS      2000
#define LOOP_MS      10
 
static volatile sig_atomic_t stop = 0;
static void on_signal(int sig) { (void)sig; stop = 1; }
 
// Ramp to `target` and hold it for HOLD_MS, calling motor_setPower every
// LOOP_MS like the real control loop will. Prints RPM every 200 ms.
static int hold(float target)
{
    for (int t = 0; t < HOLD_MS && !stop; t += LOOP_MS) {
        motor_setPower(target);
        if (t % 200 == 0) {
            printf("power %6.1f %%   rpm %7.1f   count %8ld\n",
                   motor_getPower(), encoder_getRpm(), encoder_getCount());
            fflush(stdout);
        }
        usleep(LOOP_MS * 1000);
    }
    return stop ? -1 : 0;
}
 
int main(void)
{
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);
 
    if (encoder_init() != 0) return 1;
    if (motor_init() != 0) { encoder_cleanup(); return 1; }
 
    printf("Motor demo: up to %d %%. Ctrl+C or e-stop to stop.\n\nForward\n", MAX_TEST_PCT);
    for (int p = STEP_PCT; p <= MAX_TEST_PCT && !stop; p += STEP_PCT)
        if (hold((float)p) < 0) break;
 
    if (!stop) { printf("\nStopping\n"); hold(0.0f); }
 
    if (!stop) printf("\nReverse\n");
    for (int p = STEP_PCT; p <= MAX_TEST_PCT && !stop; p += STEP_PCT)
        if (hold((float)-p) < 0) break;
 
    motor_stop();
    printf("\nStopped.\n");
    motor_cleanup();
    encoder_cleanup();
    return 0;
}
 