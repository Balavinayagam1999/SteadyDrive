// encoder.h — SteadyDrive HAL: quadrature encoder on the motor (FIT0186)
//
// Reads encoder A and B through the level shifter on two GPIO lines
// (libgpiod v2), decodes direction, and keeps a running count plus a
// filtered speed in RPM of the gearbox output shaft.
//
// A background thread does all GPIO work. The getters only copy values,
// so they are fast and safe to call from the control loop.
//
// Usage:
//     encoder_init();
//     ... encoder_getRpm(), encoder_getCount() ...
//     encoder_cleanup();

#ifndef HAL_ENCODER_H
#define HAL_ENCODER_H

#include <stdbool.h>

// Start the encoder thread. Returns 0 on success, -1 on error (message printed).
int   encoder_init(void);

// Stop the thread and release the GPIO lines. Safe to call twice.
void  encoder_cleanup(void);

// Signed position in counts since init (or last reset). Forward = positive.
long  encoder_getCount(void);
void  encoder_resetCount(void);

// Filtered output-shaft speed in RPM, updated every ENCODER_SPEED_PERIOD_MS.
// Positive = forward, negative = reverse.
float encoder_getRpm(void);

// Raw (unfiltered) RPM from the last speed window. Useful for checking noise.
float encoder_getRawRpm(void);

// Number of skipped quadrature states seen (missed edges). Should stay 0.
long  encoder_getMissedSteps(void);

// True if the encoder count hasn't changed for longer than ms milliseconds.
// Used by the safety code for stall detection.
bool  encoder_isStalled(int ms);

#endif // HAL_ENCODER_H