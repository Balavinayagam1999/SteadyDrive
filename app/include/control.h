// control.h — the 100 Hz control thread (PROGRAM_GUIDELINES §4–5).
//
// Reads settings from state, runs the PID on encoder RPM with weight
// feedforward (k_ff × load-cell kg, the felt pad's force on the wheel),
// drives the motor, and writes the results back into state. Needs
// motor_init() and encoder_init() first; the HX711 is optional (weight = 0
// when it isn't fresh).

#ifndef CONTROL_H
#define CONTROL_H

// Start the thread. Returns 0 on success, -1 on error (message printed).
int  control_start(void);

// Stop and join the thread; the motor is stopped on the way out. Safe to call twice.
void control_stop(void);

#endif // CONTROL_H
