// state.h — the one shared struct between main (settings) and the control
// thread (measurements), behind a single mutex.
//
// Every function locks only long enough to copy a few fields, so the control
// thread never waits on I/O or printf.

#ifndef STATE_H
#define STATE_H

#include <stdbool.h>

typedef enum { MODE_STOPPED = 0, MODE_PID_ONLY } ControlMode;

// Fault bits. Faults latch: once set, mode is forced to STOPPED and stays there.
#define FAULT_STALL  (1u << 0)
#define FAULT_DIRECTION (1u << 1)   // driving forward but rpm < -20 (motor or encoder wired backwards)
#define FAULT_OVERSPEED (1u << 2)   // rpm > 300

// Highest target the motor can actually reach (measured ≈ 248 RPM at 12.3 V).
#define MAX_TARGET_RPM  240.0f

typedef struct {
    // Settings (written by main / later the UI)
    float       target_rpm;
    ControlMode mode;
    float       kp, ki, kd;
    float       k_ff;          // weight feedforward: extra % of motor power per kg on the load cell

    // Measurements (written by the control thread every 10 ms)
    float       rpm;
    float       weight_kg;     // 0 when the load cell isn't fresh
    bool        weight_valid;
    float       pid_out;       // feedback part of the output (P + I + D), %
    float       ff_out;        // feedforward part (k_ff × weight), %
    float       power_sent;    // %
    unsigned long loop_overruns;

    unsigned    faults;        // FAULT_* bits
} SystemState;

// Set defaults: mode STOPPED, no faults, zeros.
void state_init(float target_rpm, float kp, float ki, float kd, float k_ff);

// Copy the whole struct.
void state_get(SystemState *out);

// Settings
void state_setTarget(float rpm);
void state_setMode(ControlMode mode);      // ignored (stays STOPPED) while a fault is latched
void state_setGains(float kp, float ki, float kd);
void state_setKFF(float k_ff);

// Control thread
void state_setMeasurements(float rpm, float weight_kg, bool weight_valid,
                           float pid_out, float ff_out, float power_sent, unsigned long overruns);
void state_latchFault(unsigned fault);     // sets the bit and forces MODE_STOPPED

// UI start/stop. state_start() clears any latched fault (the motor is already
// stopped, so the condition is gone) and runs in PID mode; the control thread
// resets the PID on the way in.
void state_start(void);
void state_stop(void);
unsigned state_getFaults(void);

#endif // STATE_H
