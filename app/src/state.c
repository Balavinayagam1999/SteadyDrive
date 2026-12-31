// state.c — shared settings + measurements behind one mutex. See state.h.

#include "state.h"

#include <pthread.h>
#include <string.h>

static SystemState s_state;
static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER;

void state_init(float target_rpm, float kp, float ki, float kd, float k_ff)
{
    pthread_mutex_lock(&s_lock);
    memset(&s_state, 0, sizeof s_state);
    s_state.target_rpm = target_rpm;
    s_state.mode = MODE_STOPPED;
    s_state.kp = kp;
    s_state.ki = ki;
    s_state.kd = kd;
    s_state.k_ff = k_ff;
    pthread_mutex_unlock(&s_lock);
}

void state_get(SystemState *out)
{
    pthread_mutex_lock(&s_lock);
    *out = s_state;
    pthread_mutex_unlock(&s_lock);
}

void state_setTarget(float rpm)
{
    pthread_mutex_lock(&s_lock);
    s_state.target_rpm = rpm;
    pthread_mutex_unlock(&s_lock);
}

void state_setMode(ControlMode mode)
{
    pthread_mutex_lock(&s_lock);
    s_state.mode = s_state.faults ? MODE_STOPPED : mode;
    pthread_mutex_unlock(&s_lock);
}

void state_setGains(float kp, float ki, float kd)
{
    pthread_mutex_lock(&s_lock);
    s_state.kp = kp;
    s_state.ki = ki;
    s_state.kd = kd;
    pthread_mutex_unlock(&s_lock);
}

void state_setKFF(float k_ff)
{
    pthread_mutex_lock(&s_lock);
    s_state.k_ff = k_ff;
    pthread_mutex_unlock(&s_lock);
}

void state_setMeasurements(float rpm, float weight_kg, bool weight_valid,
                           float pid_out, float ff_out, float power_sent, unsigned long overruns)
{
    pthread_mutex_lock(&s_lock);
    s_state.rpm = rpm;
    s_state.weight_kg = weight_kg;
    s_state.weight_valid = weight_valid;
    s_state.pid_out = pid_out;
    s_state.ff_out = ff_out;
    s_state.power_sent = power_sent;
    s_state.loop_overruns = overruns;
    pthread_mutex_unlock(&s_lock);
}

void state_latchFault(unsigned fault)
{
    pthread_mutex_lock(&s_lock);
    s_state.faults |= fault;
    s_state.mode = MODE_STOPPED;
    pthread_mutex_unlock(&s_lock);
}

void state_start(void)
{
    pthread_mutex_lock(&s_lock);
    s_state.faults = 0;
    s_state.mode = MODE_PID_ONLY;
    pthread_mutex_unlock(&s_lock);
}

void state_stop(void)
{
    pthread_mutex_lock(&s_lock);
    s_state.mode = MODE_STOPPED;
    pthread_mutex_unlock(&s_lock);
}

unsigned state_getFaults(void)
{
    pthread_mutex_lock(&s_lock);
    unsigned f = s_state.faults;
    pthread_mutex_unlock(&s_lock);
    return f;
}
