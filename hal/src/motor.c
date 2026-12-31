// motor.c — SteadyDrive HAL: DC motor through the DFRobot DRI0041 driver
//
// PWM:  /dev/hat/pwm/GPIO12 (header pin 32), set up per the course PWM guide.
// DIR:  GPIO16 (pin 36) → IN1, GPIO20 (pin 38) → IN2, via libgpiod v2.

#include "hal/motor.h"

#include <gpiod.h>
#include <math.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

// ---------------- configuration ----------------

#define PWM_DIR          "/dev/hat/pwm/GPIO12"
#define PWM_PERIOD_NS    50000          // 20 kHz: above hearing, fine for the DRI0041

// From:  gpioinfo GPIO16   and   gpioinfo GPIO20   on the board.
#define IN1_CHIP         "/dev/gpiochip3"   // GPIO16 (pin 36)
#define IN1_LINE         7                  // gpioinfo GPIO16
#define IN2_CHIP         "/dev/gpiochip3"   // GPIO20 (pin 38)
#define IN2_LINE         10                 // gpioinfo GPIO20

// If "forward" spins the wrong way, flip this (or swap the motor wires).
#define MOTOR_DIRECTION  1

// Largest change in power allowed per motor_setPower() call, in percent.
// With a 10 ms control loop, 5 % per call = 0 → 100 % in 0.2 s.
#define MOTOR_MAX_STEP_PCT 5.0f

// ---------------- internal state ----------------

typedef struct {
    struct gpiod_chip *chip;
    struct gpiod_line_request *req;
    unsigned int line;
} OutLine;

static OutLine s_in1, s_in2;
static FILE *s_dutyFile = NULL;
static bool s_ready = false;
static float s_power = 0.0f;
static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER;

// ---------------- helpers ----------------

static int pwm_write(const char *attr, long value)
{
    char path[128];
    snprintf(path, sizeof path, "%s/%s", PWM_DIR, attr);
    FILE *f = fopen(path, "w");
    if (!f) { fprintf(stderr, "motor: open %s: ", path); perror(""); return -1; }
    int ok = fprintf(f, "%ld", value) > 0;
    if (fclose(f) != 0) ok = 0;
    if (!ok) { fprintf(stderr, "motor: write %s=%ld: ", path, value); perror(""); }
    return ok ? 0 : -1;
}

// Fast path for the control loop: keep duty_cycle open and rewrite it.
static void pwm_set_duty(long ns)
{
    if (!s_dutyFile) return;
    rewind(s_dutyFile);
    fprintf(s_dutyFile, "%ld", ns);
    fflush(s_dutyFile);
}

static int open_out(OutLine *o, const char *chip_path, unsigned int line, const char *name)
{
    memset(o, 0, sizeof *o);
    o->line = line;
    o->chip = gpiod_chip_open(chip_path);
    if (!o->chip) { fprintf(stderr, "motor: open %s: ", chip_path); perror(""); return -1; }

    struct gpiod_line_settings *s = gpiod_line_settings_new();
    struct gpiod_line_config *lc = gpiod_line_config_new();
    struct gpiod_request_config *rc = gpiod_request_config_new();
    int ok = s && lc && rc;
    if (ok) {
        gpiod_line_settings_set_direction(s, GPIOD_LINE_DIRECTION_OUTPUT);
        gpiod_line_settings_set_output_value(s, GPIOD_LINE_VALUE_INACTIVE);
        ok = gpiod_line_config_add_line_settings(lc, &line, 1, s) == 0;
    }
    if (ok) {
        gpiod_request_config_set_consumer(rc, name);
        o->req = gpiod_chip_request_lines(o->chip, rc, lc);
        ok = o->req != NULL;
        if (!ok) { fprintf(stderr, "motor: request %s line %u: ", chip_path, line); perror(""); }
    }
    if (rc) gpiod_request_config_free(rc);
    if (lc) gpiod_line_config_free(lc);
    if (s)  gpiod_line_settings_free(s);
    return ok ? 0 : -1;
}

static void close_out(OutLine *o)
{
    if (o->req) {
        gpiod_line_request_set_value(o->req, o->line, GPIOD_LINE_VALUE_INACTIVE);
        gpiod_line_request_release(o->req);
    }
    if (o->chip) gpiod_chip_close(o->chip);
    memset(o, 0, sizeof *o);
}

static void set_out(OutLine *o, int high)
{
    if (o->req)
        gpiod_line_request_set_value(o->req, o->line,
            high ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE);
}

// dir: +1 forward, -1 reverse, 0 both low
static void set_direction(int dir)
{
    set_out(&s_in1, dir > 0);
    set_out(&s_in2, dir < 0);
}

static void apply(float pct)   // caller holds s_lock
{
    int dir = (pct > 0.0f) - (pct < 0.0f);
    float mag = fabsf(pct);
    pwm_set_duty((long)(PWM_PERIOD_NS * mag / 100.0f));
    set_direction(dir * MOTOR_DIRECTION);
    s_power = pct;
}

// ---------------- public API ----------------

int motor_init(void)
{
    if (s_ready) return 0;

    if (open_out(&s_in1, IN1_CHIP, IN1_LINE, "steadydrive-in1") < 0 ||
        open_out(&s_in2, IN2_CHIP, IN2_LINE, "steadydrive-in2") < 0)
        goto fail;

    // Order matters: duty must stay <= period, so zero duty first.
    pwm_write("enable", 0);
    if (pwm_write("duty_cycle", 0) < 0) goto fail;
    if (pwm_write("period", PWM_PERIOD_NS) < 0) goto fail;
    if (pwm_write("duty_cycle", 0) < 0) goto fail;
    if (pwm_write("enable", 1) < 0) goto fail;

    s_dutyFile = fopen(PWM_DIR "/duty_cycle", "w");
    if (!s_dutyFile) { perror("motor: open duty_cycle"); goto fail; }

    s_power = 0.0f;
    s_ready = true;
    return 0;

fail:
    fprintf(stderr, "motor: init failed. Did you run: sudo beagle-pwm-export --pin hat-32 ?\n");
    if (s_dutyFile) { fclose(s_dutyFile); s_dutyFile = NULL; }
    close_out(&s_in1);
    close_out(&s_in2);
    return -1;
}

void motor_cleanup(void)
{
    if (!s_ready) return;
    motor_stop();
    pthread_mutex_lock(&s_lock);
    if (s_dutyFile) { fclose(s_dutyFile); s_dutyFile = NULL; }
    pwm_write("enable", 0);
    close_out(&s_in1);
    close_out(&s_in2);
    s_ready = false;
    pthread_mutex_unlock(&s_lock);
}

void motor_setPower(float percent)
{
    if (!s_ready) return;
    if (isnan(percent)) percent = 0.0f;
    if (percent >  100.0f) percent =  100.0f;
    if (percent < -100.0f) percent = -100.0f;

    pthread_mutex_lock(&s_lock);
    float step = percent - s_power;
    if (step >  MOTOR_MAX_STEP_PCT) step =  MOTOR_MAX_STEP_PCT;
    if (step < -MOTOR_MAX_STEP_PCT) step = -MOTOR_MAX_STEP_PCT;
    float next = s_power + step;

    // Pass through zero when reversing so both direction pins are never
    // switched with power still applied.
    if ((s_power > 0.0f && next < 0.0f) || (s_power < 0.0f && next > 0.0f))
        next = 0.0f;

    apply(next);
    pthread_mutex_unlock(&s_lock);
}

float motor_getPower(void)
{
    pthread_mutex_lock(&s_lock);
    float p = s_power;
    pthread_mutex_unlock(&s_lock);
    return p;
}

void motor_stop(void)
{
    if (!s_ready) return;
    pthread_mutex_lock(&s_lock);
    apply(0.0f);
    pthread_mutex_unlock(&s_lock);
}