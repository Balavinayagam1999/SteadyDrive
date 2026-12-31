// main.c — SteadyDrive controller entry point.
//
// Starts the hardware, starts the 100 Hz control thread in PID mode, prints
// target / rpm / weight / power once a second, and shuts down cleanly on
// Ctrl+C or SIGTERM (motor stopped first, then everything released in
// reverse order of start-up).
//
// Usage:  sudo ./steadydrive [target_rpm] [kp] [ki] [kd] [k_ff]
//   target_rpm  default 150        kp %/RPM      default 0.20
//   ki %/(RPM·s) default 1.00      kd %·s/RPM    default 0.00
//   k_ff   weight feedforward: extra % of motor power per kg of pad force on
//          the load cell, default 0 (plain PID). To measure it: run with k_ff 0, note
//          the steady power with no pad force and with a known force; k_ff =
//          (power difference) / (force difference in kg).
//
// Before running (every boot):  sudo beagle-pwm-export --pin hat-32

#include "control.h"
#include "net.h"
#include "state.h"

#include "hal/encoder.h"
#include "hal/hx711.h"
#include "hal/ina260.h"
#include "hal/motor.h"

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#define DEF_TARGET_RPM  150.0f
#define DEF_KP          0.20f
#define DEF_KI          1.00f
#define DEF_KD          0.00f
#define DEF_K_FF        0.0f

static volatile sig_atomic_t s_quit = 0;
static void on_signal(int sig) { (void)sig; s_quit = 1; }

static int parse_float(const char *s, float *out)
{
    char *end;
    float v = strtof(s, &end);
    if (end == s || *end != '\0') return -1;
    *out = v;
    return 0;
}

int main(int argc, char **argv)
{
    float args[5] = { DEF_TARGET_RPM, DEF_KP, DEF_KI, DEF_KD, DEF_K_FF };
    if (argc > 6 || (argc > 1 && (!strcmp(argv[1], "-h") || !strcmp(argv[1], "--help")))) {
        fprintf(stderr, "usage: %s [target_rpm] [kp] [ki] [kd] [k_ff]\n", argv[0]);
        return argc > 6 ? 1 : 0;
    }
    for (int i = 1; i < argc; i++) {
        if (parse_float(argv[i], &args[i - 1]) != 0 || args[i - 1] < 0.0f) {
            fprintf(stderr, "argument %d ('%s') must be a number >= 0\n", i, argv[i]);
            return 1;
        }
    }
    if (args[0] > MAX_TARGET_RPM) {
        fprintf(stderr, "target %.0f RPM is above the motor's reach (max %.0f)\n", args[0], MAX_TARGET_RPM);
        return 1;
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof sa);
    sa.sa_handler = on_signal;
    sigaction(SIGINT, &sa, NULL);
    sigaction(SIGTERM, &sa, NULL);

    state_init(args[0], args[1], args[2], args[3], args[4]);

    // ---- start-up: motor first so the outputs are driven low straight away ----
    if (motor_init() != 0) {
        fprintf(stderr, "Run first: sudo beagle-pwm-export --pin hat-32\n");
        return 1;
    }
    if (encoder_init() != 0) {
        motor_cleanup();
        return 1;
    }
    int haveHx711 = hx711_init() == 0;
    if (haveHx711) printf("Load cell: taring for ~3 s, keep the platform empty.\n");
    else           printf("Load cell: not available, running with weight = 0.\n");

    int haveIna = ina260_init(INA260_DEFAULT_BUS, INA260_DEFAULT_ADDR) == 0 &&
                  ina260_startSampling(50) == 0;
    if (!haveIna) { ina260_cleanup(); printf("INA260: not available, no current/power readings.\n"); }

    if (control_start() != 0) {
        if (haveIna) ina260_cleanup();
        if (haveHx711) hx711_cleanup();
        encoder_cleanup();
        motor_cleanup();
        return 1;
    }

    int haveNet = net_start(NET_DEFAULT_PORT) == 0;
    if (haveNet) printf("Web UI status: UDP 127.0.0.1:%d (start the UI with: cd steadydrive-server && node server.js)\n", NET_DEFAULT_PORT);
    else         printf("Web UI status: unavailable, continuing without it.\n");

    printf("SteadyDrive: target %.0f RPM, Kp %.3f Ki %.3f Kd %.3f, k_ff %.1f %%/kg. Ctrl+C to stop.\n\n",
           args[0], args[1], args[2], args[3], args[4]);
    printf("  time   target     rpm   weight kg   pid %%    ff %%   power %%   motor A\n");
    state_setMode(MODE_PID_ONLY);

    // ---- status once a second; check for Ctrl+C every 100 ms ----
    unsigned reportedFaults = 0;
    for (int tick = 0; !s_quit; tick++) {
        if (tick % 10 == 0) {
            SystemState st;
            state_get(&st);
            char weight[16];
            if (st.weight_valid) snprintf(weight, sizeof weight, "%8.3f", st.weight_kg);
            else                 snprintf(weight, sizeof weight, "%8s", "--");
            char amps[16];
            float mA;
            if (haveIna && ina260_getLatest(&mA, NULL, NULL, 500) == 0) snprintf(amps, sizeof amps, "%7.3f", mA / 1000.0f);
            else snprintf(amps, sizeof amps, "%7s", "--");
            printf("%5ds   %6.1f  %6.1f   %s   %6.1f  %6.1f   %6.1f   %s%s\n",
                   tick / 10, st.target_rpm, st.rpm, weight, st.pid_out, st.ff_out, st.power_sent, amps,
                   st.loop_overruns ? "   (overruns)" : "");
            if (st.faults & ~reportedFaults) {
                if (st.faults & FAULT_STALL)
                    printf("FAULT: STALL — motor stopped and latched. Check the shaft, then press Start on the web page (or restart).\n");
                if (st.faults & FAULT_DIRECTION)
                    printf("FAULT: WRONG DIRECTION — rpm went negative while driving forward. Motor leads or encoder\n"
                           "       A/B are swapped (or flip MOTOR_DIRECTION / ENCODER_DIRECTION). Motor stopped. Fix it, then restart.\n");
                if (st.faults & FAULT_OVERSPEED)
                    printf("FAULT: OVERSPEED — rpm above 300. Motor stopped. Ctrl+C to exit.\n");
            }
            reportedFaults = st.faults;     // cleared from the UI → a new fault prints again
            fflush(stdout);
        }
        usleep(100000);
    }

    // ---- shutdown: motor first, then reverse order of start-up ----
    printf("\nStopping...\n");
    state_setMode(MODE_STOPPED);
    motor_stop();
    if (haveNet) net_stop();
    control_stop();
    if (haveIna) ina260_cleanup();
    if (haveHx711) {
        Hx711Counts c;
        hx711_getCounts(&c);
        printf("Load cell reads: %ld ok, %ld saturated, %ld timeout, %ld timing, %ld gpio errors\n",
               c.ok, c.saturated, c.timeout, c.timing, c.gpio);
        hx711_cleanup();
    }
    encoder_cleanup();
    motor_cleanup();
    printf("Stopped.\n");
    return 0;
}
