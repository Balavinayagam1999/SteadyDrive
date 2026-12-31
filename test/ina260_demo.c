// ina260_demo.c — reads the INA260 through the HAL driver (hal/src/ina260.c).
//
// Prints 10 readings a second for 3 s with the motor off, plus min/max/mean.
// With -m it then holds the motor at 50 % for 3 s and prints the same stats
// (needs sudo and the PWM export, like motor_demo).
//
// Run:  ./ina260_demo        or   sudo ./ina260_demo -m

#include "hal/ina260.h"
#include "hal/motor.h"

#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

static volatile sig_atomic_t stop = 0;
static void on_signal(int sig) { (void)sig; stop = 1; }

// Sample for `secs` at 10 Hz (calling motor_setPower each 10 ms if pct >= 0).
static void sample(const char *label, float pct, int secs)
{
    float minA = 1e9f, maxA = -1e9f, sumA = 0, minV = 1e9f, maxV = -1e9f, sumV = 0;
    int n = 0, errors = 0;

    printf("\n%s:\n", label);
    for (int tick = 0; tick < secs * 100 && !stop; tick++) {
        if (pct >= 0) motor_setPower(pct);
        if (tick % 10 == 0 && tick >= (pct > 0 ? 100 : 0)) {   // let the motor settle 1 s
            float mA, mV, mW;
            if (ina260_read(&mA, &mV, &mW) != 0) { errors++; }
            else {
                if (n % 5 == 0) printf("  %7.3f V   %7.1f mA   %6.0f mW\n", mV / 1000, mA, mW);
                minA = mA < minA ? mA : minA;  maxA = mA > maxA ? mA : maxA;  sumA += mA;
                minV = mV < minV ? mV : minV;  maxV = mV > maxV ? mV : maxV;  sumV += mV;
                n++;
            }
        }
        usleep(10000);
    }
    if (n)
        printf("  %d readings, %d errors   current %.1f..%.1f mA (mean %.1f)   voltage %.3f..%.3f V (mean %.3f)\n",
               n, errors, minA, maxA, sumA / n, minV / 1000, maxV / 1000, sumV / n / 1000);
    else
        printf("  no readings (%d errors)\n", errors);
}

int main(int argc, char **argv)
{
    int with_motor = argc > 1 && strcmp(argv[1], "-m") == 0;
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    if (ina260_init(INA260_DEFAULT_BUS, INA260_DEFAULT_ADDR) != 0) return 1;
    printf("INA260 ready on /dev/i2c-%d at 0x%02X (4-sample averaging)\n",
           INA260_DEFAULT_BUS, INA260_DEFAULT_ADDR);

    sample("Motor off", -1.0f, 3);

    if (with_motor && !stop) {
        if (motor_init() != 0) { ina260_cleanup(); return 1; }
        sample("Motor 50 %", 50.0f, 4);
        motor_stop();
        motor_cleanup();
    }

    ina260_cleanup();
    ina260_cleanup();   // must be safe to call twice
    printf("\nDone.\n");
    return 0;
}
