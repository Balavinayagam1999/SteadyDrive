// hx711_demo.c — load-cell test through the HAL driver (hal/src/hx711.c),
// the same code steadydrive uses.
//
// 1. Keep the platform EMPTY for the first ~3 s while it tares.
// 2. Then it prints the weight twice a second, plus the driver's read counts
//    (ok / saturated / timeout / timing / gpio), so a wiring fault shows up
//    as a climbing error count instead of just "no reading".
// 3. Put a known mass on the platform and compare.
//
// Optional calibration check:  ./hx711_demo 500   (you will place 500 g)
//   prints the error against 500 g and the COUNTS_PER_GRAM that would make
//   it exact.
//
// No motor involved; no sudo needed if you are in the gpio group.
// Stop steadydrive first — only one program can hold the HX711 pins.
//
// Build on the board (from ~/SteadyDrive):
//   gcc -O2 -Wall -pthread -Ihal/include -o hx711_demo test/hx711_demo.c hal/src/hx711.c -lgpiod

#include "hal/hx711.h"

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>

#define CURRENT_COUNTS_PER_GRAM 128.7   // must match hal/src/hx711.c

static volatile sig_atomic_t stop = 0;
static void on_signal(int sig) { (void)sig; stop = 1; }

int main(int argc, char **argv)
{
    double known_g = argc > 1 ? atof(argv[1]) : 0.0;

    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    if (hx711_init() != 0) {
        fprintf(stderr, "HX711 init failed. Is steadydrive (or hx711_test) still running?\n");
        return 1;
    }
    printf("Taring: keep the platform EMPTY for ~3 s...\n");

    int announced = 0;
    for (int tick = 0; !stop; tick++) {
        usleep(500000);
        Hx711Counts c;
        hx711_getCounts(&c);
        int fresh = hx711_isFresh(500);

        if (!fresh && tick >= 12) {          // 6 s and still nothing usable
            printf("no valid weight   reads: %ld ok, %ld saturated, %ld timeout, %ld timing, %ld gpio\n",
                   c.ok, c.saturated, c.timeout, c.timing, c.gpio);
            fflush(stdout);
            continue;
        }
        if (!fresh) continue;

        if (!announced) {
            printf("Tare done. Place a mass on the platform. Ctrl+C to stop.\n\n");
            announced = 1;
        }
        double g = hx711_getKg() * 1000.0;
        printf("%9.1f g   (%7.4f kg)   reads: %ld ok, %ld err",
               g, g / 1000.0, c.ok, c.saturated + c.timeout + c.timing + c.gpio);
        if (known_g > 0.0 && g > 0.2 * known_g)     // ignore empty-platform noise
            printf("   vs %.0f g: %+.1f %%  → COUNTS_PER_GRAM %.2f",
                   known_g, 100.0 * (g - known_g) / known_g, CURRENT_COUNTS_PER_GRAM * g / known_g);
        printf("\n");
        fflush(stdout);
    }

    Hx711Counts c;
    hx711_getCounts(&c);
    printf("\nReads: %ld ok, %ld saturated, %ld timeout, %ld timing, %ld gpio\n",
           c.ok, c.saturated, c.timeout, c.timing, c.gpio);
    hx711_cleanup();
    return 0;
}
