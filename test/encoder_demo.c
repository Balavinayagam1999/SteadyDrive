// encoder_demo.c — prints count and RPM from the encoder HAL module.
//
// Build (on the board, from the repo root):
//   gcc -O2 -Wall -Ihal/include -o encoder_demo test/encoder_demo.c hal/src/encoder.c -lgpiod -lpthread
// Run:
//   sudo ./encoder_demo        (Ctrl+C to quit)
//
// To measure counts per revolution: start at 0, turn the OUTPUT shaft exactly
// one full turn by hand, read the count, and set ENCODER_COUNTS_PER_REV in
// hal/src/encoder.c.

#include "hal/encoder.h"

#include <signal.h>
#include <stdio.h>
#include <unistd.h>

static volatile sig_atomic_t stop = 0;
static void on_signal(int sig) { (void)sig; stop = 1; }

int main(void)
{
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    if (encoder_init() != 0) return 1;

    printf("Encoder running. Turn the shaft (or run the motor). Ctrl+C to quit.\n");
    while (!stop) {
        printf("\rcount %8ld   rpm %7.1f   raw %7.1f   missed %ld   %s   ",
               encoder_getCount(), encoder_getRpm(), encoder_getRawRpm(),
               encoder_getMissedSteps(), encoder_isStalled(200) ? "stopped" : "moving ");
        fflush(stdout);
        usleep(100000);
    }

    printf("\nFinal count: %ld\n", encoder_getCount());
    encoder_cleanup();
    return 0;
}