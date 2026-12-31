// hx711.h — SteadyDrive HAL: HX711 load-cell amplifier (bit-banged GPIO)
//
// Wiring (from loadcell/hx711_test.c):
//   VIN 3.3 V (pin 1), GND (pin 6), DATA pin 11 (gpiochip3/8), SCK pin 13 (gpiochip2/33)
//
// hx711_init() starts a background thread that reads the chip (10 or 80
// samples/s depending on the RATE pin; this board runs at 80). It waits 1 s
// for the chip to settle, tares on the median of the next 30 samples (keep
// the platform empty), then reports the median of the last 10 samples. The getters only copy the
// latest value, so they never block and are safe to call from the 100 Hz
// control thread.

#ifndef HAL_HX711_H
#define HAL_HX711_H

#include <stdbool.h>

// Load-cell capacity in kg (full scale). Used by the web UI's tank gauge, and
// later for an OVERLOAD fault. PLACEHOLDER — set to the rating on the bar.
#define HX711_MAX_KG  1.0f

// Request the GPIO lines and start the reader thread.
// Returns 0 on success, -1 on error (message printed).
int   hx711_init(void);

// Stop the thread, drive SCK low, release the lines. Safe to call twice.
void  hx711_cleanup(void);

// Filtered, tared weight in kg. 0 until the tare has finished.
float hx711_getKg(void);

// True if tared and a valid sample arrived within the last max_age_ms.
bool  hx711_isFresh(int max_age_ms);

// Running totals since init, for diagnosing a load cell that never gets fresh.
typedef struct { long ok, saturated, gpio, timing, timeout; } Hx711Counts;
void  hx711_getCounts(Hx711Counts *out);

#endif // HAL_HX711_H
