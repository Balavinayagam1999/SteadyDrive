// ina260.h — SteadyDrive HAL: INA260 current / voltage / power sensor (I2C)
//
// Wiring (high side, see docs/pinmap.md):
//   motor supply + → Vin+,  Vin− → DRI0041 motor power +,  VBus tied to Vin−
//   VCC 3.3 V, GND to the board GND rail (motor-supply − also on that rail)
//   SDA header pin 3, SCL header pin 5  →  /dev/i2c-1, address 0x40
//
// Usage:
//     ina260_init(1, 0x40);
//     float mA, mV, mW;
//     if (ina260_read(&mA, &mV, &mW) == 0) { ... }
//     ina260_cleanup();
//
// The chip is set to continuous mode, 1.1 ms conversions, 4-sample averaging,
// so a new reading is ready about every 9 ms. ina260_read() takes the mutex
// and does three short I2C transfers (well under 1 ms); it is safe to call
// from any thread, but is meant for one sampling thread (§4 of the guidelines).

#ifndef HAL_INA260_H
#define HAL_INA260_H

#define INA260_DEFAULT_BUS   1
#define INA260_DEFAULT_ADDR  0x40

// Open the bus, check the chip ID, write the configuration.
// Returns 0 on success, -1 on error (message printed).
int  ina260_init(int bus, int addr);

// Latest values: current in mA (signed, + = into Vin+), bus voltage in mV,
// power in mW. Any pointer may be NULL. Returns 0 on success, -1 on an I2C
// error (outputs unchanged).
int  ina260_read(float *mA, float *mV, float *mW);

// Start a background thread that reads the chip every period_ms and keeps the
// latest values, so callers (the UI status) never wait on I2C.
// Returns 0 on success, -1 on error. Call after ina260_init().
int  ina260_startSampling(int period_ms);

// Latest sampled values. Returns 0 if a sample newer than max_age_ms exists,
// -1 otherwise (sampling not started, or the chip stopped answering).
int  ina260_getLatest(float *mA, float *mV, float *mW, int max_age_ms);

// Stop the sampling thread (if running) and close the bus. Safe to call twice.
void ina260_cleanup(void);

#endif // HAL_INA260_H
