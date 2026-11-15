#include <gpiod.h>
#include <stdint.h>
#include <stdio.h>
#include <time.h>
#include <unistd.h>

/*
 * BeagleY-AI connections:
 *
 * HX711 VIN  -> physical pin 1  (3.3 V)
 * HX711 GND  -> physical pin 6  (ground)
 * HX711 DATA -> physical pin 11 (gpiochip3, line 8)
 * HX711 SCK  -> physical pin 13 (gpiochip2, line 33)
 */

#define DATA_CHIP "/dev/gpiochip3"
#define DATA_LINE 8U

#define CLOCK_CHIP "/dev/gpiochip2"
#define CLOCK_LINE 33U

#define SAMPLE_COUNT 30
#define READY_TIMEOUT_NS 2000000000LL
#define MAX_PULSE_NS 50000LL

static int64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);

    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

static void delay_us(unsigned int us)
{
    int64_t end = now_ns() + (int64_t)us * 1000;

    while (now_ns() < end) {
        /* Busy wait for short clock pulses. */
    }
}

static struct gpiod_line_request *request_pin(
    const char *path,
    unsigned int offset,
    enum gpiod_line_direction direction)
{
    struct gpiod_chip *chip = gpiod_chip_open(path);

    if (!chip)
        return NULL;

    struct gpiod_line_settings *settings =
        gpiod_line_settings_new();

    struct gpiod_line_config *config =
        gpiod_line_config_new();

    struct gpiod_request_config *request_config =
        gpiod_request_config_new();

    struct gpiod_line_request *request = NULL;

    if (!settings || !config || !request_config)
        goto cleanup;

    if (gpiod_line_settings_set_direction(
            settings, direction) < 0)
        goto cleanup;

    if (direction == GPIOD_LINE_DIRECTION_OUTPUT) {
        if (gpiod_line_settings_set_output_value(
                settings,
                GPIOD_LINE_VALUE_INACTIVE) < 0)
            goto cleanup;
    }

    if (gpiod_line_config_add_line_settings(
            config, &offset, 1, settings) < 0)
        goto cleanup;

    gpiod_request_config_set_consumer(
        request_config, "hx711-test");

    request = gpiod_chip_request_lines(
        chip, request_config, config);

cleanup:
    if (request_config)
        gpiod_request_config_free(request_config);

    if (config)
        gpiod_line_config_free(config);

    if (settings)
        gpiod_line_settings_free(settings);

    gpiod_chip_close(chip);

    return request;
}

static int set_clock(
    struct gpiod_line_request *clock,
    int high)
{
    return gpiod_line_request_set_value(
        clock,
        CLOCK_LINE,
        high ? GPIOD_LINE_VALUE_ACTIVE
             : GPIOD_LINE_VALUE_INACTIVE);
}

/*
 * Generate one clock pulse.
 *
 * Returns:
 *   0: success
 *   1: pulse may have exceeded the timing limit
 *  -1: GPIO operation failed
 */
static int pulse(struct gpiod_line_request *clock)
{
    int64_t start = now_ns();

    if (set_clock(clock, 1) < 0)
        return -1;

    delay_us(1);

    if (set_clock(clock, 0) < 0)
        return -1;

    int64_t elapsed = now_ns() - start;

    delay_us(1);

    return elapsed > MAX_PULSE_NS ? 1 : 0;
}

int main(void)
{
    int result = 0;

    struct gpiod_line_request *clock = request_pin(
        CLOCK_CHIP,
        CLOCK_LINE,
        GPIOD_LINE_DIRECTION_OUTPUT);

    if (!clock) {
        perror("Cannot request SCK");
        return 1;
    }

    struct gpiod_line_request *data = request_pin(
        DATA_CHIP,
        DATA_LINE,
        GPIOD_LINE_DIRECTION_INPUT);

    if (!data) {
        perror("Cannot request DATA");
        gpiod_line_request_release(clock);
        return 1;
    }

    /*
     * Deliberate HX711 power-down/reset:
     * hold SCK HIGH, then return it LOW.
     */
    if (set_clock(clock, 1) < 0)
        goto gpio_error;

    usleep(1000);

    if (set_clock(clock, 0) < 0)
        goto gpio_error;

    usleep(500000);

    puts("HX711 raw reading test");
    puts("Gently load and unload the platform.");
    puts("These readings are NOT grams yet.");
    fflush(stdout);

    for (int sample = 0; sample < SAMPLE_COUNT; sample++) {
        int value;
        int64_t deadline = now_ns() + READY_TIMEOUT_NS;

        /* Wait until DATA goes LOW: conversion ready. */
        while (1) {
            value = gpiod_line_request_get_value(
                data, DATA_LINE);

            if (value < 0)
                goto gpio_error;

            if (value == 0)
                break;

            if (now_ns() >= deadline) {
                puts("Timeout: HX711 did not become ready.");
                result = 1;
                goto cleanup;
            }

            usleep(1000);
        }

        uint32_t raw = 0;
        int timing_bad = 0;

        /* Read 24 bits, most significant bit first. */
        for (int bit = 0; bit < 24; bit++) {
            int status = pulse(clock);

            if (status < 0)
                goto gpio_error;

            if (status > 0) {
                timing_bad = 1;
                break;
            }

            /*
             * Read after the falling edge, before
             * generating the next rising edge.
             */
            value = gpiod_line_request_get_value(
                data, DATA_LINE);

            if (value < 0)
                goto gpio_error;

            raw = (raw << 1) | (uint32_t)value;
        }

        /*
         * Pulse 25 selects channel A, gain 128,
         * for the next conversion.
         */
        if (!timing_bad) {
            int status = pulse(clock);

            if (status < 0)
                goto gpio_error;

            timing_bad = status > 0;
        }

        if (timing_bad) {
            puts("Clock timing exceeded limit.");
            puts("Stopping rather than printing a bad reading.");
            result = 1;
            goto cleanup;
        }

        /* Convert signed 24-bit data to signed 32-bit. */
        int32_t signed_raw = (int32_t)raw;

        if (raw & 0x800000U)
            signed_raw -= 16777216;

        printf("Sample %2d | Raw: %ld\n",
               sample + 1, (long)signed_raw);
        fflush(stdout);

        usleep(100000);
    }

    puts("Test finished.");
    goto cleanup;

gpio_error:
    perror("GPIO operation failed");
    result = 1;

cleanup:
    if (set_clock(clock, 0) < 0) {
        perror("Could not return SCK LOW");
        result = 1;
    }

    gpiod_line_request_release(data);
    gpiod_line_request_release(clock);

    return result;
}
