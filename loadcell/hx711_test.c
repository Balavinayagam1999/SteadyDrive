#define _DEFAULT_SOURCE

#include <gpiod.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <time.h>
#include <unistd.h>

/*
 * BeagleY-AI physical header connections:
 *
 * VIN  -> pin 1  (3.3 V)
 * GND  -> pin 6
 * DATA -> pin 11 (gpiochip3, line 8)
 * SCK  -> pin 13 (gpiochip2, line 33)
 */

#define DATA_CHIP       "/dev/gpiochip3"
#define DATA_LINE       8U
#define CLOCK_CHIP      "/dev/gpiochip2"
#define CLOCK_LINE      33U

#define TARE_SAMPLES    30
#define FILTER_SIZE     10
#define COUNTS_PER_GRAM 28.29

#define READY_TIMEOUT_NS 2000000000LL
#define MAX_PULSE_NS     50000LL

static volatile sig_atomic_t running = 1;

static void handle_signal(int signal_number)
{
    (void)signal_number;
    running = 0;
}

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
        /* Short busy wait. */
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
                settings, GPIOD_LINE_VALUE_INACTIVE) < 0)
            goto cleanup;
    }

    if (gpiod_line_config_add_line_settings(
            config, &offset, 1, settings) < 0)
        goto cleanup;

    gpiod_request_config_set_consumer(
        request_config, "loadcell");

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
        clock, CLOCK_LINE,
        high ? GPIOD_LINE_VALUE_ACTIVE
             : GPIOD_LINE_VALUE_INACTIVE);
}

/* Returns 0 on success, -1 on GPIO error, -2 on timing error. */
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

    return elapsed > MAX_PULSE_NS ? -2 : 0;
}

/*
 * Returns:
 *   0: valid reading
 *   1: ADC saturated; discard reading
 *  -1: GPIO error
 *  -2: clock timing error
 *  -3: ready timeout
 *  -4: user requested stop
 */
static int read_raw(
    struct gpiod_line_request *clock,
    struct gpiod_line_request *data,
    int32_t *output)
{
    int64_t deadline = now_ns() + READY_TIMEOUT_NS;

    while (running) {
        int value = gpiod_line_request_get_value(
            data, DATA_LINE);

        if (value < 0)
            return -1;

        if (value == 0)
            break;

        if (now_ns() >= deadline)
            return -3;

        usleep(1000);
    }

    if (!running)
        return -4;

    uint32_t raw = 0;

    for (int bit = 0; bit < 24; bit++) {
        int status = pulse(clock);

        if (status != 0)
            return status;

        int value = gpiod_line_request_get_value(
            data, DATA_LINE);

        if (value < 0)
            return -1;

        raw = (raw << 1) | (uint32_t)value;
    }

    /* Pulse 25: next conversion uses channel A, gain 128. */
    int status = pulse(clock);

    if (status != 0)
        return status;

    /* Reject positive or negative full-scale saturation. */
    if (raw == 0x7FFFFFU || raw == 0x800000U)
        return 1;

    *output = (int32_t)raw;

    if (raw & 0x800000U)
        *output -= 16777216;

    return 0;
}

int main(void)
{
    signal(SIGINT, handle_signal);
    signal(SIGTERM, handle_signal);

    int result = 0;

    struct gpiod_line_request *clock = request_pin(
        CLOCK_CHIP, CLOCK_LINE,
        GPIOD_LINE_DIRECTION_OUTPUT);

    if (!clock) {
        perror("Cannot request SCK");
        return 1;
    }

    struct gpiod_line_request *data = request_pin(
        DATA_CHIP, DATA_LINE,
        GPIOD_LINE_DIRECTION_INPUT);

    if (!data) {
        perror("Cannot request DATA");
        gpiod_line_request_release(clock);
        return 1;
    }

    /* Reset HX711, then allow it to settle. */
    if (set_clock(clock, 1) < 0)
        goto gpio_error;

    usleep(1000);

    if (set_clock(clock, 0) < 0)
        goto gpio_error;

    usleep(500000);

    double tare_sum = 0.0;
    double tare_offset = 0.0;
    int tare_count = 0;

    double history[FILTER_SIZE] = {0};
    double filter_sum = 0.0;
    int filter_count = 0;
    int filter_index = 0;
    int rejected = 0;

    puts("KEEP PLATFORM EMPTY: automatic tare starting.");
    puts("Initial calibration: 28.29 counts per gram.");
    fflush(stdout);

    while (running) {
        int32_t raw;
        int status = read_raw(clock, data, &raw);

        if (status == -4)
            break;

        if (status == 1) {
            fprintf(stderr, "Saturated reading rejected.\n");

            if (++rejected >= 5) {
                fprintf(stderr,
                        "Repeated saturation: check load and wiring.\n");
                result = 1;
                break;
            }

            continue;
        }

        if (status != 0) {
            if (status == -1)
                perror("GPIO operation failed");
            else if (status == -2)
                fprintf(stderr,
                        "Clock timing exceeded limit; stopping.\n");
            else
                fprintf(stderr,
                        "Timeout waiting for HX711; stopping.\n");

            result = 1;
            break;
        }

        rejected = 0;

        if (tare_count < TARE_SAMPLES) {
            tare_sum += raw;
            tare_count++;

            printf("Taring: %d/%d\n",
                   tare_count, TARE_SAMPLES);

            if (tare_count == TARE_SAMPLES) {
                tare_offset = tare_sum / TARE_SAMPLES;

                printf("\nTare complete. Offset: %.1f\n",
                       tare_offset);
                puts("Place an object on the platform.");
                puts("Press Ctrl+C to stop.\n");
            }
        } else {
            double grams =
                (raw - tare_offset) / COUNTS_PER_GRAM;

            /* Moving average of the last 10 valid readings. */
            if (filter_count == FILTER_SIZE)
                filter_sum -= history[filter_index];
            else
                filter_count++;

            history[filter_index] = grams;
            filter_sum += grams;
            filter_index = (filter_index + 1) % FILTER_SIZE;

            double filtered = filter_sum / filter_count;

            printf("Weight: %8.1f g | Raw: %ld\n",
                   filtered, (long)raw);
        }

        fflush(stdout);
        usleep(100000);
    }

    goto cleanup;

gpio_error:
    perror("Cannot reset HX711");
    result = 1;

cleanup:
    if (set_clock(clock, 0) < 0) {
        perror("Could not return SCK LOW");
        result = 1;
    }

    gpiod_line_request_release(data);
    gpiod_line_request_release(clock);

    puts("Stopped.");
    return result;
}
