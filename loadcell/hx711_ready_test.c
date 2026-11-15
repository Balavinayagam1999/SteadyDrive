#include <gpiod.h>
#include <stdio.h>
#include <unistd.h>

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

    if (gpiod_line_settings_set_direction(settings, direction) < 0)
        goto cleanup;

    if (direction == GPIOD_LINE_DIRECTION_OUTPUT) {
        if (gpiod_line_settings_set_output_value(
                settings, GPIOD_LINE_VALUE_INACTIVE) < 0)
            goto cleanup;
    }

    if (gpiod_line_config_add_line_settings(
            config, &offset, 1, settings) < 0)
        goto cleanup;

    gpiod_request_config_set_consumer(request_config, "hx711-test");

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

int main(void)
{
    /* Physical pin 13: SCK, held LOW. */
    struct gpiod_line_request *clock = request_pin(
        "/dev/gpiochip2", 33, GPIOD_LINE_DIRECTION_OUTPUT);

    if (!clock) {
        perror("Cannot request SCK");
        return 1;
    }

    /* Physical pin 11: DATA input. */
    struct gpiod_line_request *data = request_pin(
        "/dev/gpiochip3", 8, GPIOD_LINE_DIRECTION_INPUT);

    if (!data) {
        perror("Cannot request DATA");
        gpiod_line_request_release(clock);
        return 1;
    }

    puts("Checking HX711 for 10 seconds...");

    for (int i = 0; i < 10; i++) {
        int value = gpiod_line_request_get_value(data, 8);

        if (value < 0) {
            perror("Cannot read DATA");
            break;
        }

        printf("DATA = %d : %s\n", value,
               value == 0 ? "READY" : "waiting");
        sleep(1);
    }

    gpiod_line_request_release(data);
    gpiod_line_request_release(clock);
    return 0;
}
