// ina260_probe.c — find the INA260 and check its readings.
//
// 1. Scans /dev/i2c-1..3, addresses 0x40–0x4F (the INA260's A0/A1 range), and
//    identifies the chip by its ID registers: manufacturer 0xFE = 0x5449 ("TI"),
//    die ID 0xFF upper 12 bits = 0x227.
// 2. Prints bus voltage, current and power from the first INA260 found.
//
// Without -m: reads for a few seconds with the motor off (no sudo needed).
//   Expect: voltage ≈ the motor supply, current ≈ 0 (a few mA of noise), power ≈ 0.
// With -m: also steps the motor 0 → 25 → 50 → 75 → 100 % → 0 (needs sudo and the
//   PWM export, same as motor_demo). Expect current to rise with power and
//   voltage to sag slightly.
//
// Build: cmake target ina260_probe.   Run:  ./ina260_probe     or   sudo ./ina260_probe -m

#include "hal/motor.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#define REG_CONFIG   0x00
#define REG_CURRENT  0x01   // signed, 1.25 mA / LSB
#define REG_VOLTAGE  0x02   // 1.25 mV / LSB
#define REG_POWER    0x03   // 10 mW / LSB
#define REG_MFR_ID   0xFE
#define REG_DIE_ID   0xFF

static volatile sig_atomic_t stop = 0;
static void on_signal(int sig) { (void)sig; stop = 1; }

// Read a 16-bit big-endian register. Returns 0 on success.
static int read_reg(int fd, uint8_t addr, uint8_t reg, uint16_t *out)
{
    uint8_t buf[2] = { 0, 0 };
    struct i2c_msg msgs[2];
    memset(msgs, 0, sizeof msgs);          // defined padding (keeps valgrind clean)
    msgs[0].addr = addr; msgs[0].flags = 0;        msgs[0].len = 1; msgs[0].buf = &reg;
    msgs[1].addr = addr; msgs[1].flags = I2C_M_RD; msgs[1].len = 2; msgs[1].buf = buf;
    struct i2c_rdwr_ioctl_data x;
    memset(&x, 0, sizeof x);
    x.msgs = msgs;
    x.nmsgs = 2;
    if (ioctl(fd, I2C_RDWR, &x) < 0) return -1;
    *out = (uint16_t)((buf[0] << 8) | buf[1]);
    return 0;
}

static int find_ina260(int *bus_out, uint8_t *addr_out)
{
    int found = 0;
    for (int bus = 1; bus <= 3; bus++) {
        char path[32];
        snprintf(path, sizeof path, "/dev/i2c-%d", bus);
        int fd = open(path, O_RDWR);
        if (fd < 0) { printf("  %s: %s\n", path, strerror(errno)); continue; }
        printf("  %s:", path);
        int any = 0;
        for (uint8_t a = 0x40; a <= 0x4F; a++) {
            uint16_t mfr, die;
            if (read_reg(fd, a, REG_MFR_ID, &mfr) != 0) continue;
            any = 1;
            int ok = read_reg(fd, a, REG_DIE_ID, &die) == 0;
            int is260 = mfr == 0x5449 && ok && (die >> 4) == 0x227;
            printf("  0x%02X (mfr 0x%04X die 0x%04X%s)", a, mfr, ok ? die : 0,
                   is260 ? " = INA260" : "");
            if (is260 && !found) { found = 1; *bus_out = bus; *addr_out = a; }
        }
        printf("%s\n", any ? "" : "  nothing at 0x40-0x4F");
        close(fd);
    }
    return found;
}

static void print_reading(int fd, uint8_t addr, const char *tag)
{
    uint16_t c, v, p;
    if (read_reg(fd, addr, REG_CURRENT, &c) || read_reg(fd, addr, REG_VOLTAGE, &v) ||
        read_reg(fd, addr, REG_POWER, &p)) {
        printf("%-10s read error: %s\n", tag, strerror(errno));
        return;
    }
    double mA = (int16_t)c * 1.25, V = v * 1.25 / 1000.0, mW = p * 10.0;
    printf("%-10s %7.3f V   %8.1f mA   %8.0f mW   (V×I = %6.0f mW)\n", tag, V, mA, mW, V * mA);
    fflush(stdout);
}

int main(int argc, char **argv)
{
    int with_motor = argc > 1 && strcmp(argv[1], "-m") == 0;
    signal(SIGINT, on_signal);
    signal(SIGTERM, on_signal);

    printf("Scanning I2C buses for the INA260...\n");
    int bus; uint8_t addr;
    if (!find_ina260(&bus, &addr)) {
        printf("\nNo INA260 found. Check: VCC 3.3 V, GND, SDA/SCL on the header pins for\n"
               "the bus you expect, and that the A0/A1 pins aren't floating.\n");
        return 1;
    }
    printf("\nUsing INA260 on /dev/i2c-%d at 0x%02X\n", bus, addr);

    char path[32];
    snprintf(path, sizeof path, "/dev/i2c-%d", bus);
    int fd = open(path, O_RDWR);
    if (fd < 0) { perror(path); return 1; }

    uint16_t cfg;
    if (read_reg(fd, addr, REG_CONFIG, &cfg) == 0)
        printf("Config 0x%04X (power-on default 0x6127)\n\n", cfg);

    printf("Motor off:\n");
    for (int i = 0; i < 5 && !stop; i++) { print_reading(fd, addr, "  idle"); usleep(400000); }

    if (with_motor && !stop) {
        if (motor_init() != 0) { close(fd); return 1; }
        static const int levels[] = { 25, 50, 75, 100, 0 };
        for (size_t k = 0; k < sizeof levels / sizeof levels[0] && !stop; k++) {
            printf("\nMotor %d %%:\n", levels[k]);
            // Ramp via the rate-limited setter, settle, then read.
            for (int t = 0; t < 150 && !stop; t++) { motor_setPower((float)levels[k]); usleep(10000); }
            for (int i = 0; i < 4 && !stop; i++) {
                char tag[16];
                snprintf(tag, sizeof tag, "  %3d %%", levels[k]);
                print_reading(fd, addr, tag);
                for (int t = 0; t < 25 && !stop; t++) { motor_setPower((float)levels[k]); usleep(10000); }
            }
        }
        motor_stop();
        motor_cleanup();
    }

    close(fd);
    printf("\nDone.\n");
    return 0;
}
