// ina260.c — SteadyDrive HAL: INA260 current / voltage / power sensor (I2C)
//
// Register map (datasheet SBOSA27): all registers 16-bit, big-endian.
//   0x00 config   0x01 current (signed, 1.25 mA/LSB)   0x02 bus voltage (1.25 mV/LSB)
//   0x03 power (10 mW/LSB)   0xFE manufacturer ID = 0x5449   0xFF die ID = 0x227x

#include "hal/ina260.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <stdbool.h>
#include <time.h>
#include <unistd.h>

#define REG_CONFIG   0x00
#define REG_CURRENT  0x01
#define REG_VOLTAGE  0x02
#define REG_POWER    0x03
#define REG_MFR_ID   0xFE
#define REG_DIE_ID   0xFF

#define MFR_ID_TI    0x5449
#define DIE_ID_260   0x227     // upper 12 bits of REG_DIE_ID

#define CURRENT_LSB_MA  1.25f
#define VOLTAGE_LSB_MV  1.25f
#define POWER_LSB_MW    10.0f

// Config: reserved bits 0110, AVG = 001 (4 samples), VBUSCT = 100 (1.1 ms),
// ISHCT = 100 (1.1 ms), MODE = 111 (shunt + bus, continuous).
// = 0x6327. Update period = 4 × (1.1 + 1.1) ms ≈ 8.8 ms.
#define INA260_CONFIG   0x6327

static int s_fd = -1;
static uint8_t s_addr;
static pthread_mutex_t s_lock = PTHREAD_MUTEX_INITIALIZER;

// Sampling thread
static pthread_t s_thread;
static bool s_sampling = false;
static volatile bool s_stop = false;
static int s_periodMs = 50;
static pthread_mutex_t s_latestLock = PTHREAD_MUTEX_INITIALIZER;
static float s_latest_mA, s_latest_mV, s_latest_mW;
static int64_t s_latestNs = 0;

static int64_t now_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000000LL + ts.tv_nsec;
}

// The I2C structs are zeroed first so their padding bytes (and the receive
// buffer) are defined; otherwise valgrind reports the ioctl as reading
// uninitialised memory.
static int read_reg(uint8_t reg, uint16_t *out)
{
    uint8_t buf[2] = { 0, 0 };
    struct i2c_msg msgs[2];
    memset(msgs, 0, sizeof msgs);
    msgs[0].addr = s_addr; msgs[0].flags = 0;        msgs[0].len = 1; msgs[0].buf = &reg;
    msgs[1].addr = s_addr; msgs[1].flags = I2C_M_RD; msgs[1].len = 2; msgs[1].buf = buf;
    struct i2c_rdwr_ioctl_data x;
    memset(&x, 0, sizeof x);
    x.msgs = msgs;
    x.nmsgs = 2;
    if (ioctl(s_fd, I2C_RDWR, &x) < 0) return -1;
    *out = (uint16_t)((buf[0] << 8) | buf[1]);
    return 0;
}

static int write_reg(uint8_t reg, uint16_t value)
{
    uint8_t buf[3] = { reg, (uint8_t)(value >> 8), (uint8_t)(value & 0xFF) };
    struct i2c_msg msg;
    memset(&msg, 0, sizeof msg);
    msg.addr = s_addr; msg.flags = 0; msg.len = 3; msg.buf = buf;
    struct i2c_rdwr_ioctl_data x;
    memset(&x, 0, sizeof x);
    x.msgs = &msg;
    x.nmsgs = 1;
    return ioctl(s_fd, I2C_RDWR, &x) < 0 ? -1 : 0;
}

int ina260_init(int bus, int addr)
{
    pthread_mutex_lock(&s_lock);
    if (s_fd >= 0) { pthread_mutex_unlock(&s_lock); return 0; }

    char path[32];
    snprintf(path, sizeof path, "/dev/i2c-%d", bus);
    s_fd = open(path, O_RDWR);
    if (s_fd < 0) {
        fprintf(stderr, "ina260: open %s: %s\n", path, strerror(errno));
        pthread_mutex_unlock(&s_lock);
        return -1;
    }
    s_addr = (uint8_t)addr;

    uint16_t mfr = 0, die = 0, cfg = 0;
    if (read_reg(REG_MFR_ID, &mfr) != 0 || read_reg(REG_DIE_ID, &die) != 0) {
        fprintf(stderr, "ina260: no response at %s 0x%02X: %s\n", path, addr, strerror(errno));
        goto fail;
    }
    if (mfr != MFR_ID_TI || (die >> 4) != DIE_ID_260) {
        fprintf(stderr, "ina260: %s 0x%02X is not an INA260 (mfr 0x%04X die 0x%04X)\n",
                path, addr, mfr, die);
        goto fail;
    }
    if (write_reg(REG_CONFIG, INA260_CONFIG) != 0 ||
        read_reg(REG_CONFIG, &cfg) != 0 || cfg != INA260_CONFIG) {
        fprintf(stderr, "ina260: config write failed (read back 0x%04X)\n", cfg);
        goto fail;
    }

    pthread_mutex_unlock(&s_lock);
    return 0;

fail:
    close(s_fd);
    s_fd = -1;
    pthread_mutex_unlock(&s_lock);
    return -1;
}

int ina260_read(float *mA, float *mV, float *mW)
{
    uint16_t c, v, p;
    pthread_mutex_lock(&s_lock);
    int ok = s_fd >= 0 &&
             read_reg(REG_CURRENT, &c) == 0 &&
             read_reg(REG_VOLTAGE, &v) == 0 &&
             read_reg(REG_POWER, &p) == 0;
    pthread_mutex_unlock(&s_lock);
    if (!ok) return -1;

    if (mA) *mA = (int16_t)c * CURRENT_LSB_MA;
    if (mV) *mV = v * VOLTAGE_LSB_MV;
    if (mW) *mW = p * POWER_LSB_MW;
    return 0;
}

static void *sampling_thread(void *arg)
{
    (void)arg;
    while (!s_stop) {
        float mA, mV, mW;
        if (ina260_read(&mA, &mV, &mW) == 0) {
            pthread_mutex_lock(&s_latestLock);
            s_latest_mA = mA;
            s_latest_mV = mV;
            s_latest_mW = mW;
            s_latestNs = now_ns();
            pthread_mutex_unlock(&s_latestLock);
        }
        usleep((useconds_t)s_periodMs * 1000);
    }
    return NULL;
}

int ina260_startSampling(int period_ms)
{
    if (s_sampling) return 0;
    if (s_fd < 0) { fprintf(stderr, "ina260: startSampling before init\n"); return -1; }
    s_periodMs = period_ms > 0 ? period_ms : 50;
    s_stop = false;
    if (pthread_create(&s_thread, NULL, sampling_thread, NULL) != 0) {
        perror("ina260: pthread_create");
        return -1;
    }
    s_sampling = true;
    return 0;
}

int ina260_getLatest(float *mA, float *mV, float *mW, int max_age_ms)
{
    pthread_mutex_lock(&s_latestLock);
    bool fresh = s_latestNs != 0 && now_ns() - s_latestNs <= (int64_t)max_age_ms * 1000000LL;
    if (fresh) {
        if (mA) *mA = s_latest_mA;
        if (mV) *mV = s_latest_mV;
        if (mW) *mW = s_latest_mW;
    }
    pthread_mutex_unlock(&s_latestLock);
    return fresh ? 0 : -1;
}

void ina260_cleanup(void)
{
    if (s_sampling) {
        s_stop = true;
        pthread_join(s_thread, NULL);
        s_sampling = false;
    }
    pthread_mutex_lock(&s_lock);
    if (s_fd >= 0) { close(s_fd); s_fd = -1; }
    pthread_mutex_unlock(&s_lock);
}
