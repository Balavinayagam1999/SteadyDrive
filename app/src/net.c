// net.c — UDP status server for the web UI. See net.h.

#define _GNU_SOURCE
#include "net.h"
#include "state.h"
#include "hal/hx711.h"
#include "hal/ina260.h"

#include <arpa/inet.h>
#include <ctype.h>
#include <errno.h>
#include <netinet/in.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <time.h>
#include <unistd.h>

#define RECV_TIMEOUT_MS  100       // how often the thread checks for stop
#define MAX_REPLY        1024      // one datagram, guidelines §6.4

static int s_sock = -1;
static pthread_t s_thread;
static bool s_running = false;
static volatile bool s_stop = false;
static struct timespec s_t0;

static long elapsed_ms(void)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return (now.tv_sec - s_t0.tv_sec) * 1000L + (now.tv_nsec - s_t0.tv_nsec) / 1000000L;
}

static int format_status(char *out, size_t len)
{
    SystemState st;
    state_get(&st);

    const char *stateName = st.faults ? "FAULT" : st.mode == MODE_PID_ONLY ? "RUNNING" : "STOPPED";
    const char *modeName  = st.mode == MODE_PID_ONLY ? "pid" : "stopped";

    char faults[96] = "";
    size_t f = 0;
    static const struct { unsigned bit; const char *name; } FAULT_NAMES[] = {
        { FAULT_STALL, "STALL" }, { FAULT_DIRECTION, "DIRECTION" }, { FAULT_OVERSPEED, "OVERSPEED" },
    };
    for (size_t i = 0; i < sizeof FAULT_NAMES / sizeof FAULT_NAMES[0]; i++) {
        if (!(st.faults & FAULT_NAMES[i].bit)) continue;
        int w = snprintf(faults + f, sizeof faults - f, "%s\"%s\"", f ? "," : "", FAULT_NAMES[i].name);
        if (w > 0 && (size_t)w < sizeof faults - f) f += (size_t)w;
    }

    char weight[24];
    if (st.weight_valid) snprintf(weight, sizeof weight, "%.3f", st.weight_kg);
    else                 snprintf(weight, sizeof weight, "null");

    // INA260 (motor supply): null when not sampling or stale.
    char ina[96];
    float mA, mV, mW;
    if (ina260_getLatest(&mA, &mV, &mW, 500) == 0)
        snprintf(ina, sizeof ina, "\"current_mA\":%.1f,\"voltage_mV\":%.0f,\"power_mW\":%.0f", mA, mV, mW);
    else
        snprintf(ina, sizeof ina, "\"current_mA\":null,\"voltage_mV\":null,\"power_mW\":null");

    return snprintf(out, len,
        "{\"ok\":true,\"t_ms\":%ld,\"state\":\"%s\",\"mode\":\"%s\","
        "\"target_rpm\":%.1f,\"rpm\":%.2f,\"pid_out\":%.2f,\"ff_out\":%.2f,\"power_sent\":%.2f,"
        "\"weight_kg\":%s,\"kp\":%.4g,\"ki\":%.4g,\"kd\":%.4g,\"k_ff\":%.4g,"
        "\"faults\":[%s],\"loop_overruns\":%lu,\"max_target_rpm\":%.0f,\"max_weight_kg\":%.3f,%s}",
        elapsed_ms(), stateName, modeName,
        st.target_rpm, st.rpm, st.pid_out, st.ff_out, st.power_sent,
        weight, st.kp, st.ki, st.kd, st.k_ff,
        faults, st.loop_overruns, MAX_TARGET_RPM, HX711_MAX_KG, ina);
}

// "target <rpm>": set the target speed (0 … MAX_TARGET_RPM).
static int handle_target(const char *arg, char *out, size_t len)
{
    char *end;
    float rpm = strtof(arg, &end);
    while (isspace((unsigned char)*end)) end++;
    if (end == arg || *end != '\0' || rpm != rpm)
        return snprintf(out, len, "{\"ok\":false,\"cmd\":\"target\",\"err\":\"not a number\"}");
    if (rpm < 0.0f || rpm > MAX_TARGET_RPM)
        return snprintf(out, len, "{\"ok\":false,\"cmd\":\"target\",\"err\":\"out of range (0-%.0f)\"}",
                        MAX_TARGET_RPM);
    state_setTarget(rpm);
    return snprintf(out, len, "{\"ok\":true,\"cmd\":\"target\",\"target_rpm\":%.1f}", rpm);
}

static void *net_thread(void *arg)
{
    (void)arg;
    char buf[256], reply[MAX_REPLY];

    while (!s_stop) {
        struct sockaddr_in from;
        socklen_t fromLen = sizeof from;
        ssize_t n = recvfrom(s_sock, buf, sizeof buf - 1, 0, (struct sockaddr *)&from, &fromLen);
        if (n < 0) continue;            // timeout (checks s_stop) or interrupted
        buf[n] = '\0';
        while (n > 0 && isspace((unsigned char)buf[n - 1])) buf[--n] = '\0';

        int len;
        if (strcmp(buf, "status") == 0)            len = format_status(reply, sizeof reply);
        else if (strncmp(buf, "target ", 7) == 0)  len = handle_target(buf + 7, reply, sizeof reply);
        else if (strcmp(buf, "start") == 0) {
            state_start();
            len = snprintf(reply, sizeof reply, "{\"ok\":true,\"cmd\":\"start\"}");
        }
        else if (strcmp(buf, "stop") == 0) {
            state_stop();
            len = snprintf(reply, sizeof reply, "{\"ok\":true,\"cmd\":\"stop\"}");
        }
        else len = snprintf(reply, sizeof reply, "{\"ok\":false,\"err\":\"bad command\"}");
        if (len < 0) continue;
        if ((size_t)len >= sizeof reply) len = (int)sizeof reply - 1;

        sendto(s_sock, reply, (size_t)len, 0, (struct sockaddr *)&from, fromLen);
    }
    return NULL;
}

int net_start(uint16_t port)
{
    if (s_running) return 0;
    clock_gettime(CLOCK_MONOTONIC, &s_t0);

    s_sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (s_sock < 0) { perror("net: socket"); return -1; }

    int one = 1;
    setsockopt(s_sock, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    struct timeval tv = { .tv_sec = 0, .tv_usec = RECV_TIMEOUT_MS * 1000 };
    setsockopt(s_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof tv);

    struct sockaddr_in addr = { .sin_family = AF_INET, .sin_port = htons(port) };
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(s_sock, (struct sockaddr *)&addr, sizeof addr) < 0) {
        fprintf(stderr, "net: bind 127.0.0.1:%u: %s\n", port, strerror(errno));
        close(s_sock);
        s_sock = -1;
        return -1;
    }

    s_stop = false;
    if (pthread_create(&s_thread, NULL, net_thread, NULL) != 0) {
        perror("net: pthread_create");
        close(s_sock);
        s_sock = -1;
        return -1;
    }
    s_running = true;
    return 0;
}

void net_stop(void)
{
    if (!s_running) return;
    s_stop = true;
    pthread_join(s_thread, NULL);
    close(s_sock);
    s_sock = -1;
    s_running = false;
}
