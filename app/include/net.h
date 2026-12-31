// net.h — UDP status server for the web UI (PROGRAM_GUIDELINES §6).
//
// Listens on 127.0.0.1:<port> (loopback only — the Node server on the same
// board relays to the browser). Each datagram is one text command; each gets
// exactly one JSON reply datagram:
//
//   "status"        →  {"ok":true,"t_ms":...,"state":"RUNNING","target_rpm":150.0,
//                       "rpm":149.8,"pid_out":55.2,"power_sent":55.2,"weight_kg":null,...}
//   "target <rpm>"  →  {"ok":true,"cmd":"target","target_rpm":120.0}
//                      {"ok":false,"cmd":"target","err":"out of range (0-240)"}
//   "start"         →  {"ok":true,"cmd":"start"}   clears a latched fault, runs PID
//   "stop"          →  {"ok":true,"cmd":"stop"}    motor off (STOPPED)
//   other           →  {"ok":false,"err":"bad command"}
//
// Status also carries the INA260 readings (current_mA, voltage_mV, power_mW;
// null if unavailable). Settings that can be changed: target speed, start/stop. The thread just
// copies to/from the shared state under its mutex, so it can't slow the
// control loop.

#ifndef NET_H
#define NET_H

#include <stdint.h>

#define NET_DEFAULT_PORT 12345

// Bind the socket and start the thread. Returns 0 on success, -1 on error.
int  net_start(uint16_t port);

// Stop and join the thread (within ~100 ms), close the socket. Safe to call twice.
void net_stop(void);

#endif // NET_H
