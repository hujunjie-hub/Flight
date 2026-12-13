#ifndef FLIGHT_POWER_MONITOR_H
#define FLIGHT_POWER_MONITOR_H

#include <stdbool.h>
#include "ports/port_types.h"

typedef struct {
    ClockInstant start;
    ClockInstant capture;
    uint32_t voltage_mv;
    int32_t current_ma;
    bool current_valid;
} PowerMonitorSample;

/* One power-task owner. Read includes the bounded conversion wait. */
bool power_monitor_open(void);
bool power_monitor_read(PowerMonitorSample *sample);
void power_monitor_close(void);

#endif
