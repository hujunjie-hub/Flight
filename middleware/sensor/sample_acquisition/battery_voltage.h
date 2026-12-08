#ifndef FLIGHT_BATTERY_VOLTAGE_H
#define FLIGHT_BATTERY_VOLTAGE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t state;
    uint8_t low, critical, normal;
} BatteryVoltageDebounce;

/* Inputs are pack millivolts. Caller supplies verified, ordered thresholds. */
uint8_t battery_voltage_update(BatteryVoltageDebounce *filter, uint32_t mv, bool armed,
                               uint32_t arm_mv, uint32_t low_mv, uint32_t critical_mv);

#endif
