#ifndef FLIGHT_BATTERY_VOLTAGE_H
#define FLIGHT_BATTERY_VOLTAGE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint8_t state;
    uint8_t low, critical, normal;
} BatteryVoltageDebounce;

/* Missing samples break consecutive evidence without clearing a confirmed state. */
void battery_voltage_note_gap(BatteryVoltageDebounce *filter);

/* Inputs are pack millivolts. Caller supplies verified, ordered thresholds.
 * ENERGY_UNKNOWN means there is no new energy evidence to publish. */
uint8_t battery_voltage_update(BatteryVoltageDebounce *filter, uint32_t mv, bool armed,
                               uint32_t arm_mv, uint32_t low_mv, uint32_t critical_mv);

#endif
