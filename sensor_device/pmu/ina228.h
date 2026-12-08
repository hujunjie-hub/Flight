#ifndef FLIGHT_INA228_H
#define FLIGHT_INA228_H

#include <stdbool.h>
#include <stdint.h>

enum {
    INA228_CONFIG = 0x00, INA228_ADC_CONFIG = 0x01, INA228_VSHUNT = 0x04,
    INA228_VBUS = 0x05, INA228_DIAG = 0x0b, INA228_MANUFACTURER = 0x3e,
    INA228_DEVICE = 0x3f,
    INA228_CONFIG_WIDE = 0x0000, INA228_SINGLE_SHOT = 0x36c0
};

bool ina228_identified(uint16_t manufacturer, uint16_t device);
bool ina228_ready(uint16_t diagnostic);
bool ina228_voltage_mv(const uint8_t bytes[3], uint32_t *millivolts);
bool ina228_current_ma(const uint8_t bytes[3], uint32_t shunt_uohm, bool reverse,
                       int32_t *milliamps);

#endif
