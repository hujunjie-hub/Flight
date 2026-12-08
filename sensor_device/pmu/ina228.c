#include "ina228.h"

bool ina228_identified(uint16_t manufacturer, uint16_t device)
{
    return manufacturer == 0x5449u && (device >> 4) == 0x228u;
}

bool ina228_ready(uint16_t diagnostic)
{
    /* A completed conversion and intact trim memory are both required. */
    return (diagnostic & 3u) == 3u;
}

static int32_t signed_adc(const uint8_t bytes[3])
{
    const int32_t counts = ((int32_t)bytes[0] << 12) |
                           ((int32_t)bytes[1] << 4) | (bytes[2] >> 4);
    return counts >= 524288 ? counts - 1048576 : counts;
}

bool ina228_voltage_mv(const uint8_t bytes[3], uint32_t *millivolts)
{
    const int32_t counts = signed_adc(bytes);
    /* VBUS resolution is 25/128 mV per code. */
    if (counts < 0 || counts > 435200)
        return false;
    *millivolts = ((uint32_t)counts * 25u + 64u) / 128u;
    return true;
}

bool ina228_current_ma(const uint8_t bytes[3], uint32_t shunt_uohm, bool reverse,
                       int32_t *milliamps)
{
    const int32_t counts = signed_adc(bytes);
    if (!shunt_uohm || shunt_uohm > 100000u || counts == -524288 || counts == 524287)
        return false;
    /* Wide range VSHUNT resolution is 312.5 nV per code. */
    const int32_t current = counts * 625 / (2 * (int32_t)shunt_uohm);
    *milliamps = reverse ? -current : current;
    return true;
}
