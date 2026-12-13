#ifndef BMP585_DEVICE_H
#define BMP585_DEVICE_H

#include "../sensor_reading.h"

#ifdef __cplusplus
extern "C" {
#endif

sensor_status_t bmp585_decode_payload(const uint8_t data[6], BarometerReading *reading);

#ifdef __cplusplus
}
#endif

#if !defined(FLIGHT_DRIVER_CODEC_TEST)
#include <rtthread.h>
#include <stdint.h>

#define BAROMETER_DEVICE_NAME "barometer"

#define BAROMETER_CTRL_GET_STATS (RT_DEVICE_CTRL_BASE(Sensor) + 0x10)
#define BAROMETER_CTRL_STOP_CAPTURE (RT_DEVICE_CTRL_BASE(Sensor) + 0x11)

/* Wait for a latched conversion edge, with a finite status-poll fallback. */
void bmp585_wait_data_ready(rt_int32_t timeout);

/* capture_tick was captured on the DRDY edge (EXTI1) instead of the I2C read
 * completion; the M2 timestamp may use it as a hardware capture time. */
#define BAROMETER_SAMPLE_DRDY_CAPTURED 0x01u
#define BAROMETER_SAMPLE_DRDY_BRACKETED 0x02u

struct barometer_raw_sample
{
    uint64_t capture_tick;
    uint32_t sequence;
    uint16_t length;
    uint8_t flags; /* BAROMETER_SAMPLE_* */
    uint8_t reserved;
    uint8_t data[6];
    uint16_t capture_uncertainty_us; /* populated for bracketed conversions */
};

struct barometer_stats
{
    uint32_t samples;
    uint32_t errors;
    uint32_t drdy_captures; /* samples stamped with a captured DRDY edge */
    uint32_t drdy_missed;   /* additional DRDY edges not consumed by a read */
    /* Always-compiled attribution accounting (production-visible through
     * BAROMETER_CTRL_GET_STATS): bracketed = DRDY edge bounded but not latched;
     * no_capture = neither captured nor bracketed, refused by the sensor layer
     * in production because the read-completion time is unbounded. */
    uint32_t drdy_bracketed;
    uint32_t no_capture;
};
#endif

#endif
