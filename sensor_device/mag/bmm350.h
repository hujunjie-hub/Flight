#ifndef BMM350_DEVICE_H
#define BMM350_DEVICE_H

#include <rtthread.h>
#include <stdint.h>

#define MAG_DEVICE_NAME "mag_sensor"

#define MAG_CTRL_READ_COMPENSATED (RT_DEVICE_CTRL_BASE(Sensor) + 0x10)
#define MAG_CTRL_GET_STATS        (RT_DEVICE_CTRL_BASE(Sensor) + 0x11)
#define MAG_CTRL_READ_TIMED       (RT_DEVICE_CTRL_BASE(Sensor) + 0x12)
#define MAG_CTRL_STOP_CAPTURE     (RT_DEVICE_CTRL_BASE(Sensor) + 0x13)

/* Wait for a latched conversion edge, with a finite status-poll fallback. */
void bmm350_wait_data_ready(rt_int32_t timeout);

struct mag_raw_sample
{
    uint64_t capture_tick;
    uint32_t sequence;
    uint16_t length;
    uint8_t data[12];
};

struct magnetometer_compensated
{
    float xyz_ut[3];
    float temperature_c;
};

struct magnetometer_timed
{
    struct magnetometer_compensated value;
    uint64_t capture_tick; /* zero when no unique, fresh DRDY edge is available */
};

struct mag_stats
{
    uint32_t samples;
    uint32_t errors;
};

#endif
