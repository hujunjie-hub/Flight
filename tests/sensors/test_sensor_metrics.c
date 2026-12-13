#include "task_sensor_metrics.h"
#include <assert.h>
#include <stdio.h>

static RuntimeSensorMetrics published;

void runtime_merge_sensor_metrics(const RuntimeSensorMetrics *metrics)
{
    published = *metrics;
}

int main(void)
{
    uint64_t now = 1000000u;
    NavigationSnapshot nav = {.core = {
        .valid_mask = NAV_VALID_ATTITUDE | NAV_VALID_VERTICAL_POSITION,
        .attitude_std_rad = {0.01f, 0.01f, 0.01f}
    }};
    ImuSample imu = {
        .quality_flags = IMU_Q_ACCEL_VALID | IMU_Q_GYRO_VALID,
        .accel_frd_mps2 = {0.0f, 0.0f, 9.80665f}
    };
    SensorMeasurement mag = {
        .measurement_kind = PRODUCT_MEASUREMENT_MAG,
        .payload.mag = {.quality_flags = MAG_Q_FIELD_VALID, .field_frd_ut = {45.0f}}
    };
    SensorMeasurement baro = {
        .measurement_kind = PRODUCT_MEASUREMENT_BARO,
        .payload.baro = {.quality_flags = BARO_Q_ALTITUDE_VALID, .altitude_m = 2.0f}
    };
    nav.header.timestamp_sample_us = now;
    nav.header.valid_until_us = now + 3000u;
    baro.header.timestamp_sample_us = now;
    task_sensor_metrics_measurement(&baro, &nav, now);

    now += 21000000u;
    for (unsigned i = 0; i < 1000u; ++i) {
        imu.header.timestamp_sample_us = now - (999u - i) * 1000u;
        task_sensor_metrics_imu(&imu);
    }
    for (unsigned i = 0; i < 20u; ++i) {
        mag.header.timestamp_sample_us = now - (19u - i) * 10000u;
        task_sensor_metrics_measurement(&mag, &nav, now);
    }
    nav.header.timestamp_sample_us = now;
    nav.header.valid_until_us = now + 3000u;
    baro.header.timestamp_sample_us = now;
    task_sensor_metrics_measurement(&baro, &nav, now);
    task_sensor_metrics_publish(&nav, now);
    assert(published.validity_mask == RUNTIME_METRIC_ALL_BITS);
    assert(published.attitude_error_deg > 0.0f && published.mag_interference_gauss == 0.0f);

    now += 500001u;
    imu.gyro_frd_radps[0] = 0.1f;
    imu.header.timestamp_sample_us = now;
    task_sensor_metrics_imu(&imu);
    task_sensor_metrics_measurement(&mag, &nav, now); /* Old mag sample. */
    baro.header.timestamp_sample_us = now;
    task_sensor_metrics_measurement(&baro, &nav, now); /* Old navigation sample. */
    task_sensor_metrics_publish(&nav, now);
    assert(published.validity_mask == RUNTIME_METRIC_VIBRATION);

    task_sensor_metrics_publish(NULL, now + 500001u);
    assert(published.validity_mask == 0u);
    puts("Sensor metrics: missing, stale and moving sources lose validity PASS");
    return 0;
}
