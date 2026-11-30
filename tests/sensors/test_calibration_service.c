#include "calibration/sensor_calibration_service.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static SensorCalibrationStatus status(void)
{
    SensorCalibrationStatus result;
    sensor_calibration_get_status(&result);
    return result;
}

static void start(SensorCalibrationKind kind, uint64_t now)
{
    char error[64];
    assert(sensor_calibration_start(kind, now, error, sizeof(error)));
}

int main(void)
{
    const ImuSample imu = {.gyro_frd_radps = {0.8f, -0.2f, 0.1f}};
    const float sensor_gyro[3] = {0.25f, -0.75f, 1.5f};
    const float invalid[3] = {NAN, 10.0f, 20.0f};
    const uint64_t t0 = 100u;

    sensor_calibration_service_init();
    start(SENSOR_CAL_BARO, t0);
    sensor_calibration_feed_imu(&imu, sensor_gyro, t0 + 4999000u);
    sensor_calibration_feed_baro(NAN, t0 + 4999000u);
    sensor_calibration_tick(t0 + 5000001u);
    SensorCalibrationStatus result = status();
    assert(result.state == SENSOR_CAL_FAILED && result.sample_count == 0u);
    assert(strstr(result.message, "timeout"));

    start(SENSOR_CAL_MAG, t0);
    sensor_calibration_feed_imu(&imu, sensor_gyro, t0 + 4999000u);
    sensor_calibration_feed_mag(invalid, t0 + 4999000u);
    sensor_calibration_tick(t0 + 5000001u);
    result = status();
    assert(result.state == SENSOR_CAL_FAILED && result.sample_count == 0u);
    assert(strstr(result.message, "timeout"));

    for (unsigned pass = 0; pass < 2u; ++pass) {
        start(SENSOR_CAL_GYRO, t0);
        sensor_calibration_feed_imu(&imu, invalid, t0);
        for (unsigned i = 0; i < 1000u; ++i)
            sensor_calibration_feed_imu(&imu, sensor_gyro, t0 + 1000u * i);
        sensor_calibration_tick(t0 + 1500000u);
        result = status();
        assert(result.state == SENSOR_CAL_DONE && result.sample_count == 1000u);
        for (unsigned axis = 0; axis < 3u; ++axis)
            assert(fabsf(result.gyro_bias_dps[axis] - sensor_gyro[axis]) < 1.0e-5f);
    }

    start(SENSOR_CAL_BARO, t0);
    for (unsigned i = 0; i < 100u; ++i)
        sensor_calibration_feed_baro(101250.0f, t0 + 10000u * i);
    sensor_calibration_tick(t0 + 1000000u);
    result = status();
    assert(result.state == SENSOR_CAL_DONE && result.sample_count == 100u);
    assert(fabsf(result.baro_p0_pa - 101250.0f) < 0.5f);

    puts("PASS: per-sensor timeout, invalid sample rejection, repeat gyro bias, barometer reference");
    return 0;
}
