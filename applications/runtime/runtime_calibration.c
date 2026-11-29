/*
 * Runtime calibration integration.
 *
 * Owns the parameter-store to sensor-calibration bridge and applies the
 * persisted calibration to the live M2 acquisition configuration. Calibration
 * math and persistence stay outside the runtime lifecycle coordinator.
 */
#include "runtime_internal.h"
#include "calibration/sensor_calibration_service.h"
#include "sample_acquisition/sensor_input.h"
#include "parameter_store.h"

#include <math.h>
#include <string.h>

static sensor_imu_config_t *imu_config;
static float base_imu_rotation[3][3];

static float calibration_value(const char *name)
{
    const int index = parameter_store_find(name);
    return index >= 0 ? parameter_store_value((unsigned)index) : 0.0f;
}

static bool calibration_flag(const char *name)
{
    return calibration_value(name) >= 0.5f;
}

static float calibration_scale(const char *name)
{
    const float value = calibration_value(name);
    return isfinite(value) && fabsf(value) > 1.0e-6f ? value : 1.0f;
}

static void store_calibration_value(const char *name, float value)
{
    const int index = parameter_store_find(name);
    if (index >= 0)
        (void)parameter_store_store((unsigned)index, value);
}

static void rotation_multiply(const float a[3][3], const float b[3][3], float out[3][3])
{
    for (unsigned row = 0; row < 3; ++row) {
        for (unsigned column = 0; column < 3; ++column) {
            out[row][column] = a[row][0] * b[0][column] + a[row][1] * b[1][column] +
                               a[row][2] * b[2][column];
        }
    }
}

/* Build the trim that makes the measured gravity vector point along body Z
 * while the vehicle is level.  Angles are the roll/pitch observed during the
 * level calibration, so applying R = Ry(-pitch) * Rx(roll) zeroes them. */
static void level_trim_rotation(float roll_deg, float pitch_deg, float out[3][3])
{
    const float roll = roll_deg * (float)(3.14159265358979323846 / 180.0);
    const float pitch = pitch_deg * (float)(3.14159265358979323846 / 180.0);
    const float cr = cosf(roll), sr = sinf(roll);
    const float cp = cosf(pitch), sp = sinf(pitch);
    const float rx[3][3] = {{1.0f, 0.0f, 0.0f}, {0.0f, cr, -sr}, {0.0f, sr, cr}};
    const float ry[3][3] = {{cp, 0.0f, -sp}, {0.0f, 1.0f, 0.0f}, {sp, 0.0f, cp}};
    rotation_multiply(ry, rx, out);
}

static void runtime_refresh_calibration(void)
{
    float gyro_bias[3], accel_bias[3], accel_scale[3];
    float mag_offset[3], mag_scale[3];
    float trim[3][3], rotation[3][3];
    static const float identity[3][3] = {{1.0f, 0.0f, 0.0f},
                                         {0.0f, 1.0f, 0.0f},
                                         {0.0f, 0.0f, 1.0f}};

    for (unsigned axis = 0; axis < 3; ++axis) {
        static const char *const gyro_names[3] = {"CAL_GYRO_X", "CAL_GYRO_Y", "CAL_GYRO_Z"};
        static const char *const accel_names[3] = {"CAL_ACC_X", "CAL_ACC_Y", "CAL_ACC_Z"};
        static const char *const accel_scale_names[3] = {"CAL_ACC_SX", "CAL_ACC_SY", "CAL_ACC_SZ"};
        static const char *const mag_names[3] = {"CAL_MAG_X", "CAL_MAG_Y", "CAL_MAG_Z"};
        static const char *const mag_scale_names[3] = {"CAL_MAG_SX", "CAL_MAG_SY", "CAL_MAG_SZ"};
        gyro_bias[axis] = calibration_flag("CAL_GYRO_OK") ? calibration_value(gyro_names[axis]) : 0.0f;
        accel_bias[axis] = calibration_flag("CAL_ACC_OK") ? calibration_value(accel_names[axis]) : 0.0f;
        accel_scale[axis] = calibration_flag("CAL_ACC_OK") ? calibration_scale(accel_scale_names[axis]) : 1.0f;
        mag_offset[axis] = calibration_flag("CAL_MAG_OK") ? calibration_value(mag_names[axis]) : 0.0f;
        mag_scale[axis] = calibration_flag("CAL_MAG_OK") ? calibration_scale(mag_scale_names[axis]) : 1.0f;
    }
    if (calibration_flag("CAL_LVL_OK"))
        level_trim_rotation(calibration_value("CAL_LVL_ROLL"),
                            calibration_value("CAL_LVL_PITCH"), trim);
    else
        memcpy(trim, identity, sizeof(trim));
    rotation_multiply(trim, base_imu_rotation, rotation);

    rt_enter_critical();
    memcpy(imu_config->gyro_bias_dps, gyro_bias, sizeof(gyro_bias));
    memcpy(imu_config->accel_bias_mps2, accel_bias, sizeof(accel_bias));
    memcpy(imu_config->accel_scale, accel_scale, sizeof(accel_scale));
    memcpy(imu_config->install_rotation, rotation, sizeof(rotation));
    rt_exit_critical();
    sensor_mag_set_calibration(mag_offset, mag_scale);
    sensor_mag_set_calibrated(calibration_flag("CAL_MAG_OK"));
    sensor_baro_set_reference(calibration_value("CAL_BARO_P0"));
}

static void calibration_complete(const SensorCalibrationStatus *status)
{
    if (!status || status->state != SENSOR_CAL_DONE)
        return;
    /* The service measures the residual after the current calibration was
     * applied.  Accumulate it instead of replacing the previous values, so a
     * repeated calibration converges and a failed run does not erase a good
     * one. */
    switch (status->kind) {
    case SENSOR_CAL_GYRO:
        store_calibration_value("CAL_GYRO_X", calibration_value("CAL_GYRO_X") + status->gyro_bias_dps[0]);
        store_calibration_value("CAL_GYRO_Y", calibration_value("CAL_GYRO_Y") + status->gyro_bias_dps[1]);
        store_calibration_value("CAL_GYRO_Z", calibration_value("CAL_GYRO_Z") + status->gyro_bias_dps[2]);
        store_calibration_value("CAL_GYRO_OK", 1.0f);
        break;
    case SENSOR_CAL_ACCEL:
        store_calibration_value("CAL_ACC_X", calibration_value("CAL_ACC_X") +
                                status->accel_bias_mps2[0] / calibration_scale("CAL_ACC_SX"));
        store_calibration_value("CAL_ACC_Y", calibration_value("CAL_ACC_Y") +
                                status->accel_bias_mps2[1] / calibration_scale("CAL_ACC_SY"));
        store_calibration_value("CAL_ACC_Z", calibration_value("CAL_ACC_Z") +
                                status->accel_bias_mps2[2] / calibration_scale("CAL_ACC_SZ"));
        store_calibration_value("CAL_ACC_SX", calibration_scale("CAL_ACC_SX") * status->accel_scale[0]);
        store_calibration_value("CAL_ACC_SY", calibration_scale("CAL_ACC_SY") * status->accel_scale[1]);
        store_calibration_value("CAL_ACC_SZ", calibration_scale("CAL_ACC_SZ") * status->accel_scale[2]);
        store_calibration_value("CAL_ACC_OK", 1.0f);
        break;
    case SENSOR_CAL_MAG:
        store_calibration_value("CAL_MAG_X", calibration_value("CAL_MAG_X") +
                                status->mag_offset_ut[0] / calibration_scale("CAL_MAG_SX"));
        store_calibration_value("CAL_MAG_Y", calibration_value("CAL_MAG_Y") +
                                status->mag_offset_ut[1] / calibration_scale("CAL_MAG_SY"));
        store_calibration_value("CAL_MAG_Z", calibration_value("CAL_MAG_Z") +
                                status->mag_offset_ut[2] / calibration_scale("CAL_MAG_SZ"));
        store_calibration_value("CAL_MAG_SX", calibration_scale("CAL_MAG_SX") * status->mag_scale[0]);
        store_calibration_value("CAL_MAG_SY", calibration_scale("CAL_MAG_SY") * status->mag_scale[1]);
        store_calibration_value("CAL_MAG_SZ", calibration_scale("CAL_MAG_SZ") * status->mag_scale[2]);
        store_calibration_value("CAL_MAG_OK", 1.0f);
        break;
    case SENSOR_CAL_LEVEL:
        store_calibration_value("CAL_LVL_ROLL", calibration_value("CAL_LVL_ROLL") + status->level_roll_deg);
        store_calibration_value("CAL_LVL_PITCH", calibration_value("CAL_LVL_PITCH") + status->level_pitch_deg);
        store_calibration_value("CAL_LVL_OK", 1.0f);
        break;
    case SENSOR_CAL_BARO:
        store_calibration_value("CAL_BARO_P0", status->baro_p0_pa);
        break;
    case SENSOR_CAL_RC:
        for (unsigned channel = 0; channel < SENSOR_CAL_RC_CHANNELS; ++channel) {
            static const char *const min_names[4] = {"RC_MIN_1", "RC_MIN_2", "RC_MIN_3", "RC_MIN_4"};
            static const char *const max_names[4] = {"RC_MAX_1", "RC_MAX_2", "RC_MAX_3", "RC_MAX_4"};
            static const char *const trim_names[4] = {"RC_TRIM_1", "RC_TRIM_2", "RC_TRIM_3", "RC_TRIM_4"};
            store_calibration_value(min_names[channel], (float)status->rc_min[channel]);
            store_calibration_value(max_names[channel], (float)status->rc_max[channel]);
            store_calibration_value(trim_names[channel], (float)status->rc_trim[channel]);
        }
        store_calibration_value("RC_CAL_OK", 1.0f);
        break;
    default:
        break;
    }
    runtime_refresh_calibration();
}

static void calibration_parameter_changed(unsigned index)
{
    const char *name = parameter_store_name(index);
    if (name && (strncmp(name, "CAL_", 4u) == 0 || strncmp(name, "RC_", 3u) == 0))
        runtime_refresh_calibration();
}


Status runtime_calibration_init(sensor_imu_config_t *imu)
{
    if (imu == NULL) {
        return STATUS_INVALID_ARGUMENT;
    }

    imu_config = imu;
    memcpy(base_imu_rotation, imu->install_rotation, sizeof(base_imu_rotation));
    parameter_store_set_value_hook(calibration_parameter_changed);
    sensor_calibration_service_init();
    sensor_calibration_service_set_complete(calibration_complete);
    runtime_refresh_calibration();
    return STATUS_OK;
}

bool runtime_calibration_mag_ready(void)
{
    return calibration_flag("CAL_MAG_OK");
}
