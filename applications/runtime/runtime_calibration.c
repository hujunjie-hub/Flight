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

#if defined(FLIGHT_BENCH_MOUNT_ALIGN) && defined(FLIGHT_SIM_LINK)
#error "FLIGHT_BENCH_MOUNT_ALIGN is a physical bench feature and requires a native image"
#endif

static sensor_imu_config_t *imu_config;
static float base_imu_rotation[3][3];

#if defined(FLIGHT_BENCH_MOUNT_ALIGN)
/* Bench-only measured mounting alignment (env FLIGHT_BENCH_MOUNT_ALIGN=1).
 *
 * On the flat bench the ADIS16505-2 is mounted rotated (sensor Z points up),
 * so M2 reports accel_frd ~ (-1.14,-0.07,+9.75) m/s^2 and M3 initialises with
 * roll ~ -175 deg. install_rotation (sensor -> body FRD) is a compile-time
 * identity and the true mounting rotation is not readable from a silkscreen,
 * so it is measured from gravity instead:
 *
 *   a_hat = mean(accel) / |mean(accel)|          (stationary ~1 s window)
 *   t     = (0,0,-1)                             (level specific force, FRD)
 *   axis  = a_hat x t / |a_hat x t|
 *   angle = atan2(|a_hat x t|, a_hat . t)        (equivalent to acos(a_hat.t))
 *   R     = I + sin(angle)*[axis]x + (1-cos(angle))*[axis]x^2  (Rodrigues)
 *
 * R is the minimal rotation taking the measured gravity direction to body Z,
 * i.e. it fixes tilt only. Absolute yaw is unobservable from static gravity
 * (spec 05 section 4.2 item 6) and stays the bench yaw convention: the
 * minimal rotation adds no yaw beyond the tilt correction.
 *
 * The estimator's static alignment must never see the un-aligned samples, so
 * the IMU fast task withholds every sample from estimator_push_imu() while
 * this window is being measured. R is installed as the bench *base* install
 * rotation; runtime_refresh_calibration() composes the measured level trim on
 * top (trim * bench * base), so a CAL_* parameter refresh can never erase it.
 * The same R is pushed into the magnetometer submission path so M2 hands M3
 * the field in the same FRD frame as the IMU. That assumes the BMM350 axes
 * are aligned with the IMU axes, which is NOT verified on this board: heading
 * and MAG NIS must confirm it once aiding is enabled.
 *
 * Fail-closed: if the window is not stationary, |accel| is not g or too few
 * samples arrive, identity is kept, a warning is logged, and the run behaves
 * exactly as before this feature existed.
 */
#define BENCH_ALIGN_TARGET_SAMPLES 1000u       /* 1 s at the 1 kHz IMU rate */
#define BENCH_ALIGN_MIN_DURATION_US 900000u
#define BENCH_ALIGN_MAX_ATTEMPTS 3u
#define BENCH_ALIGN_MIN_GRAVITY_MPS2 9.65f
#define BENCH_ALIGN_MAX_GRAVITY_MPS2 9.95f
#define BENCH_ALIGN_MAX_GYRO_RMS_RADPS 0.05f   /* 2.9 deg/s */
#define BENCH_ALIGN_MAX_GYRO_VARIANCE 1.0e-4f  /* (rad/s)^2, estimator gate */
#define BENCH_ALIGN_MAX_ACCEL_VARIANCE 1.0e-2f /* (m/s^2)^2, estimator gate */
#define BENCH_ALIGN_RAD2DEG 57.29577951308232f

/* Expected static field in Shenzhen: |B| ~ 45 uT, inclination ~30-40 deg down
 * (BMM350 reports FRD, so +Z is down). Used only as a one-shot sanity tag. */
#define BENCH_ALIGN_MAG_MIN_UT 25.0f
#define BENCH_ALIGN_MAG_MAX_UT 65.0f
#define BENCH_ALIGN_DIP_MIN_DEG 10.0f
#define BENCH_ALIGN_DIP_MAX_DEG 70.0f

static const float bench_align_identity[3][3] = {{1.0f, 0.0f, 0.0f},
                                                 {0.0f, 1.0f, 0.0f},
                                                 {0.0f, 0.0f, 1.0f}};
/* Measured sensor -> body base rotation; identity until the window is accepted. */
static float bench_rotation[3][3] = {{1.0f, 0.0f, 0.0f},
                                     {0.0f, 1.0f, 0.0f},
                                     {0.0f, 0.0f, 1.0f}};
static bool bench_align_finished;
static unsigned bench_align_attempts;
static uint32_t bench_align_samples;
static uint64_t bench_align_first_us;
static double bench_align_sum[6];    /* gyro xyz, accel xyz */
static double bench_align_sum_sq[6];
#endif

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
    return isfinite(value) && value > 1.0e-6f ? value : 1.0f;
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
    const float rx[3][3] = {{1.0f, 0.0f, 0.0f}, {0.0f, cr, sr}, {0.0f, -sr, cr}};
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
#if defined(FLIGHT_BENCH_MOUNT_ALIGN)
    {
        /* The measured bench mounting rotation is the base of the M2 install
         * rotation: the level trim is measured on already-aligned gravity, so
         * it must be applied last:
         *
         *   accel_body = trim * R_bench * base * accel_sensor
         *
         * A CAL_* refresh re-reads bench_rotation and therefore can never
         * overwrite it. */
        float bench[3][3], bench_base[3][3], composed[3][3];

        rt_enter_critical();
        memcpy(bench, bench_rotation, sizeof(bench));
        rt_exit_critical();
        rotation_multiply(bench, base_imu_rotation, bench_base);
        rotation_multiply(trim, bench_base, composed);
        memcpy(rotation, composed, sizeof(rotation));
    }
#endif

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

#if defined(FLIGHT_BENCH_MOUNT_ALIGN)
static void bench_align_reset_window(void)
{
    bench_align_samples = 0u;
    bench_align_first_us = 0u;
    memset(bench_align_sum, 0, sizeof(bench_align_sum));
    memset(bench_align_sum_sq, 0, sizeof(bench_align_sum_sq));
}

static void bench_align_rotate(const float rotation[3][3], const float in[3],
                               float out[3])
{
    for (unsigned row = 0; row < 3; ++row) {
        out[row] = rotation[row][0] * in[0] + rotation[row][1] * in[1] +
                   rotation[row][2] * in[2];
    }
}

/* Minimal (Rodrigues) rotation that takes the measured gravity direction to
 * body (0,0,-1). Returns false when the input is not a usable direction; the
 * caller then keeps the identity rotation (fail-closed). */
static bool bench_align_rotation_from_gravity(const float a_hat[3], float out[3][3])
{
    const float target[3] = {0.0f, 0.0f, -1.0f};
    const float dot = a_hat[0] * target[0] + a_hat[1] * target[1] +
                      a_hat[2] * target[2];
    float axis[3] = {a_hat[1] * target[2] - a_hat[2] * target[1],
                     a_hat[2] * target[0] - a_hat[0] * target[2],
                     a_hat[0] * target[1] - a_hat[1] * target[0]};
    const float sin_angle = sqrtf(axis[0] * axis[0] + axis[1] * axis[1] +
                                  axis[2] * axis[2]);
    float angle;

    if (!isfinite(dot) || !isfinite(sin_angle)) {
        return false;
    }
    if (sin_angle < 1.0e-6f) {
        if (dot > 0.0f) {
            /* Already level: the bench needs no tilt correction. */
            memcpy(out, bench_align_identity, sizeof(bench_align_identity));
            return true;
        }
        /* Exactly antiparallel (sensor Z up): any perpendicular axis gives the
         * same 180 deg correction; pick +X deterministically. */
        axis[0] = 1.0f;
        axis[1] = 0.0f;
        axis[2] = 0.0f;
        angle = (float)3.14159265358979323846;
    } else {
        const float inverse = 1.0f / sin_angle;
        axis[0] *= inverse;
        axis[1] *= inverse;
        axis[2] *= inverse;
        /* atan2(|a x t|, a.t) is acos(a.t) without its precision loss near 0
         * and pi. */
        angle = atan2f(sin_angle, dot);
    }
    {
        const float c = cosf(angle), s = sinf(angle), v = 1.0f - c;
        const float x = axis[0], y = axis[1], z = axis[2];
        float check[3];
        float error_sq = 0.0f;

        out[0][0] = c + x * x * v;
        out[0][1] = x * y * v - z * s;
        out[0][2] = x * z * v + y * s;
        out[1][0] = y * x * v + z * s;
        out[1][1] = c + y * y * v;
        out[1][2] = y * z * v - x * s;
        out[2][0] = z * x * v - y * s;
        out[2][1] = z * y * v + x * s;
        out[2][2] = c + z * z * v;
        /* Self-check: the constructed rotation must reproduce the target. */
        bench_align_rotate(out, a_hat, check);
        for (unsigned axis_index = 0; axis_index < 3; ++axis_index) {
            const float delta = check[axis_index] - target[axis_index];
            error_sq += delta * delta;
        }
        if (!(error_sq <= 1.0e-6f)) {
            return false;
        }
    }
    return true;
}

void runtime_calibration_set_bench_rotation(const float rotation[3][3])
{
    if (rotation == NULL) {
        return;
    }
    for (unsigned row = 0; row < 3; ++row) {
        for (unsigned column = 0; column < 3; ++column) {
            if (!isfinite(rotation[row][column])) {
                return; /* keep identity rather than corrupt every IMU sample */
            }
        }
    }
    rt_enter_critical();
    memcpy(bench_rotation, rotation, sizeof(bench_rotation));
    rt_exit_critical();
    /* Recompose the live IMU config immediately (trim * bench * base). */
    runtime_refresh_calibration();
}

static void bench_align_finish_identity(unsigned attempts, uint32_t samples,
                                        float gyro_rms, const float mean_accel[3],
                                        float accel_norm)
{
    bench_align_finished = true;
    bench_align_reset_window();
    rt_kprintf("[BENCH_ALIGN] WARN: stationary window rejected (%u/%u attempts), "
               "keeping identity install rotation (sensor axes assumed FRD): "
               "n=%u gyro_rms=%.3f a=(%.3f,%.3f,%.3f) |a|=%.3f\n",
               attempts, (unsigned)BENCH_ALIGN_MAX_ATTEMPTS, (unsigned)samples,
               (double)gyro_rms, (double)mean_accel[0], (double)mean_accel[1],
               (double)mean_accel[2], (double)accel_norm);
}

bool runtime_calibration_bench_align_feed(const ImuSample *sample)
{
    uint64_t sample_us;
    float mean_accel[3];
    float a_hat[3];
    float accel_norm;
    float gyro_rms;
    double gyro_rms_sq = 0.0, accel_norm_sq = 0.0;
    bool stationary = true;

    if (sample == NULL || bench_align_finished) {
        return false;
    }
    sample_us = sample->header.timestamp_sample_us;
    if (sample_us == 0u) {
        sample_us = runtime_now_us();
    }
    if (bench_align_samples != 0u && sample_us < bench_align_first_us) {
        bench_align_reset_window(); /* time discontinuity: restart the window */
    }
    if (bench_align_samples == 0u) {
        bench_align_first_us = sample_us;
    }
    for (unsigned axis = 0; axis < 3; ++axis) {
        const double gyro = (double)sample->gyro_frd_radps[axis];
        const double accel = (double)sample->accel_frd_mps2[axis];

        bench_align_sum[axis] += gyro;
        bench_align_sum_sq[axis] += gyro * gyro;
        bench_align_sum[3u + axis] += accel;
        bench_align_sum_sq[3u + axis] += accel * accel;
    }
    ++bench_align_samples;
    if (bench_align_samples < BENCH_ALIGN_TARGET_SAMPLES ||
        sample_us - bench_align_first_us < (uint64_t)BENCH_ALIGN_MIN_DURATION_US) {
        return true; /* still measuring: withhold the sample from the estimator */
    }

    {
        const double count = (double)bench_align_samples;

        for (unsigned axis = 0; axis < 3; ++axis) {
            const double gyro_mean = bench_align_sum[axis] / count;
            const double accel_mean = bench_align_sum[3u + axis] / count;
            const double gyro_variance =
                bench_align_sum_sq[axis] / count - gyro_mean * gyro_mean;
            const double accel_variance =
                bench_align_sum_sq[3u + axis] / count - accel_mean * accel_mean;

            mean_accel[axis] = (float)accel_mean;
            gyro_rms_sq += gyro_mean * gyro_mean;
            accel_norm_sq += accel_mean * accel_mean;
            if (!(gyro_variance <= (double)BENCH_ALIGN_MAX_GYRO_VARIANCE) ||
                !(accel_variance <= (double)BENCH_ALIGN_MAX_ACCEL_VARIANCE)) {
                stationary = false;
            }
        }
    }
    gyro_rms = sqrtf((float)gyro_rms_sq);
    accel_norm = sqrtf((float)accel_norm_sq);
    if (!stationary || !(gyro_rms <= BENCH_ALIGN_MAX_GYRO_RMS_RADPS) ||
        !(accel_norm >= BENCH_ALIGN_MIN_GRAVITY_MPS2) ||
        !(accel_norm <= BENCH_ALIGN_MAX_GRAVITY_MPS2)) {
        const uint32_t rejected_samples = bench_align_samples;

        ++bench_align_attempts;
        bench_align_reset_window();
        rt_kprintf("[BENCH_ALIGN] WARN: window %u not stationary/valid "
                   "(n=%u gyro_rms=%.3f a=(%.3f,%.3f,%.3f) |a|=%.3f), %s\n",
                   bench_align_attempts, (unsigned)rejected_samples,
                   (double)gyro_rms, (double)mean_accel[0], (double)mean_accel[1],
                   (double)mean_accel[2], (double)accel_norm,
                   bench_align_attempts < BENCH_ALIGN_MAX_ATTEMPTS ? "retrying"
                                                                   : "giving up");
        if (bench_align_attempts >= BENCH_ALIGN_MAX_ATTEMPTS) {
            bench_align_finish_identity(bench_align_attempts, rejected_samples,
                                        gyro_rms, mean_accel, accel_norm);
        }
        return bench_align_attempts < BENCH_ALIGN_MAX_ATTEMPTS;
    }

    for (unsigned axis = 0; axis < 3; ++axis) {
        a_hat[axis] = mean_accel[axis] / accel_norm;
    }
    {
        float rotation[3][3];
        float accel_body[3];
        float mag_sensor[3] = {0.0f, 0.0f, 0.0f};
        float mag_body[3] = {0.0f, 0.0f, 0.0f};
        const bool have_mag = sensor_mag_latest_calibrated(mag_sensor);
        const char *mag_check = "MAG_NONE";
        float mag_norm = 0.0f;
        float dip_deg = 0.0f;

        if (!bench_align_rotation_from_gravity(a_hat, rotation)) {
            ++bench_align_attempts;
            bench_align_reset_window();
            rt_kprintf("[BENCH_ALIGN] WARN: degenerate gravity direction, "
                       "attempt %u/%u\n", bench_align_attempts,
                       (unsigned)BENCH_ALIGN_MAX_ATTEMPTS);
            if (bench_align_attempts >= BENCH_ALIGN_MAX_ATTEMPTS) {
                bench_align_finish_identity(bench_align_attempts,
                                            (uint32_t)BENCH_ALIGN_TARGET_SAMPLES,
                                            gyro_rms, mean_accel, accel_norm);
            }
            return bench_align_attempts < BENCH_ALIGN_MAX_ATTEMPTS;
        }
        bench_align_rotate(rotation, mean_accel, accel_body);
        /* Install before logging so the very next M2 sample is aligned. */
        runtime_calibration_set_bench_rotation(rotation);
        sensor_mag_set_install_rotation(rotation);
        bench_align_finished = true;
        if (have_mag) {
            bench_align_rotate(rotation, mag_sensor, mag_body);
            mag_norm = sqrtf(mag_body[0] * mag_body[0] +
                             mag_body[1] * mag_body[1] +
                             mag_body[2] * mag_body[2]);
            dip_deg = atan2f(mag_body[2], hypotf(mag_body[0], mag_body[1])) *
                      BENCH_ALIGN_RAD2DEG;
            if (mag_norm >= BENCH_ALIGN_MAG_MIN_UT &&
                mag_norm <= BENCH_ALIGN_MAG_MAX_UT &&
                dip_deg >= BENCH_ALIGN_DIP_MIN_DEG &&
                dip_deg <= BENCH_ALIGN_DIP_MAX_DEG) {
                mag_check = "MAG_OK";
            } else {
                mag_check = "MAG_SUSPECT";
            }
        }
        /* One-shot manual sanity line (must fit RT_CONSOLEBUF_SIZE-1 = 255
         * bytes): raw mean accel, |a|, the 9 chosen R floats, the resulting
         * body accel (expect ~(0,0,-9.8)), and the calibrated field in sensor
         * axes and after the same R. */
        rt_kprintf("[BENCH_ALIGN] a=(%.2f,%.2f,%.2f) |a|=%.2f n=%u "
                   "R=[%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f] "
                   "ab=(%.2f,%.2f,%.2f) "
                   "mag=(%.1f,%.1f,%.1f)->(%.1f,%.1f,%.1f)uT |B|=%.1f dip=%.1f %s\n",
                   (double)mean_accel[0], (double)mean_accel[1],
                   (double)mean_accel[2], (double)accel_norm,
                   (unsigned)bench_align_samples,
                   (double)rotation[0][0], (double)rotation[0][1],
                   (double)rotation[0][2], (double)rotation[1][0],
                   (double)rotation[1][1], (double)rotation[1][2],
                   (double)rotation[2][0], (double)rotation[2][1],
                   (double)rotation[2][2],
                   (double)accel_body[0], (double)accel_body[1],
                   (double)accel_body[2], (double)mag_sensor[0],
                   (double)mag_sensor[1], (double)mag_sensor[2],
                   (double)mag_body[0], (double)mag_body[1], (double)mag_body[2],
                   (double)mag_norm, (double)dip_deg, mag_check);
        bench_align_reset_window();
    }
    /* The sample that completes the window was already decoded with the old
     * (identity) install rotation, so it must still be withheld; every later
     * sample is read with the measured rotation and is handed to the estimator
     * normally. */
    return true;
}
#endif /* FLIGHT_BENCH_MOUNT_ALIGN */


static void calibration_complete(const SensorCalibrationStatus *status)
{
    if (!status || status->state != SENSOR_CAL_DONE)
        return;
    /* Gyro input is in the native sensor frame before correction. Accel,
     * magnetometer and level procedures measure residual corrections. */
    switch (status->kind) {
    case SENSOR_CAL_GYRO:
        store_calibration_value("CAL_GYRO_X", status->gyro_bias_dps[0]);
        store_calibration_value("CAL_GYRO_Y", status->gyro_bias_dps[1]);
        store_calibration_value("CAL_GYRO_Z", status->gyro_bias_dps[2]);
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
#if defined(FLIGHT_NOR_LOG_ENABLE) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
    runtime_calibration_storage_queue();
#endif
}

static void calibration_parameter_changed(unsigned index)
{
    const char *name = parameter_store_name(index);
    if (!name)
        return;
#if defined(FLIGHT_NOR_LOG_ENABLE) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
    if (parameter_store_is_tuning(index)) {
        runtime_tuning_storage_queue();
        return;
    }
#endif
    if (strncmp(name, "RC_MODE_", 8u) == 0 || strncmp(name, "RC_AUX_", 7u) == 0 ||
        strncmp(name, "RC_REV_", 7u) == 0) {
#if defined(FLIGHT_NOR_LOG_ENABLE) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
        runtime_calibration_storage_queue();
#endif
    } else if (strncmp(name, "CAL_", 4u) == 0 || strncmp(name, "RC_", 3u) == 0) {
        runtime_refresh_calibration();
    }
}


Status runtime_calibration_init(sensor_imu_config_t *imu)
{
    if (imu == NULL) {
        return STATUS_INVALID_ARGUMENT;
    }

    imu_config = imu;
#if defined(FLIGHT_NOR_LOG_ENABLE) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
    runtime_calibration_storage_load();
#endif
    memcpy(base_imu_rotation, imu->install_rotation, sizeof(base_imu_rotation));
#if defined(FLIGHT_BENCH_MOUNT_ALIGN)
    /* Every runtime start measures the mount rotation again: a previous run
     * (or a stop/start cycle) must never leave a stale rotation installed. */
    rt_enter_critical();
    memcpy(bench_rotation, bench_align_identity, sizeof(bench_rotation));
    rt_exit_critical();
    bench_align_finished = false;
    bench_align_attempts = 0u;
    bench_align_reset_window();
#endif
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
