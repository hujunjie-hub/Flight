/*
 * Sensor quality metrics.
 *
 * This module computes slow diagnostic metrics from already-consumed sensor
 * samples. It does not participate in the navigation estimator or source
 * admission policy, and its output is informational only.
 */
#include "task_sensor_metrics.h"

#include <math.h>
#include <string.h>

/* ------------------------------------------------------------------------- */
/* Derived sensor metrics for FCU_SENSOR_METRICS                            */
/*                                                                          */
/* These are quality indicators computed from the samples the owners        */
/* already consume. A metric stays validity-clear until its evidence window */
/* exists; the GCS must treat a clear bit as "not provided", never as zero. */
/* ------------------------------------------------------------------------- */
typedef struct {
  float accel_lp_mps2[3];
  float vibration_ms2;
  uint32_t vibration_samples;
  float gyro_mean_radps[3];
  float gyro_var_radps2[3];
  uint32_t stationary_samples;
  float mag_reference_ut;
  float mag_interference_gauss;
  uint32_t mag_samples;
  int mag_reference_valid;
  float baro_reference_offset_m;
  float baro_drift_m_per_min;
  int baro_reference_valid;
  uint64_t baro_first_us;
  uint64_t last_accel_us, last_stationary_gyro_us, last_mag_us, last_baro_us;
  uint64_t last_metrics_us;
} SensorMetricState;
static SensorMetricState metrics_state;
enum { METRICS_PERIOD_US = 500000u, METRIC_SOURCE_MAX_AGE_US = 500000u };

static int metric_finite3(const float v[3]) {
  return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

static float norm_squared(const float v[3]) {
  return v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
}

static bool sample_recent(uint64_t sample, uint64_t now) {
  return sample && now >= sample && now - sample <= METRIC_SOURCE_MAX_AGE_US;
}

static bool nav_current(const NavigationSnapshot *nav, uint64_t now) {
  return nav && nav->header.timestamp_sample_us && nav->header.timestamp_sample_us <= now &&
      now < nav->header.valid_until_us;
}

void task_sensor_metrics_imu(const ImuSample *sample) {
  const float alpha_lp = 0.02f, alpha_rms = 0.001f, alpha_stat = 0.001f;
  const float min_accel = 9.80665f - 1.2f, max_accel = 9.80665f + 1.2f, max_rate = 0.08f;
  unsigned axis;
  if (!sample || !(sample->quality_flags & IMU_Q_ACCEL_VALID) ||
      !metric_finite3(sample->accel_frd_mps2)) return;
  for (axis = 0; axis < 3; ++axis)
    metrics_state.accel_lp_mps2[axis] +=
        alpha_lp * (sample->accel_frd_mps2[axis] - metrics_state.accel_lp_mps2[axis]);
  float hp2 = 0.0f;
  for (axis = 0; axis < 3; ++axis) {
    const float hp = sample->accel_frd_mps2[axis] - metrics_state.accel_lp_mps2[axis];
    hp2 += hp * hp;
  }
  metrics_state.vibration_ms2 += alpha_rms * (hp2 - metrics_state.vibration_ms2);
  if (metrics_state.vibration_samples < UINT32_MAX) ++metrics_state.vibration_samples;
  metrics_state.last_accel_us = sample->header.timestamp_sample_us;

  if (!(sample->quality_flags & IMU_Q_GYRO_VALID) || !metric_finite3(sample->gyro_frd_radps))
    return;
  /* Compare squared norms in the IMU fast path. */
  const float accel2 = norm_squared(sample->accel_frd_mps2);
  if (accel2 < min_accel * min_accel || accel2 > max_accel * max_accel ||
      norm_squared(sample->gyro_frd_radps) > max_rate * max_rate)
    return;
  for (axis = 0; axis < 3; ++axis) {
    const float delta = sample->gyro_frd_radps[axis] - metrics_state.gyro_mean_radps[axis];
    metrics_state.gyro_mean_radps[axis] += alpha_stat * delta;
    metrics_state.gyro_var_radps2[axis] +=
        alpha_stat * (delta * delta - metrics_state.gyro_var_radps2[axis]);
  }
  if (metrics_state.stationary_samples < UINT32_MAX) ++metrics_state.stationary_samples;
  metrics_state.last_stationary_gyro_us = sample->header.timestamp_sample_us;
}

void task_sensor_metrics_measurement(const SensorMeasurement *m, const NavigationSnapshot *nav, uint64_t now) {
  if (!m || !sample_recent(m->header.timestamp_sample_us, now)) return;
  if (m->measurement_kind == PRODUCT_MEASUREMENT_MAG &&
      (m->payload.mag.quality_flags & MAG_Q_FIELD_VALID) &&
      metric_finite3(m->payload.mag.field_frd_ut)) {
    const float norm = sqrtf(norm_squared(m->payload.mag.field_frd_ut));
    if (!metrics_state.mag_reference_valid && norm > 1.0f) {
      metrics_state.mag_reference_ut = norm;
      metrics_state.mag_reference_valid = 1;
    } else if (metrics_state.mag_reference_valid) {
      /* |B| is rotation invariant, so only a field change (interference or a
       * calibration shift) moves it. 1 Gauss = 100 uT. */
      const float deviation = fabsf(norm - metrics_state.mag_reference_ut) / 100.0f;
      metrics_state.mag_interference_gauss +=
          0.05f * (deviation - metrics_state.mag_interference_gauss);
    }
    if (metrics_state.mag_samples < UINT32_MAX) ++metrics_state.mag_samples;
    metrics_state.last_mag_us = m->header.timestamp_sample_us;
  } else if (m->measurement_kind == PRODUCT_MEASUREMENT_BARO &&
             (m->payload.baro.quality_flags & BARO_Q_ALTITUDE_VALID) &&
             isfinite(m->payload.baro.altitude_m)) {
    if (!nav_current(nav, now) || !(nav->core.valid_mask & NAV_VALID_VERTICAL_POSITION) ||
        !isfinite(nav->core.position_ned_m[2])) {
      return;
    }
    const float nav_up_m = -nav->core.position_ned_m[2];
    const float offset_m = m->payload.baro.altitude_m - nav_up_m;
    if (!metrics_state.baro_reference_valid) {
      metrics_state.baro_reference_offset_m = offset_m;
      metrics_state.baro_first_us = now;
      metrics_state.baro_reference_valid = 1;
    } else {
      const uint64_t elapsed_us = now > metrics_state.baro_first_us ? now - metrics_state.baro_first_us : 0u;
      const float elapsed_min = (float)elapsed_us / 60000000.0f;
      if (elapsed_min >= 0.25f) {
        const float slope = (offset_m - metrics_state.baro_reference_offset_m) / elapsed_min;
        metrics_state.baro_drift_m_per_min +=
            0.05f * (slope - metrics_state.baro_drift_m_per_min);
        metrics_state.last_baro_us = m->header.timestamp_sample_us;
      }
    }
  }
}

void task_sensor_metrics_publish(const NavigationSnapshot *nav, uint64_t now) {
  RuntimeSensorMetrics out;
  unsigned axis;
  if (!now) {
    return;
  }
  if (metrics_state.last_metrics_us != 0u && now >= metrics_state.last_metrics_us &&
      now - metrics_state.last_metrics_us < METRICS_PERIOD_US) {
    return;
  }
  metrics_state.last_metrics_us = now;
  memset(&out, 0, sizeof(out));
  out.updated_us = now;
  if (nav_current(nav, now) && (nav->core.valid_mask & NAV_VALID_ATTITUDE) &&
      isfinite(nav->core.attitude_std_rad[0]) && isfinite(nav->core.attitude_std_rad[1]) &&
      isfinite(nav->core.attitude_std_rad[2])) {
    const float sx = nav->core.attitude_std_rad[0], sy = nav->core.attitude_std_rad[1],
                sz = nav->core.attitude_std_rad[2];
    float magnitude_deg = sqrtf(sx * sx + sy * sy + sz * sz) * 57.29578f;
    if (magnitude_deg > 180.0f) magnitude_deg = 180.0f;
    out.attitude_error_deg = magnitude_deg;
    out.validity_mask |= RUNTIME_METRIC_ATTITUDE_ERROR;
  }
  if (metrics_state.stationary_samples >= 1000u && sample_recent(metrics_state.last_stationary_gyro_us, now)) {
    float variance = 0.0f;
    for (axis = 0; axis < 3; ++axis) variance += metrics_state.gyro_var_radps2[axis];
    out.gyro_bias_stability_dps = sqrtf(variance) * 57.29578f;
    out.validity_mask |= RUNTIME_METRIC_GYRO_STABILITY;
  }
  if (metrics_state.mag_samples >= 20u && metrics_state.mag_reference_valid &&
      sample_recent(metrics_state.last_mag_us, now)) {
    out.mag_interference_gauss = metrics_state.mag_interference_gauss;
    out.validity_mask |= RUNTIME_METRIC_MAG_INTERFERENCE;
  }
  if (sample_recent(metrics_state.last_baro_us, now) && now >= metrics_state.baro_first_us &&
      now - metrics_state.baro_first_us >= 20000000u) {
    out.baro_drift_m_per_min = metrics_state.baro_drift_m_per_min;
    out.validity_mask |= RUNTIME_METRIC_BARO_DRIFT;
  }
  if (metrics_state.vibration_samples >= 1000u && sample_recent(metrics_state.last_accel_us, now)) {
    out.vibration_rms_g = sqrtf(metrics_state.vibration_ms2) / 9.80665f;
    out.validity_mask |= RUNTIME_METRIC_VIBRATION;
  }
  runtime_merge_sensor_metrics(&out);
}


void task_sensor_metrics_reset(void)
{
    memset(&metrics_state, 0, sizeof(metrics_state));
}
