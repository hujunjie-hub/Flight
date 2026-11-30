/* Synthetic covariance/noise, for Host/SIL only; not sensor identification. */
#include "ins_model.h"
#include "quad_x4_estimator_geometry.h"
#include <cstring>
extern "C" void ins_model_sim_config(ProductEstimatorConfig *out) {
  if (!out)
    return;
  std::memset(out, 0, sizeof(*out));
  out->profile_hash = PRODUCT_PROFILE_ID;
  out->parameter_set_id = 1;
  out->parameter_hash = 0x53494d31;
  out->config_version = 1;
  auto &p = out->payload;
  /* spec/05 §9: the single IMU-to-CG lever arm source is vehicle_model.yaml,
   * emitted as quad_x4_estimator_geometry.h. The FMT-SIM plant's IMU is at the
   * CG, so this fixture currently yields a zero lever arm; a nonzero fixture
   * must also generate the IMU-point specific force in the host plant model. */
  p.imu_to_vehicle_reference_frd_m[0] = QUAD_X4_IMU_TO_CG_FRD_M_X;
  p.imu_to_vehicle_reference_frd_m[1] = QUAD_X4_IMU_TO_CG_FRD_M_Y;
  p.imu_to_vehicle_reference_frd_m[2] = QUAD_X4_IMU_TO_CG_FRD_M_Z;
  unsigned k = 0;
  for (int i = 0; i < 22; ++i)
    for (int j = i; j < 22; ++j) {
      double sigma = i < 3    ? 2
                     : i < 6  ? .2
                     : i < 8  ? .01
                     : i == 8 ? .1
                     : i < 12 ? .001
                     : i < 15 ? .01
                     : i < 21 ? .0001
                              : 1;
      p.initial_covariance_upper[k++] = i == j ? sigma * sigma : 0;
    }
  for (int i = 0; i < 3; ++i) {
    /* Bench-measured ADIS16505-2 noise (FILT_CTRL=0, 1 kHz, 2026-11-30):
     * per-sample gyro sigma 0.15-0.26 dps (=> 8e-5..1.4e-4 rad/s/sqrt(Hz))
     * and accel sigma 0.016 m/s^2 (=> 5e-4); the accel entry keeps 2x
     * flight-vibration margin. Bias priors use the datasheet repeatability
     * (gyro 1e-3 rad/s after 1 s alignment averaging, accel 19.6e-3 m/s^2). */
    p.gyro_noise_density_radps_per_sqrt_hz[i] = (i == 2) ? 1.4e-4 : 8e-5;
    p.accel_noise_density_mps2_per_sqrt_hz[i] = .001;
    p.gyro_bias_std_radps[i] = .001;
    p.accel_bias_std_mps2[i] = .02;
    p.gyro_scale_std[i] = p.accel_scale_std[i] = .0001;
    p.gnss_position_floor_m[i] = .1;
    p.gnss_velocity_floor_mps[i] = .05;
  }
  p.bias_correlation_time_s[0] = p.bias_correlation_time_s[1] = 3600;
  p.scale_correlation_time_s[0] = p.scale_correlation_time_s[1] = 3600;
  /* BMP585 noise 0.21 Pa (~0.018 m) plus vibration; the measurement floor
   * stays 0.08 m because the sensor itself is not the limiting term. The bias
   * random-walk PSD, however, was 2.4e-4 m^2/s, which only models sigma ~0.27 m
   * of ambient pressure drift over 311 s. Measured bench evidence (H723,
   * 2026-11-30, 311 s full-rate window): ambient pressure moved 15.5 Pa
   * (~1.29 m) while the estimator ran static, so the baro innovations were
   * rejected by the NIS gate at 13.5% (4,139/30,727; 0.77% in the 122 s
   * production window) even though every record was still committed. A random
   * walk with q = (1.29 m)^2 / 311 s ~= 5.3e-3 m^2/s reproduces the measured
   * drift; 5.0e-3 m^2/s is that fit rounded to the 1e-3..5e-3 design range.
   * The NIS gate is kept unchanged as outlier protection: only the model
   * mismatch is removed, not the gate. Residual risk: a real climb is
   * partially absorbed by the bias state, bounded by the baro measurement
   * itself (floor 0.08 m) and by the bias prior (0.1 m) plus the walk. */
  p.baro_bias_rw_psd_m2ps = 5.0e-3;
  p.baro_floor_m = .08;
  /* Baro bias prior 0.1 m (the loop above defaults state 21 to 1 m). A 1 m
   * prior let the filter trade a multi-metre vertical offset against the bias
   * state, so the baro stopped pinning absolute height and a drifting
   * single-point GNSS vertical pulled the solution. Pinned at 0.1 m the baro
   * keeps the absolute datum and the bias state only follows real pressure
   * drift (see baro_bias_rw above). Upper-triangular index of state 21
   * (diagonal, 22-state layout) is 252. */
  p.initial_covariance_upper[252] = .1 * .1;
  p.mag_heading_floor_rad = .05;
  p.min_horizontal_field_ut = 10;
  /* Site value for the H723 bench (22.644 N, 114.014 E, 2026-11-30,
   * WMM2025 D ~= -2.5 deg, east-positive). Production must replace this
   * constant with a per-site declination from config (spec 05 TBD). */
  p.magnetic_declination_rad = -0.0436;
  p.magnetic_declination_variance_rad2 = .0001;
  p.initial_latitude_deg = 30;
  p.initial_longitude_deg = 114;
  p.initial_ellipsoid_height_m = 30;
  p.initial_origin_valid_mask = 3;
  p.local_radius_limit_m = 10000;
  p.aiding_mask = PRODUCT_AIDING_GNSS_POSITION | PRODUCT_AIDING_GNSS_VELOCITY |
                  PRODUCT_AIDING_BARO | PRODUCT_AIDING_MAG;
  p.calibration_version = 1;
}
