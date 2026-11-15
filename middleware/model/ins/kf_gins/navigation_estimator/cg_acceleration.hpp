/* Reconstruction of the public CG acceleration from the IMU specific force.
 *
 * spec/02 §1.4: ImuSample.accel_frd_mps2 is specific force at the IMU
 * measurement centre; NavigationSnapshot.acceleration_ned_mps2 is the
 * gravity-removed motion acceleration of the *centre of gravity*.
 *
 * spec/05 §9: the KF-GINS nominal state is the IMU centre, so the published CG
 * acceleration must add the lever-arm terms alpha x l and omega x (omega x l)
 * (plus the navigation-frame rotation terms) and be time aligned. When no
 * trustworthy angular acceleration is available the ACCELERATION validity bit
 * must be withheld and the vector published as zero.
 *
 * This header is deliberately free of estimator state so the kinematics and
 * the fail-closed gate can be unit tested without a filter. */
#pragma once

#include <cmath>
#include <cstdint>

#include "kfgins/quad_earth.hpp"
#include "kfgins/quad_math.hpp"

namespace ins {

/* A lever arm beyond 1 m is not a plausible IMU-to-CG offset for this
 * airframe (motor arms are 0.18 m); treating it as configured data would
 * silently publish a CG acceleration from an unvalidated geometry. */
constexpr double kMaxImuToCgLeverM = 1.0;
/* Differentiating the gyro is only meaningful at IMU rates. Above 100 rad/s^2
 * the sample pair is not a trustworthy angular acceleration for this airframe
 * (the SIM envelope is 4 rad/s per axis). */
constexpr double kMaxAngularAccelerationRadps2 = 100.0;
constexpr double kMinAngularAccelerationDtS = 5.0e-4;
constexpr double kMaxAngularAccelerationDtS = 5.0e-2;
constexpr double kLeverEpsilonM = 1.0e-9;
constexpr double kMaxPublishedAccelerationMps2 = 100.0;

struct CgAccelerationInput {
  kfg::Mat3 cbn{};                 /* body FRD -> local NED */
  kfg::Vec3 omega_body{};          /* bias/scale corrected body rate */
  kfg::Vec3 alpha_body{};          /* body angular acceleration */
  kfg::Vec3 specific_force_body{}; /* bias/scale corrected specific force */
  kfg::Vec3 lever_body{};          /* IMU centre -> CG, FRD */
  double latitude_rad = 0.0;       /* for the earth-rate terms */
  double gravity_mps2 = 0.0;       /* positive down, kfg::gravity() */
  bool alpha_valid = false;
};

struct CgAccelerationResult {
  kfg::Vec3 ned{};
  bool valid = false;
  bool lever_compensated = false;
};

inline bool finiteVec3(const kfg::Vec3 &v) {
  for (int i = 0; i < 3; ++i)
    if (!std::isfinite(v(i, 0)))
      return false;
  return true;
}

/* alpha = (omega_k - omega_{k-1}) / dt. The pair must straddle a plausible IMU
 * period and the result must stay inside the airframe bound; otherwise the
 * caller must withhold the acceleration validity bit. */
inline bool angularAccelerationAvailable(const kfg::Vec3 &omega_now,
                                         const kfg::Vec3 &omega_prev,
                                         std::uint64_t now_us,
                                         std::uint64_t prev_us,
                                         kfg::Vec3 &alpha) {
  if (now_us <= prev_us || !finiteVec3(omega_now) || !finiteVec3(omega_prev))
    return false;
  const double dt = static_cast<double>(now_us - prev_us) * 1.0e-6;
  if (!(dt >= kMinAngularAccelerationDtS) || !(dt <= kMaxAngularAccelerationDtS))
    return false;
  for (int i = 0; i < 3; ++i) {
    const double value = (omega_now(i, 0) - omega_prev(i, 0)) / dt;
    if (!std::isfinite(value) || std::fabs(value) > kMaxAngularAccelerationRadps2)
      return false;
    alpha(i, 0) = value;
  }
  return true;
}

inline CgAccelerationResult computeCgAcceleration(const CgAccelerationInput &in) {
  CgAccelerationResult out{};
  if (!finiteVec3(in.specific_force_body) || !finiteVec3(in.omega_body) ||
      !finiteVec3(in.lever_body) || !std::isfinite(in.gravity_mps2))
    return out;

  const double lever_distance = kfg::norm(in.lever_body);
  if (!std::isfinite(lever_distance) || lever_distance > kMaxImuToCgLeverM)
    return out;

  kfg::Vec3 acceleration = kfg::matvec(in.cbn, in.specific_force_body);
  acceleration(2, 0) += in.gravity_mps2;

  if (lever_distance > kLeverEpsilonM) {
    if (!in.alpha_valid || !finiteVec3(in.alpha_body))
      return out;
    const kfg::Vec3 omega_cross_lever = kfg::cross(in.omega_body, in.lever_body);
    const kfg::Vec3 lever_acceleration_body =
        kfg::cross(in.alpha_body, in.lever_body) +
        kfg::cross(in.omega_body, omega_cross_lever);
    kfg::Vec3 lever_acceleration_ned = kfg::matvec(in.cbn, lever_acceleration_body);
    /* The published velocity is v_CG = v_IMU + C(omega x l) - omega_in x (C l),
     * so differentiating it adds the navigation-frame rotation terms. The
     * transport rate is bounded by |v|/R (< 1e-4 rad/s here) and is folded into
     * the documented residual bound instead of being differentiated again. */
    const kfg::Vec3 omega_in_ned =
        kfg::vec3(kfg::WGS84_WIE * std::cos(in.latitude_rad), 0.0,
                  -kfg::WGS84_WIE * std::sin(in.latitude_rad));
    const kfg::Vec3 lever_velocity_ned = kfg::matvec(in.cbn, omega_cross_lever);
    const kfg::Vec3 lever_offset_ned = kfg::matvec(in.cbn, in.lever_body);
    lever_acceleration_ned =
        lever_acceleration_ned + kfg::cross(
            omega_in_ned,
            kfg::cross(omega_in_ned, lever_offset_ned) - kfg::vec3(
                2.0 * lever_velocity_ned(0, 0), 2.0 * lever_velocity_ned(1, 0),
                2.0 * lever_velocity_ned(2, 0)));
    acceleration = acceleration + lever_acceleration_ned;
    out.lever_compensated = true;
  }

  if (!finiteVec3(acceleration) || kfg::norm(acceleration) > kMaxPublishedAccelerationMps2)
    return out;
  out.ned = acceleration;
  out.valid = true;
  return out;
}

} // namespace ins
