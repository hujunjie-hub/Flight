/*
 * Host test: split horizontal 2-DOF / vertical 1-DOF GNSS NIS gate.
 *
 * Pins the pure splitNis3() decision (99 % chi-square: 2-DOF 9.2103, 1-DOF
 * 6.6349) and the filter-level contract that a single-point vertical outlier
 * no longer rejects a usable horizontal position/velocity.
 */
#include "kfgins/quad_core.hpp"
#include "kfgins/quad_models.hpp"
#include "kfgins/quad_types.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>

using namespace kfg;

namespace {

QuadConfig make_config() {
    QuadConfig cfg;
    cfg.covariance_decimation_steps = 10;
    cfg.imunoise.gyr_arw = vec3(0.0015, 0.0015, 0.0015);
    cfg.imunoise.acc_vrw = vec3(0.025, 0.025, 0.025);
    cfg.imunoise.gyrbias_std = vec3(5.0e-4, 5.0e-4, 5.0e-4);
    cfg.imunoise.accbias_std = vec3(0.02, 0.02, 0.02);
    cfg.imunoise.gyrscale_std = vec3(1.0e-4, 1.0e-4, 1.0e-4);
    cfg.imunoise.accscale_std = vec3(1.0e-4, 1.0e-4, 1.0e-4);
    cfg.imunoise.corr_time = 3600.0;
    cfg.imunoise.baro_bias_walk = 5.0e-3;
    cfg.antlever = vec3(0.0, 0.0, 0.0);
    cfg.nis_gate_enable = true;
    cfg.baro_origin_height_m = 30.0;
    return cfg;
}

QuadInitState make_init() {
    QuadInitState init;
    init.nominal.pos = vec3(30.5 * kD2R, 114.3 * kD2R, 35.0);
    init.nominal.vel = vec3(0.0, 0.0, 0.0);
    init.nominal.euler = vec3(0.0, 0.0, 0.4);
    init.nominal.cbn = eulerToMatrix(init.nominal.euler);
    init.nominal.qbn = matrixToQuat(init.nominal.cbn);
    init.nominal.gyrbias = vec3(0.0, 0.0, 0.0);
    init.nominal.accbias = vec3(0.0, 0.0, 0.0);
    init.nominal.gyrscale = vec3(0.0, 0.0, 0.0);
    init.nominal.accscale = vec3(0.0, 0.0, 0.0);
    init.nominal.baro_bias = 0.0;
    init.pos_std = vec3(1.0, 1.0, 1.5);
    init.vel_std = vec3(0.1, 0.1, 0.1);
    init.euler_std = vec3(0.02, 0.02, 0.1);
    init.gyrbias_std = vec3(5.0e-4, 5.0e-4, 5.0e-4);
    init.accbias_std = vec3(0.02, 0.02, 0.02);
    init.gyrscale_std = vec3(1.0e-4, 1.0e-4, 1.0e-4);
    init.accscale_std = vec3(1.0e-4, 1.0e-4, 1.0e-4);
    init.baro_bias_std = 1.5;
    return init;
}

ImuIncrement static_increment(const QuadNominal &nominal, double dt) {
    const Vec3 f_nav = vec3(0.0, 0.0, -gravity(nominal.pos));
    const Vec3 f_body = matvecTransposed(nominal.cbn, f_nav);
    ImuIncrement increment;
    increment.dt = dt;
    for (int i = 0; i < 3; ++i) {
        increment.dtheta(i, 0) = nominal.gyrbias(i, 0) * dt;
        increment.dvel(i, 0) = f_body(i, 0) * dt;
    }
    return increment;
}

void settle(QuadCore &core, unsigned steps) {
    const ImuIncrement increment = static_increment(core.nominal(), 0.001);
    for (unsigned i = 0; i < steps; ++i) {
        assert(core.propagate(increment) == kOk);
    }
}

Vec3 ned_delta(const QuadCore &core, const Vec3 &before_pos) {
    const Vec3 dllh = vec3(core.nominal().pos(0, 0) - before_pos(0, 0),
                           core.nominal().pos(1, 0) - before_pos(1, 0),
                           core.nominal().pos(2, 0) - before_pos(2, 0));
    return matvec(earthDR(before_pos), dllh);
}

void test_split_helper() {
    const double s[9] = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    double dz[3];

    /* Healthy: both components inside their own gate. */
    dz[0] = 0.5;
    dz[1] = -0.5;
    dz[2] = 1.0;
    SplitNisDecision decision = splitNis3(dz, s);
    assert(decision.valid && decision.horizontal_ok && decision.vertical_ok);

    /* Vertical outlier only (NIS_v = 10 > 6.6349): horizontal must survive. */
    dz[0] = 0.5;
    dz[1] = 0.5;
    dz[2] = std::sqrt(10.0);
    decision = splitNis3(dz, s);
    assert(decision.valid && decision.horizontal_ok && !decision.vertical_ok);

    /* Horizontal outlier only (NIS_h = 25 > 9.2103). */
    dz[0] = 3.0;
    dz[1] = 4.0;
    dz[2] = 1.0;
    decision = splitNis3(dz, s);
    assert(decision.valid && !decision.horizontal_ok && decision.vertical_ok);

    /* Both components outside their gates. */
    dz[0] = 4.0;
    dz[1] = 4.0;
    dz[2] = 3.0;
    decision = splitNis3(dz, s);
    assert(decision.valid && !decision.horizontal_ok && !decision.vertical_ok);

    /* Boundary: exactly at the 2-DOF threshold is accepted (<=). */
    dz[0] = std::sqrt(kNisThresholdDof2);
    dz[1] = 0.0;
    dz[2] = 0.0;
    decision = splitNis3(dz, s);
    assert(decision.valid && decision.horizontal_ok && decision.vertical_ok);
    dz[0] = std::sqrt(kNisThresholdDof2) + 1.0e-6;
    decision = splitNis3(dz, s);
    assert(decision.valid && !decision.horizontal_ok);

    /* Correlated horizontal block S = [[2,1],[1,2]]: NIS = 2/3. */
    const double correlated[9] = {2.0, 1.0, 0.0, 1.0, 2.0, 0.0, 0.0, 0.0, 1.0};
    dz[0] = 1.0;
    dz[1] = 1.0;
    dz[2] = 0.0;
    decision = splitNis3(dz, correlated);
    assert(decision.valid && decision.horizontal_ok && decision.vertical_ok);

    /* Not positive definite horizontal block: the caller must fall back. */
    const double not_pd[9] = {1.0, 2.0, 0.0, 2.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    decision = splitNis3(dz, not_pd);
    assert(!decision.valid);

    const double nonfinite[9] = {NAN, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    decision = splitNis3(dz, nonfinite);
    assert(!decision.valid);
}

void test_position_vertical_outlier_keeps_horizontal() {
    QuadCore core;
    assert(core.initialize(make_config(), make_init()) == kOk);
    settle(core, 20u);

    const Vec3 predicted = gnssPositionPrediction(core.nominal(), core.config());
    const Vec3 before_pos = core.nominal().pos;
    /* Desired innovation dz = predicted - observed: 0.3 m north, 50 m down. */
    const Vec3 desired = vec3(0.3, -0.2, 50.0);
    GnssPositionObs obs;
    obs.blh = predicted - matvec(earthDRi(core.nominal().pos), desired);
    obs.std = vec3(1.0, 1.0, 1.0);

    assert(core.updateGnssPosition(obs) == kOk);
    assert(core.diagnostics().nis_rejected == 0u);
    assert(core.diagnostics().gnss_pos_vertical_rejects == 1u);
    assert(core.diagnostics().gnss_pos_horizontal_rejects == 0u);
    assert(core.diagnostics().gnss_pos_updates == 1u);
    assert(core.gnssPositionNisRejectStreak() == 0u);

    const Vec3 change = ned_delta(core, before_pos);
    /* Horizontal fix is applied (retract subtracts the error-state estimate,
     * so the NED change has the opposite sign of the innovation), and the
     * 50 m vertical innovation is dropped. */
    assert(std::fabs(change(0, 0) + 0.3) < 0.15);
    assert(std::fabs(change(1, 0) - 0.2) < 0.15);
    assert(std::fabs(change(2, 0)) < 0.05);
}

void test_position_horizontal_outlier_rejected() {
    QuadCore core;
    assert(core.initialize(make_config(), make_init()) == kOk);
    settle(core, 20u);

    const Vec3 predicted = gnssPositionPrediction(core.nominal(), core.config());
    const Vec3 before_pos = core.nominal().pos;
    /* Desired innovation: 50 m north (horizontal outlier), 0.2 m down. */
    const Vec3 desired = vec3(50.0, 0.0, 0.2);
    GnssPositionObs obs;
    obs.blh = predicted - matvec(earthDRi(core.nominal().pos), desired);
    obs.std = vec3(1.0, 1.0, 1.0);

    assert(core.updateGnssPosition(obs) == kErrNisRejected);
    assert(core.diagnostics().nis_rejected == 1u);
    assert(core.diagnostics().gnss_pos_horizontal_rejects == 1u);
    assert(core.diagnostics().gnss_pos_vertical_rejects == 0u);
    assert(core.gnssPositionNisRejectStreak() == 1u);
    const Vec3 change = ned_delta(core, before_pos);
    assert(std::fabs(change(0, 0)) < 0.05);
    assert(std::fabs(change(2, 0)) < 0.05);
}

void test_velocity_split_gate() {
    QuadCore core;
    assert(core.initialize(make_config(), make_init()) == kOk);
    settle(core, 20u);

    const Vec3 omega = vec3(0.0, 0.0, 0.0);
    const Vec3 predicted = gnssVelocityPrediction(core.nominal(), core.config(), omega);
    const Vec3 before_vel = core.nominal().vel;

    /* Vertical velocity outlier: horizontal velocity still applied. */
    GnssVelocityObs obs;
    obs.omega_ib = omega;
    obs.std = vec3(1.0, 1.0, 1.0);
    obs.vel_ned = predicted - vec3(0.2, -0.1, 50.0);
    assert(core.updateGnssVelocity(obs) == kOk);
    assert(core.diagnostics().gnss_vel_vertical_rejects == 1u);
    assert(core.diagnostics().nis_rejected == 0u);
    assert(core.diagnostics().gnss_vel_updates == 1u);
    /* The velocity gain is small (prior sigma 0.1 m/s vs 1 m/s measurement),
     * so only the direction matters: the horizontal correction is applied and
     * the 50 m/s vertical innovation is not. */
    assert(core.nominal().vel(0, 0) - before_vel(0, 0) < -0.001);
    assert(core.nominal().vel(1, 0) - before_vel(1, 0) > 0.0005);
    assert(std::fabs(core.nominal().vel(2, 0) - before_vel(2, 0)) < 0.001);

    /* Horizontal velocity outlier: whole record rejected (conservative). */
    const Vec3 predicted2 = gnssVelocityPrediction(core.nominal(), core.config(), omega);
    obs.vel_ned = predicted2 - vec3(50.0, 0.0, 0.1);
    const Vec3 before2 = core.nominal().vel;
    assert(core.updateGnssVelocity(obs) == kErrNisRejected);
    assert(core.diagnostics().gnss_vel_horizontal_rejects == 1u);
    assert(core.gnssVelocityNisRejectStreak() == 1u);
    assert(std::fabs(core.nominal().vel(0, 0) - before2(0, 0)) < 0.01);
}

void test_gate_disabled_is_unchanged() {
    QuadConfig cfg = make_config();
    cfg.nis_gate_enable = false;
    QuadCore core;
    assert(core.initialize(cfg, make_init()) == kOk);
    settle(core, 20u);
    const Vec3 predicted = gnssPositionPrediction(core.nominal(), core.config());
    const Vec3 before_pos = core.nominal().pos;
    GnssPositionObs obs;
    obs.blh = predicted;
    obs.blh(2, 0) += 50.0;
    obs.std = vec3(1.0, 1.0, 1.0);
    /* With the gate disabled the pre-split behaviour is a full 3-DOF update:
     * the vertical outlier is applied. */
    assert(core.updateGnssPosition(obs) == kOk);
    assert(core.diagnostics().gnss_pos_vertical_rejects == 0u);
    const Vec3 change = ned_delta(core, before_pos);
    assert(std::fabs(change(2, 0)) > 10.0);
}

} // namespace

int main() {
    test_split_helper();
    test_position_vertical_outlier_keeps_horizontal();
    test_position_horizontal_outlier_rejected();
    test_velocity_split_gate();
    test_gate_disabled_is_unchanged();
    std::puts("PASS: split horizontal/vertical GNSS NIS gate keeps horizontal fixes and drops vertical outliers");
    return 0;
}
