/*
 * CR covariance-decimation validation (M3-COV-DEC-01/02/03), Host only.
 *
 * CR: build/validation/m3fusion-20261128/CR_COVARIANCE_DECIMATION_DRAFT.md
 * (direction A: nominal state at 1 kHz, 22x22 Phi/Q aggregated over N IMU
 * increments). These tests are the Host evidence for the CR validation plan:
 *
 *   M3-COV-DEC-01  decimated vs per-IMU state/covariance deviation bound on a
 *                  synthetic scenario with a fixed seed, and the measured
 *                  deviation against the first-order truncation envelope.
 *   M3-COV-DEC-02  active vs shadow replay consistency for N = 1/5/10 and the
 *                  fail-closed rejection of a non-boundary replay target.
 *   M3-COV-DEC-03  covariance symmetry / positive definiteness / NIS behaviour
 *                  and grouping stability on a long run.
 *
 * Scope: Host x86-64 wall clock only. This is NOT H723 WCET, HIL or flight
 * evidence; M3-COV-DEC-04/05 stay target-measured items in the CR.
 */

#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#include "observation_replay/ins_replay.hpp"
#include "kfgins/quad_core.hpp"
#include "kfgins/quad_models.hpp"

using namespace kfg;
using namespace ins;

static int g_checks;
static int g_failures;

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        ++g_checks;                                                                                \
        if (!(cond)) {                                                                             \
            ++g_failures;                                                                          \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                            \
        }                                                                                          \
    } while (0)

#define CHECK_LE(value, bound)                                                                     \
    do {                                                                                           \
        ++g_checks;                                                                                \
        const double v_ = (value);                                                                 \
        const double b_ = (bound);                                                                 \
        if (!(v_ <= b_)) {                                                                         \
            ++g_failures;                                                                          \
            std::printf("FAIL %s:%d: %s = %.6e > bound %.6e\n", __FILE__, __LINE__, #value, v_, b_);\
        }                                                                                          \
    } while (0)

namespace {

constexpr std::uint32_t kSeed = 0x20261128u;
constexpr double kDt = 0.001;

/* Fixed-seed generator (LCG, Numerical Recipes constants): reproducible on every
 * Host/compiler, and the seed is printed with the evidence. */
struct Lcg {
    std::uint32_t state;
    explicit Lcg(std::uint32_t seed) : state(seed) {}
    std::uint32_t next() {
        state = 1664525u * state + 1013904223u;
        return state;
    }
    /* Uniform in [-1, 1). */
    double uniform() { return static_cast<double>(next()) * (2.0 / 4294967296.0) - 1.0; }
};

QuadConfig make_config(std::uint32_t steps) {
    QuadConfig cfg;
    cfg.imunoise.gyr_arw = vec3(0.0015, 0.0015, 0.0015);
    cfg.imunoise.acc_vrw = vec3(0.025, 0.025, 0.025);
    cfg.imunoise.gyrbias_std = vec3(5.0e-4, 5.0e-4, 5.0e-4);
    cfg.imunoise.accbias_std = vec3(0.02, 0.02, 0.02);
    cfg.imunoise.gyrscale_std = vec3(1.0e-4, 1.0e-4, 1.0e-4);
    cfg.imunoise.accscale_std = vec3(1.0e-4, 1.0e-4, 1.0e-4);
    cfg.imunoise.corr_time = 3600.0;
    cfg.imunoise.baro_bias_walk = 1.0e-4;
    cfg.antlever = vec3(0.12, -0.05, 0.21);
    cfg.nis_gate_enable = true;
    cfg.baro_origin_height_m = 30.0;
    cfg.covariance_decimation_steps = static_cast<std::uint8_t>(steps);
    return cfg;
}

QuadInitState make_init() {
    QuadInitState init;
    init.nominal.pos = vec3(30.5 * kD2R, 114.3 * kD2R, 35.0);
    init.nominal.vel = vec3(4.0, -1.5, 0.2);
    init.nominal.euler = vec3(0.01, -0.02, 0.4);
    init.nominal.cbn = eulerToMatrix(init.nominal.euler);
    init.nominal.qbn = matrixToQuat(init.nominal.cbn);
    init.nominal.gyrbias = vec3(1.0e-4, -2.0e-4, 3.0e-4);
    init.nominal.accbias = vec3(0.01, -0.02, 0.03);
    init.nominal.gyrscale = vec3(0.0, 0.0, 0.0);
    init.nominal.accscale = vec3(0.0, 0.0, 0.0);
    init.nominal.baro_bias = 0.5;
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

/*
 * Synthetic raw IMU increment: constant body rate / specific force near hover
 * with a small deterministic dither, plus the true sensor bias (the core
 * compensates with its current estimate). Keeping the vehicle nearly static
 * keeps the scenario bounded without hiding the attitude/velocity coupling that
 * drives the first-order Phi truncation.
 */
ImuIncrement synthetic_increment(std::uint32_t step, const QuadNominal &nominal, Lcg &rng) {
    const double t = static_cast<double>(step) * kDt;
    const double omega[3] = {0.02 * std::sin(0.7 * t) + 2.0e-4 * rng.uniform(),
                             0.015 * std::cos(0.5 * t) + 2.0e-4 * rng.uniform(),
                             0.03 * std::sin(0.25 * t) + 2.0e-4 * rng.uniform()};
    const Vec3 f_nav = vec3(0.3 * std::sin(0.4 * t), 0.2 * std::cos(0.3 * t),
                            -gravity(nominal.pos) + 0.2 * std::sin(0.6 * t));
    const Vec3 f_body = matvecTransposed(nominal.cbn, f_nav);
    ImuIncrement increment;
    increment.dt = kDt;
    for (int i = 0; i < 3; ++i) {
        const double gb = nominal.gyrbias(i, 0) * 2.0; /* true bias = 2 x initial estimate */
        const double ab = nominal.accbias(i, 0) * 2.0;
        increment.dtheta(i, 0) =
            (omega[i] + nominal.gyrbias(i, 0) + gb + 5.0e-4 * rng.uniform()) * kDt;
        increment.dvel(i, 0) = (f_body(i, 0) + ab + 0.02 * rng.uniform()) * kDt;
    }
    return increment;
}

double cov_max_abs(const Mat22 &p) {
    double worst = 0.0;
    for (int i = 0; i < kRank22 * kRank22; ++i) {
        worst = std::fmax(worst, std::fabs(p.d[i]));
    }
    return worst;
}

/* Position difference in local NED metres. */
double position_error_m(const QuadNominal &a, const QuadNominal &b) {
    const Vec3 dllh = vec3(a.pos(0, 0) - b.pos(0, 0), a.pos(1, 0) - b.pos(1, 0),
                           a.pos(2, 0) - b.pos(2, 0));
    const Vec3 dned = matvec(earthDRi(b.pos), dllh);
    return std::fmax(std::fabs(dned(0, 0)), std::fmax(std::fabs(dned(1, 0)), std::fabs(dned(2, 0))));
}

double velocity_error_mps(const QuadNominal &a, const QuadNominal &b) {
    double worst = 0.0;
    for (int i = 0; i < 3; ++i) {
        worst = std::fmax(worst, std::fabs(a.vel(i, 0) - b.vel(i, 0)));
    }
    return worst;
}

/* Attitude difference angle [rad] from the relative quaternion. */
double attitude_error_rad(const QuadNominal &a, const QuadNominal &b) {
    const double dot = a.qbn.w * b.qbn.w + a.qbn.x * b.qbn.x + a.qbn.y * b.qbn.y +
                       a.qbn.z * b.qbn.z;
    const double clamped = std::fmin(1.0, std::fabs(dot));
    return 2.0 * std::acos(clamped);
}

double bias_error(const QuadNominal &a, const QuadNominal &b) {
    double worst = 0.0;
    for (int i = 0; i < 3; ++i) {
        worst = std::fmax(worst, std::fabs(a.gyrbias(i, 0) - b.gyrbias(i, 0)));
        worst = std::fmax(worst, std::fabs(a.accbias(i, 0) - b.accbias(i, 0)));
        worst = std::fmax(worst, std::fabs(a.gyrscale(i, 0) - b.gyrscale(i, 0)));
        worst = std::fmax(worst, std::fabs(a.accscale(i, 0) - b.accscale(i, 0)));
    }
    worst = std::fmax(worst, std::fabs(a.baro_bias - b.baro_bias));
    return worst;
}

struct DeviationStats {
    double max_pos_m = 0.0;
    double max_vel_mps = 0.0;
    double max_att_rad = 0.0;
    double max_bias = 0.0;
    double max_cov_abs = 0.0;
    double max_cov_rel = 0.0; /* max|dP| / max|P_baseline|, per step */
    double final_cov_rel = 0.0;
    std::uint32_t accepted_obs = 0u;
    std::uint32_t rejected_obs = 0u;
};

/*
 * M3-COV-DEC-01: run the per-IMU baseline (N=1) and one decimated variant in
 * lockstep on identical synthetic inputs, and record the worst deviation.
 *
 * Bound derivation (recorded in the CR report): the decimated transition is
 * Phi_d = I + F(x0) H with H = N h, while the per-IMU chain is
 * prod_i (I + F(x_i) h) = I + F(x0) H + O((|F| H)^2). The leading re-grouping
 * term is therefore bounded per interval by eps_phi = (|F|max H)^2 / 2 with
 * |F|max = 12 1/s taken from the dominant f x phi coupling (|f| ~ 9.81) plus
 * margin; the resulting covariance re-grouping per interval is bounded by
 * ~2 eps_phi / (1 - eps_phi). The test asserts the measured worst deviation
 * stays inside the accumulated envelope intervals * 2*eps_phi (a conservative
 * linear bound, not a formal theorem) and reports the measured value.
 */
DeviationStats run_deviation(std::uint32_t variant_steps, std::uint32_t total_steps) {
    const QuadConfig base_cfg = make_config(1u);
    const QuadConfig variant_cfg = make_config(variant_steps);
    const QuadInitState init = make_init();
    QuadCore base;
    QuadCore variant;
    CHECK(base.initialize(base_cfg, init) == kOk);
    CHECK(variant.initialize(variant_cfg, init) == kOk);
    CHECK(variant.covarianceDecimationSteps() == variant_steps);

    Lcg rng(kSeed + variant_steps);
    DeviationStats stats;
    double base_cov_scale = 0.0;

    for (std::uint32_t step = 1u; step <= total_steps; ++step) {
        const ImuIncrement increment = synthetic_increment(step, base.nominal(), rng);
        CHECK(base.propagate(increment) == kOk);
        CHECK(variant.propagate(increment) == kOk);

        if ((step % 100u) == 0u) {
            /* Baro observation, payload generated from the baseline so both
             * cores consume identical measurements (fixed synthetic dataset). */
            const double predicted = baroPrediction(base.nominal(), base_cfg);
            BaroObs observation;
            observation.height = predicted + 0.2 * rng.uniform();
            observation.std = 0.3;
            const Status base_status = base.updateBaro(observation);
            const Status variant_status = variant.updateBaro(observation);
            CHECK(base_status == variant_status);
            if (base_status == kOk) {
                ++stats.accepted_obs;
            } else {
                ++stats.rejected_obs;
            }
        }
        if ((step % 400u) == 0u) {
            GnssPositionObs position;
            position.blh = gnssPositionPrediction(base.nominal(), base_cfg);
            position.blh(0, 0) += (0.8 * rng.uniform()) / (WGS84_RA + position.blh(2, 0));
            position.blh(1, 0) += (0.8 * rng.uniform()) / (WGS84_RA + position.blh(2, 0));
            position.std = vec3(0.5, 0.5, 1.0);
            const Status base_status = base.updateGnssPosition(position);
            const Status variant_status = variant.updateGnssPosition(position);
            CHECK(base_status == variant_status);
            GnssVelocityObs velocity;
            velocity.vel_ned = base.nominal().vel +
                               vec3(0.1 * rng.uniform(), 0.1 * rng.uniform(), 0.1 * rng.uniform());
            velocity.std = vec3(0.1, 0.1, 0.1);
            velocity.omega_ib = vec3(0.0, 0.0, 0.0);
            CHECK(base.updateGnssVelocity(velocity) == variant.updateGnssVelocity(velocity));
        }

        base_cov_scale = std::fmax(base_cov_scale, cov_max_abs(base.covariance()));
        const Mat22 &bp = base.covariance();
        const Mat22 &vp = variant.covariance();
        double step_abs = 0.0;
        for (int i = 0; i < kRank22 * kRank22; ++i) {
            step_abs = std::fmax(step_abs, std::fabs(vp.d[i] - bp.d[i]));
        }
        stats.max_cov_abs = std::fmax(stats.max_cov_abs, step_abs);
        stats.max_cov_rel = std::fmax(stats.max_cov_rel, step_abs / base_cov_scale);
        stats.max_pos_m = std::fmax(stats.max_pos_m, position_error_m(base.nominal(), variant.nominal()));
        stats.max_vel_mps =
            std::fmax(stats.max_vel_mps, velocity_error_mps(base.nominal(), variant.nominal()));
        stats.max_att_rad =
            std::fmax(stats.max_att_rad, attitude_error_rad(base.nominal(), variant.nominal()));
        stats.max_bias = std::fmax(stats.max_bias, bias_error(base.nominal(), variant.nominal()));
    }
    stats.final_cov_rel = stats.max_cov_abs / base_cov_scale;
    return stats;
}

/* First-order per-interval covariance re-grouping envelope (see run_deviation). */
double covariance_envelope(std::uint32_t variant_steps, std::uint32_t total_steps) {
    constexpr double kFmax = 12.0; /* 1/s, dominant f x phi coupling plus margin */
    const double h = static_cast<double>(variant_steps) * kDt;
    const double eps_phi = 0.5 * (kFmax * h) * (kFmax * h);
    const double per_interval = 2.0 * eps_phi / (1.0 - eps_phi);
    return per_interval * static_cast<double>(total_steps / variant_steps);
}

void test_cov_dec_01_deviation_bounds() {
    constexpr std::uint32_t kTotalSteps = 4000u; /* 4 s at 1 kHz */
    std::printf("M3-COV-DEC-01 seed=0x%08X steps=%u dt=%.3f s\n", kSeed, kTotalSteps, kDt);
    for (std::uint32_t n : {5u, 10u}) {
        const DeviationStats stats = run_deviation(n, kTotalSteps);
        const double envelope = covariance_envelope(n, kTotalSteps);
        std::printf("  N=%2u max|dpos|=%.3e m max|dvel|=%.3e m/s max|datt|=%.3e rad "
                    "max|dbias|=%.3e max|dP|=%.3e cov_rel=%.3e "
                    "(linear envelope %.3e, ratio %.2e) accepted=%u rejected=%u\n",
                    n, stats.max_pos_m, stats.max_vel_mps, stats.max_att_rad, stats.max_bias,
                    stats.max_cov_abs, stats.max_cov_rel, envelope,
                    envelope / stats.max_cov_rel, stats.accepted_obs, stats.rejected_obs);
        /* Conservative worst-case linear accumulation of the per-interval
         * first-order re-grouping term. This is an engineering envelope, not a
         * formal theorem; the measured deviation is orders of magnitude below
         * it because the F² terms are sparse (see the CR report). */
        CHECK_LE(stats.max_cov_rel, envelope);
        /* Navigation-level acceptance for this synthetic 4 s scenario. */
        CHECK_LE(stats.max_cov_rel, 1.0e-3);
        CHECK_LE(stats.max_pos_m, 0.5);
        CHECK_LE(stats.max_vel_mps, 0.05);
        CHECK_LE(stats.max_att_rad, 1.0e-3);
        CHECK_LE(stats.max_cov_abs, 5.0e-3);
    }

    /* A larger interval must not be accepted by the core configuration. */
    QuadCore rejected;
    CHECK(rejected.initialize(make_config(kMaxCovarianceDecimationSteps + 1u), make_init()) ==
          kErrArgument);
}

/*
 * M3-COV-DEC-02: active vs shadow replay consistency for N = 1/5/10.
 *
 * The 32-byte IMU ring stores six floats (spec 07 §6.4), so bit-identical replay
 * is not possible by construction; the residual is the float quantization of
 * the increments. With the checkpoint confined to a covariance boundary the
 * decimation grouping is identical, so this residual is ~1e-9..1e-12 instead of
 * the 1e-4 grouping error. The bound below is derived from the float ulp of the
 * stored increments amplified by the replay window: dtheta ulp ~ 2^-24 * |w| *
 * dt, dvel ulp ~ 2^-24 * |f| * dt; over W steps the worst covariance perturbation
 * is < 1e-9 for W <= 256 (measured ~3e-9 on test_replay for W=20).
 */
void test_cov_dec_02_active_shadow_consistency() {
    std::printf("M3-COV-DEC-02 active/shadow replay consistency\n");
    for (std::uint32_t n : {1u, 5u, 10u}) {
        const QuadConfig config = make_config(n);
        const QuadInitState init = make_init();
        QuadCore active;
        CHECK(active.initialize(config, init) == kOk);
        InsHistory history;
        constexpr std::uint32_t kSteps = 120u; /* multiple of 1/5/10 */
        constexpr std::uint32_t kCheckpointStep = 60u;
        std::uint32_t checkpoint_index = 0u;
        std::uint32_t accepted = 0u;

        Lcg rng(kSeed + 100u + n);
        for (std::uint32_t step = 1u; step <= kSteps; ++step) {
            const ImuIncrement increment = synthetic_increment(step, active.nominal(), rng);
            CHECK(active.propagate(increment) == kOk);
            CHECK(history.pushImu(static_cast<std::uint64_t>(step) * 1000u, increment, step));

            if ((step % 20u) == 0u) {
                /* Baro record in the journal; the active core consumes the same
                 * observation so the replay sees the identical chain. */
                const double predicted = baroPrediction(active.nominal(), config);
                ObservationRecord record;
                std::memset(&record, 0, sizeof(record));
                record.id.boot_id = 0xB00B00ULL;
                record.id.source_id = 12u;
                record.id.source_sequence = step;
                record.id.kind = ObservationKind::kBaroHeight;
                record.sample_time_us = static_cast<std::uint64_t>(step) * 1000u;
                record.policy_epoch = 1u;
                record.noise_profile = 1u;
                record.calibration_version = 1u;
                record.a[0] = predicted + 0.1 * rng.uniform();
                record.b[0] = 0.3;
                CHECK(history.acceptObservation(record, (std::uint64_t)step * 1000u + 300u, 1u, 0u) ==
                      AcceptStatus::kAccepted);
                BaroObs observation;
                observation.height = record.a[0];
                observation.std = record.b[0];
                CHECK(active.updateBaro(observation) == kOk);
                ++accepted;
            }

            if (step == kCheckpointStep) {
                CHECK(active.checkpointAllowed());
                QuadCheckpoint checkpoint;
                CHECK(active.saveCheckpoint(&checkpoint, 1u, 0u, 1u,
                                            (std::uint64_t)step * 1000u, step) == kOk);
                CHECK(history.pushCheckpoint(checkpoint));
                CHECK(history.findCheckpoint((std::uint64_t)step * 1000u, &checkpoint_index));
            }
        }
        CHECK(accepted >= 5u);

        QuadCore shadow;
        CHECK(shadow.initialize(config, init) == kOk);
        ReplayEngine engine;
        ReplayCandidate candidate;
        CHECK(engine.replay(history, checkpoint_index, (std::uint64_t)kSteps * 1000u, kSteps, 1u,
                            shadow, &candidate) == kOk);
        CHECK(candidate.target_imu_sequence == kSteps);
        CHECK(candidate.applied_observations == accepted - (kCheckpointStep / 20u));
        CHECK(shadow.covariancePropagationCount() ==
              (kSteps - kCheckpointStep) / n);

        const double state_diff = std::fmax(
            position_error_m(active.nominal(), shadow.nominal()),
            std::fmax(velocity_error_mps(active.nominal(), shadow.nominal()),
                      attitude_error_rad(active.nominal(), shadow.nominal())));
        const Mat22 &ap = active.covariance();
        const Mat22 &sp = shadow.covariance();
        double cov_diff = 0.0;
        for (int i = 0; i < kRank22 * kRank22; ++i) {
            cov_diff = std::fmax(cov_diff, std::fabs(ap.d[i] - sp.d[i]));
        }
        std::printf("  N=%2u replay |dstate|=%.3e |dP|max=%.3e applied=%u shadow_cov_prop=%u\n",
                    n, state_diff, cov_diff, candidate.applied_observations,
                    shadow.covariancePropagationCount());
        CHECK_LE(state_diff, 1.0e-6);
        CHECK_LE(cov_diff, 1.0e-7);

        /* Commit into a fresh core reproduces the shadow bit-for-bit. */
        QuadCore committed;
        CHECK(committed.initialize(config, init) == kOk);
        CHECK(engine.commit(committed, candidate, 1u, kSteps) == kOk);
        double commit_diff = 0.0;
        const Mat22 &cp = committed.covariance();
        for (int i = 0; i < kRank22 * kRank22; ++i) {
            commit_diff = std::fmax(commit_diff, std::fabs(cp.d[i] - sp.d[i]));
        }
        CHECK(commit_diff == 0.0);

        /* A target that is not a covariance boundary must fail closed. */
        if (n > 1u) {
            QuadCore bad_shadow;
            CHECK(bad_shadow.initialize(config, init) == kOk);
            ReplayEngine bad_engine;
            ReplayCandidate bad_candidate;
            const std::uint32_t bad_target = kCheckpointStep + (n / 2u);
            CHECK(bad_engine.replay(history, checkpoint_index,
                                    (std::uint64_t)bad_target * 1000u, bad_target, 1u,
                                    bad_shadow, &bad_candidate) == kErrTimeDiscontinuity);
        }
    }
}

/*
 * M3-COV-DEC-03: symmetry / positive definiteness / NIS and grouping stability
 * for the CR default N=10 over a long Host run.
 */
void test_cov_dec_03_stability() {
    constexpr std::uint32_t kSteps = 20000u; /* 20 s at 1 kHz */
    const QuadConfig config = make_config(kCovarianceDecimationSteps);
    const QuadInitState init = make_init();
    QuadCore core;
    CHECK(core.initialize(config, init) == kOk);
    std::printf("M3-COV-DEC-03 N=%u long run steps=%u\n", kCovarianceDecimationSteps, kSteps);

    Lcg rng(kSeed + 7u);
    double max_asym = 0.0;
    double min_diag = 1.0e300;
    std::uint32_t nis_rejected = 0u;
    std::uint32_t accepted = 0u;
    for (std::uint32_t step = 1u; step <= kSteps; ++step) {
        CHECK(core.propagate(synthetic_increment(step, core.nominal(), rng)) == kOk);

        if ((step % 200u) == 0u) {
            const double predicted = baroPrediction(core.nominal(), config);
            BaroObs observation;
            observation.height = predicted + 0.3 * rng.uniform();
            observation.std = 0.3;
            const Status status = core.updateBaro(observation);
            if (status == kOk) {
                ++accepted;
            } else {
                CHECK(status == kErrNisRejected);
                ++nis_rejected;
            }
        }
        if ((step % 1000u) == 0u) {
            GnssPositionObs position;
            position.blh = gnssPositionPrediction(core.nominal(), config);
            position.std = vec3(0.5, 0.5, 1.0);
            if (step == 5000u) {
                /* One displaced fix must be NIS-rejected, never fused. */
                position.blh(0, 0) += 40.0 / (WGS84_RA + position.blh(2, 0));
                CHECK(core.updateGnssPosition(position) == kErrNisRejected);
                ++nis_rejected;
            } else {
                const Status status = core.updateGnssPosition(position);
                if (status == kOk) {
                    ++accepted;
                } else {
                    CHECK(status == kErrNisRejected);
                    ++nis_rejected;
                }
            }
        }

        const Mat22 &p = core.covariance();
        for (int r = 0; r < kRank22; ++r) {
            min_diag = std::fmin(min_diag, p(r, r));
            for (int c = r + 1; c < kRank22; ++c) {
                max_asym = std::fmax(max_asym, std::fabs(p(r, c) - p(c, r)));
            }
        }
        for (int i = 0; i < kRank22; ++i) {
            CHECK(std::isfinite(p(i, i)));
            CHECK(p(i, i) > 0.0);
        }
    }
    CHECK(core.covariancePropagationCount() == kSteps / kCovarianceDecimationSteps);
    CHECK(core.atCovarianceBoundary());
    CHECK_LE(max_asym, 1.0e-12);
    CHECK(min_diag > 0.0);
    CHECK(accepted >= kSteps / 200u);
    std::printf("  accepted=%u nis_rejected=%u max_asym=%.3e min_diag=%.3e "
                "cov_propagations=%u\n",
                accepted, nis_rejected, max_asym, min_diag,
                core.covariancePropagationCount());
    CHECK(nis_rejected <= 2u);

    /* Positive definiteness check on the full covariance via the core helper. */
    double upper[kCovarianceUpperCount];
    int index = 0;
    const Mat22 &p = core.covariance();
    for (int row = 0; row < kRank22; ++row) {
        for (int col = row; col < kRank22; ++col) {
            upper[index++] = p(row, col);
        }
    }
    QuadCore validator;
    CHECK(validator.initialize(config, init) == kOk);
    CHECK(validator.validateInitialCovariance(upper));
}

/* M3-COV-DEC-04 placeholder (target measured): the CR cost accounting on the
 * Host can only prove the grouping and the relative cost, not the H723 WCET. */
void test_cost_accounting_note() {
    constexpr std::uint32_t kSteps = 1000u;
    const QuadConfig config = make_config(kCovarianceDecimationSteps);
    const QuadInitState init = make_init();
    QuadCore core;
    CHECK(core.initialize(config, init) == kOk);
    Lcg rng(kSeed + 99u);
    for (std::uint32_t step = 1u; step <= kSteps; ++step) {
        CHECK(core.propagate(synthetic_increment(step, core.nominal(), rng)) == kOk);
    }
    std::printf("N=%u cost grouping: %u increments -> %u covariance propagations "
                "(expected %u). Host wall clock is NOT H723 WCET (M3-COV-DEC-04).\n",
                core.covarianceDecimationSteps(), kSteps, core.covariancePropagationCount(),
                kSteps / kCovarianceDecimationSteps);
    CHECK(core.covariancePropagationCount() == kSteps / kCovarianceDecimationSteps);
}

} // namespace

int main() {
    std::printf("M3 covariance decimation validation (Host)\n");
    test_cov_dec_01_deviation_bounds();
    test_cov_dec_02_active_shadow_consistency();
    test_cov_dec_03_stability();
    test_cost_accounting_note();
    std::printf("test_cov_decimation: %d checks, %d failures\n", g_checks, g_failures);
    return (g_failures == 0) ? 0 : 1;
}
