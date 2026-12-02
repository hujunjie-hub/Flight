/*
 * KF-GINS_QUAD trimmed 22-state core.
 *
 * The propagation and GNSS-position mathematics are a fixed-dimension port of
 * the locked upstream files:
 *   src/kf-gins/gi_engine.cpp  (insPropagation / EKFPredict / EKFUpdate /
 *                               gnssUpdate / stateFeedback)
 *   src/kf-gins/insmech.cpp    (insMech / velUpdate / posUpdate / attUpdate)
 * commit 8291a93e49de513fe9d21f819500d39082ded611 (GPL-3.0).
 *
 * Controlled modifications (full list in ../../MODIFICATIONS.md):
 *   - 21 -> 22 error states, 18 -> 19 process-noise inputs (baro bias);
 *   - Eigen dynamic matrices replaced by fixed-size storage, no heap;
 *   - S.inverse() replaced by Cholesky based SPD solves;
 *   - std::exit()/console output replaced by status codes and counters;
 *   - GNSS velocity and barometer observations added (project extension);
 *   - NIS gating added around every observation.
 */

#ifndef KFGINS_QUAD_CORE_HPP
#define KFGINS_QUAD_CORE_HPP

#include "quad_math.hpp"
#include "quad_types.hpp"

namespace kfg {

constexpr std::size_t kCovarianceUpperCount = kRank22 * (kRank22 + 1) / 2;
constexpr std::size_t covarianceUpperDiagonalIndex(std::size_t row) {
    return row * (2 * kRank22 + 1 - row) / 2;
}

/*
 * 2304-byte checkpoint on the delta_x = 0 boundary (spec 05 §5.2, spec 07 §4).
 *
 * Layout: 32 B header + 7 doubles of the previous compensated IMU increment
 * (the coning/sculling "previous value") + 23 doubles of nominal state
 * (euler is recomputed from the quaternion) + the 253 doubles of the upper
 * triangle of P.  reserved[0]/[1] store GNSS position/velocity NIS reject
 * streaks; reserved[2..7] remain zero. Total remains 2304 B.
 *
 * The checkpoint is a byte-stable POD so a replay candidate can be copied and
 * compared without touching the active filter.
 */
struct QuadCheckpoint {
    std::uint32_t magic;
    std::uint16_t version;
    std::uint16_t flags;
    std::uint32_t fusion_revision;
    std::uint32_t imu_sequence;
    std::uint32_t origin_id;
    std::uint32_t state_epoch;
    std::uint64_t sample_time_us;

    double previous_dt;
    double previous_dtheta[3];
    double previous_dvel[3];

    double nominal[23];          /* pos3 vel3 quat4 bg3 ba3 sg3 sa3 bh1 */
    double covariance_upper[kCovarianceUpperCount]; /* row-major upper triangle */
    std::uint8_t reserved[8];
};

constexpr std::uint32_t kQuadCheckpointMagic = 0x4B464743u; /* "KFGC" */
constexpr std::uint16_t kQuadCheckpointVersion = 2u;
constexpr std::size_t kQuadCheckpointBytes = 2304u;

static_assert(sizeof(QuadCheckpoint) == kQuadCheckpointBytes,
              "checkpoint must fit the fixed 2304-byte slot");

/*
 * Covariance decimation (CR approved for the H723 bench bring-up).
 *
 * The H723 Cortex-M7 double-precision FPU measures ~4-5 cycles/operation, so a
 * full 22x22 covariance propagation costs >300 us and cannot meet the M3 P9
 * replay budget at the 1 kHz IMU rate. The nominal state still propagates on
 * every IMU increment; the covariance transition and process noise are
 * aggregated over `config.covariance_decimation_steps` increments and evaluated
 * once per interval at the interval start state.
 *
 * A checkpoint is a delta_x = 0 feedback boundary AND a covariance boundary:
 * saveCheckpoint() refuses a mid-interval snapshot. This is what makes shadow
 * replay exact up to IMU-slot float quantization: the restored core starts with
 * an empty accumulator, and the replayed increments are grouped from the same
 * interval start state as the active filter used, so no accumulation phase has
 * to be serialized. kCovarianceDecimationSteps / kMaxCovarianceDecimationSteps
 * are defined in quad_types.hpp next to QuadConfig.
 */

/*
 * Interval-start state subset used by buildPhi()/propagateCovariance(). Only
 * these fields are read, so the accumulator does not need a full QuadNominal
 * (keeps QuadCore inside the 14 KiB active arena of spec 07 §4).
 */
struct CovarianceIntervalStart {
    Vec3 pos; /* geodetic LLH at the interval start */
    Vec3 vel; /* NED velocity at the interval start */
    Mat3 cbn; /* body FRD -> nav NED at the interval start */
};

/* Interval accumulator for the decimated covariance propagation. */
struct CovarianceAccumulator {
    CovarianceIntervalStart start{}; /* interval start, needed by Phi/Q */
    ImuIncrement sum{};              /* aggregated compensated IMU increment */
    std::uint32_t steps = 0u;
};

class QuadCore {
public:
    QuadCore();

    /*
     * Validates the configuration and builds the 22x22 initial covariance from
     * the one-sigma inputs.  Must be called once before any propagation.
     */
    Status initialize(const QuadConfig &config, const QuadInitState &init);

    /*
     * One INS propagation step over one IMU increment.  The increment is
     * compensated with the current bias/scale estimates exactly like the
     * upstream GIEngine::insPropagation() does for 'imucur'.  The nominal state
     * advances every call; the covariance advances only on a decimation
     * boundary (see kCovarianceDecimationSteps).
     */
    /* Shadow replay can defer the Euler projection until nominal() or a heading update. */
    Status propagate(const ImuIncrement &increment, bool materialize_euler = true);

    /* True when the covariance accumulator is empty, i.e. the current state is
     * a legal checkpoint / replay-commit boundary. */
    bool atCovarianceBoundary() const { return covariance_accumulator_.steps == 0u; }
    /* Steps accumulated since the last covariance boundary (0 at a boundary).
     * The serialized owner uses it to target the latest completed boundary
     * instead of the newest IMU (spec 05 §5.3 step 4). */
    std::uint32_t covarianceSteps() const { return covariance_accumulator_.steps; }

    /* True when a checkpoint can be saved at the current state. */
    bool checkpointAllowed() const { return atCovarianceBoundary(); }

    /* Decimation interval in IMU increments (1 = per-IMU baseline). */
    std::uint8_t covarianceDecimationSteps() const { return decimation_steps_; }
    /* Increments aggregated into the pending covariance interval (0 at a
     * boundary). Exposed so the CR validation test can prove the grouping. */
    std::uint8_t covariancePhase() const {
        return static_cast<std::uint8_t>(covariance_accumulator_.steps);
    }
    /* Number of completed 22x22 covariance propagations, for cost accounting. */
    std::uint32_t covariancePropagationCount() const { return covariance_propagations_; }

    /*
     * GNSS antenna position update (upstream gnssUpdate plus NIS gate).
     * 'obs.blh' is the antenna phase-centre geodetic position; the IMU to
     * antenna lever arm of the configuration is applied internally.
     */
    Status updateGnssPosition(const GnssPositionObs &obs);

    /*
     * GNSS antenna velocity update.  The observation model includes the lever
     * arm rotation term and the navigation-frame rotation term of spec 05
     * §3.2; 'obs.omega_ib' is the raw, time-aligned body angular rate at the
     * measurement epoch. The model compensates the bias and scale once.
     */
    Status updateGnssVelocity(const GnssVelocityObs &obs);

    /*
     * Barometer relative height update.  'obs.height' is the caller-computed
     * relative pressure height h_baro - h_baro0; the local origin ellipsoid
     * height is configured through QuadConfig::baro_origin_height_m.
     */
    Status updateBaro(const BaroObs &obs);
    Status updateHeading(double heading_rad, double variance_rad2);

    const QuadNominal &nominal() const;
    const Mat22 &covariance() const { return covariance_; }
    const QuadConfig &config() const { return config_; }
    const QuadDiagnostics &diagnostics() const { return diagnostics_; }
    std::uint8_t gnssPositionNisRejectStreak() const { return gnss_position_nis_reject_streak_; }
    std::uint8_t gnssVelocityNisRejectStreak() const { return gnss_velocity_nis_reject_streak_; }
    bool initialized() const { return initialized_; }

    /* Copies the full covariance into 'out' (row-major 22x22). */
    void copyCovariance(double *out) const;

    /* Uses the core's existing scratch and leaves the current covariance intact. */
    bool validateInitialCovariance(const double (&upper)[kCovarianceUpperCount]);
    /* Requires a validated positive-definite upper triangle. The floor may only raise yaw variance. */
    Status setInitialCovariance(const double (&upper)[kCovarianceUpperCount],
                                double heading_variance_floor);

    /* Test/diagnostic helper: overwrite the covariance (does not reinitialise). */
    Status setCovarianceForTest(const Mat22 &cov);

    /*
     * Checkpoint on the current delta_x = 0 feedback AND covariance boundary
     * (spec 05 §5.2).  A mid-interval call is refused with kErrArgument: the
     * accumulator phase and the interval-start state are what make the
     * decimated covariance sequence reproducible, and neither is serialized, so
     * a mid-interval snapshot could not be replayed consistently.  The metadata
     * owned by M3 is passed through so the checkpoint is self-describing for
     * replay (fusion revision, origin/state epoch, IMU boundary and sequence).
     */
    Status saveCheckpoint(QuadCheckpoint *out, std::uint32_t fusion_revision, std::uint32_t origin_id,
                          std::uint32_t state_epoch, std::uint64_t sample_time_us,
                          std::uint32_t imu_sequence) const;

    /* Restores a checkpoint into this core; the error state is reset to zero
     * because checkpoints only exist on a feedback boundary, and the covariance
     * accumulator is empty because checkpoints only exist on a covariance
     * boundary. */
    Status restoreCheckpoint(const QuadCheckpoint &in);

private:
    enum UpdateKind { kUpdateGnssPosition = 0, kUpdateGnssVelocity = 1, kUpdateBaro = 2, kUpdateHeading = 3 };

    struct Workspace {
        Mat22 phi;     /* state transition, then reused as K*H*P during updates */
        Mat22 scratch; /* temporary product / covariance backup */
        /*
         * P H^T (22x3) and H P (3x22) are 66 doubles each and are never live at
         * the same time inside applyUpdate(): P H^T is consumed into ks before
         * H P is formed, and the buffer is reused for K*S afterwards. Sharing
         * the storage keeps the core within the 14 KiB arena (spec 07 §4)
         * without any dynamic allocation.
         */
        union GainBuffer {
            Mat22x3 k;  /* P H^T, then K*S in the KSK^T product */
            Mat3x22 hp; /* H P in the KHP product */
        } gain;
        Mat22x3 ks;    /* K*S */
        Mat3 s;        /* innovation covariance */
        Mat3 l;        /* Cholesky factor of s */
    };

    Status propagateCovariance(const CovarianceIntervalStart &pre, const ImuIncrement &compensated);
    void buildPhi(const CovarianceIntervalStart &pre, const ImuIncrement &compensated);
    Status applyUpdate(int m, const double *dz, const double *h, const double *r_noise, int dof,
                       UpdateKind kind);
    /*
     * Split horizontal/vertical NIS gate for the 3-DOF GNSS updates. The full
     * 3-DOF innovation covariance is formed once, the pure splitNis3() helper
     * decides each component group, and the update is then applied with the
     * accepted components only (full 3-DOF, horizontal 2-DOF, or a
     * conservative whole-record rejection). Falls back to the single 3-DOF
     * gate when the split decision is unavailable.
     */
    Status applyUpdateSplit(int m, const double *dz, const double *h, const double *r_noise,
                            UpdateKind kind);
    /* S = H P H^T + R (padded to 3x3) and its Cholesky factor in workspace_. */
    Status formInnovationCovariance(int m, const double *h, const double *r_noise);
    /* NIS of the first 'm' innovation components against workspace_.s. */
    double innovationNis(int m, const double *dz) const;
    /* Apply the accepted update: K, Joseph covariance update, feedback. */
    Status applyAcceptedUpdate(int m, const double *dz, const double *h, UpdateKind kind);

    QuadConfig config_;
    mutable QuadNominal nominal_;
    Mat22 covariance_;
    Vec22 dx_;
    ImuIncrement previous_increment_; /* compensated, upstream 'imupre_' */
    bool has_previous_increment_;
    bool initialized_;
    mutable bool euler_dirty_ = false;
    QuadDiagnostics diagnostics_;
    std::uint8_t gnss_position_nis_reject_streak_ = 0u;
    std::uint8_t gnss_velocity_nis_reject_streak_ = 0u;
    std::uint8_t decimation_steps_ = static_cast<std::uint8_t>(kCovarianceDecimationSteps);
    std::uint32_t covariance_propagations_ = 0u;
    CovarianceAccumulator covariance_accumulator_;
    Workspace workspace_;
};

/*
 * Fixed-memory budget (spec 07 §4): one QuadCore (nominal state + P + the
 * numeric scratch workspace) must fit the 14,104 B per-instance core budget of
 * the M3 active/shadow estimator arenas. The ARM compile check in
 * tests/navigation/run_host_tests.ps1 compiles this header for Cortex-M7, so
 * the budget is enforced on the target ABI too, not only on the Host.
 */
constexpr std::size_t kQuadCoreBudgetBytes = 14104u;
static_assert(sizeof(QuadCore) <= kQuadCoreBudgetBytes,
              "QuadCore exceeds the spec 07 §4 M3 core arena budget");

} // namespace kfg

#endif // KFGINS_QUAD_CORE_HPP
