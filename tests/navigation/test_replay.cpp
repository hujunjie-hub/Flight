/*
 * M3 history / journal / shadow replay tests.
 *
 * Verifies the properties of spec 05 §5.2-§5.3 that can be checked on the
 * Host: deterministic ordering, de-duplication, acceptance boundary, journal
 * capacity, checkpoint selection, replay equivalence with the forward run and
 * the atomic-commit guards.
 */

#include <cmath>
#include <cstdio>
#include <cstring>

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

#define CHECK_NEAR(value, reference, tolerance)                                                    \
    do {                                                                                           \
        ++g_checks;                                                                                \
        const double v_ = (value);                                                                 \
        const double r_ = (reference);                                                             \
        if (!(std::fabs(v_ - r_) <= (tolerance))) {                                                \
            ++g_failures;                                                                          \
            std::printf("FAIL %s:%d: %s = %.12g, expected %.12g (tol %.3g)\n", __FILE__, __LINE__, \
                        #value, v_, r_, (tolerance));                                              \
        }                                                                                          \
    } while (0)

namespace {

QuadConfig make_config() {
    QuadConfig cfg;
    /* These replay/bridge fixtures use 10 ms cadence timestamps; pin the
     * decimation interval so the fixtures stay valid regardless of the
     * production default. test_cov_decimation covers the default N and the
     * full configurable range. */
    cfg.covariance_decimation_steps = 10;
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
    return cfg;
}

QuadInitState make_init() {
    QuadInitState init;
    init.nominal.pos = vec3(30.5 * kD2R, 114.3 * kD2R, 35.0);
    init.nominal.vel = vec3(0.0, 0.0, 0.0);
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

ImuIncrement static_increment(const QuadNominal &nominal, double dt) {
    const Vec3 f_nav = vec3(0.0, 0.0, -gravity(nominal.pos));
    const Vec3 f_body = matvecTransposed(nominal.cbn, f_nav);
    ImuIncrement increment;
    increment.dt = dt;
    for (int i = 0; i < 3; ++i) {
        increment.dtheta(i, 0) = nominal.gyrbias(i, 0) * (1.0 + nominal.gyrscale(i, 0)) * dt;
        increment.dvel(i, 0) = (f_body(i, 0) + nominal.accbias(i, 0)) *
                               (1.0 + nominal.accscale(i, 0)) * dt;
    }
    return increment;
}

ObservationRecord baro_record(std::uint64_t time_us, std::uint32_t sequence, double height) {
    ObservationRecord record;
    std::memset(&record, 0, sizeof(record));
    record.id.boot_id = 0xB00B00ULL;
    record.id.source_id = 12u;
    record.id.source_sequence = sequence;
    record.id.kind = ObservationKind::kBaroHeight;
    record.sample_time_us = time_us;
    record.policy_epoch = 1u;
    record.noise_profile = 1u;
    record.calibration_version = 1u;
    record.mapping_epoch = 0u;
    record.a[0] = height;
    record.b[0] = 0.3;
    return record;
}

ObservationRecord gnss_position_record(std::uint64_t time_us, std::uint32_t sequence,
                                       const Vec3 &blh) {
    ObservationRecord record;
    std::memset(&record, 0, sizeof(record));
    record.id.boot_id = 0xB00B00ULL;
    record.id.source_id = 11u;
    record.id.source_sequence = sequence;
    record.id.kind = ObservationKind::kGnssPosition;
    record.sample_time_us = time_us;
    record.policy_epoch = 1u;
    record.noise_profile = 1u;
    record.calibration_version = 1u;
    record.mapping_epoch = 7u;
    record.a[0] = blh(0, 0);
    record.a[1] = blh(1, 0);
    record.a[2] = blh(2, 0);
    record.b[0] = 0.5;
    record.b[1] = 0.5;
    record.b[2] = 1.0;
    return record;
}

void apply_to_active(QuadCore &core, const ObservationRecord &record, bool &applied) {
    kfg::Status status = kfg::kErrArgument;
    if (record.id.kind == ObservationKind::kBaroHeight) {
        BaroObs observation;
        observation.height = record.a[0];
        observation.std = record.b[0];
        status = core.updateBaro(observation);
    } else if (record.id.kind == ObservationKind::kGnssPosition) {
        GnssPositionObs observation;
        observation.blh = vec3(record.a[0], record.a[1], record.a[2]);
        observation.std = vec3(record.b[0], record.b[1], record.b[2]);
        status = core.updateGnssPosition(observation);
    }
    applied = (status == kfg::kOk);
}

struct ForwardResult {
    QuadCore core;
    InsHistory history;
    std::uint32_t last_sequence;
    std::uint64_t last_time_us;
};

void run_forward(ForwardResult &result) {
    const QuadConfig config = make_config();
    const QuadInitState init = make_init();
    CHECK(result.core.initialize(config, init) == kOk);

    const double dt = 0.001;
    /* CR covariance decimation: a checkpoint may only be saved on a covariance
     * boundary (saveCheckpoint refuses mid-interval snapshots), so the history
     * cadence is the decimation interval, not an arbitrary sample count. */
    const std::uint32_t checkpoints_every = kCovarianceDecimationSteps;

    for (std::uint32_t step = 1u; step <= 40u; ++step) {
        const std::uint64_t time_us = static_cast<std::uint64_t>(step) * 1000u;
        const ImuIncrement increment = static_increment(result.core.nominal(), dt);
        CHECK(result.core.propagate(increment) == kOk);
        CHECK(result.history.pushImu(time_us, increment, step));

        bool has_observation = false;
        ObservationRecord record;
        if ((step == 10u) || (step == 20u) || (step == 30u)) {
            record = baro_record(time_us, step, 0.6);
            has_observation = true;
        } else if (step == 24u) {
            const Vec3 ant = gnssPositionPrediction(result.core.nominal(), config);
            record = gnss_position_record(time_us, step, ant);
            has_observation = true;
        }

        if (has_observation) {
            CHECK(result.history.acceptObservation(record, time_us + 500u, 1u, 7u) ==
                  AcceptStatus::kAccepted);
            bool applied = false;
            apply_to_active(result.core, record, applied);
            CHECK(applied);
        }

        if ((step % checkpoints_every) == 0u) {
            CHECK(result.core.checkpointAllowed());
            QuadCheckpoint checkpoint;
            CHECK(result.core.saveCheckpoint(&checkpoint, 1u, 0u, 1u, time_us, step) == kOk);
            CHECK(result.history.pushCheckpoint(checkpoint));
        }
        result.last_sequence = step;
        result.last_time_us = time_us;
    }
}

double max_state_diff(const QuadCore &lhs, const QuadCore &rhs) {
    double worst = 0.0;
    const QuadNominal &a = lhs.nominal();
    const QuadNominal &b = rhs.nominal();
    for (int i = 0; i < 3; ++i) {
        worst = std::fmax(worst, std::fabs(a.pos(i, 0) - b.pos(i, 0)));
        worst = std::fmax(worst, std::fabs(a.vel(i, 0) - b.vel(i, 0)));
        worst = std::fmax(worst, std::fabs(a.gyrbias(i, 0) - b.gyrbias(i, 0)));
        worst = std::fmax(worst, std::fabs(a.accbias(i, 0) - b.accbias(i, 0)));
    }
    worst = std::fmax(worst, std::fabs(a.baro_bias - b.baro_bias));
    for (int r = 0; r < kRank22; ++r) {
        for (int c = 0; c < kRank22; ++c) {
            worst = std::fmax(worst, std::fabs(lhs.covariance()(r, c) - rhs.covariance()(r, c)));
        }
    }
    return worst;
}

void test_replay_equivalence() {
    ForwardResult forward;
    run_forward(forward);

    std::uint32_t checkpoint_index = 0u;
    /* Checkpoints only exist on CR covariance boundaries (10 ms here), so the
     * newest usable checkpoint for the 24 ms query is the 20 ms boundary. */
    CHECK(forward.history.findCheckpoint(24000u, &checkpoint_index));
    CHECK(forward.history.checkpoint(checkpoint_index).sample_time_us == 20000u);
    CHECK((forward.history.checkpoint(checkpoint_index).imu_sequence % kCovarianceDecimationSteps) == 0u);

    /* The shadow must carry the same configuration; the checkpoint only holds
     * state, not noise/lever/gate settings. */
    QuadCore shadow;
    CHECK(shadow.initialize(make_config(), make_init()) == kOk);
    CHECK(shadow.atCovarianceBoundary());
    ReplayEngine engine;
    ReplayCandidate candidate;
    CHECK(engine.replay(forward.history, checkpoint_index, forward.last_time_us,
                        forward.last_sequence, 1u, shadow, &candidate) == kOk);
    CHECK(candidate.target_imu_sequence == forward.last_sequence);
    /* The GNSS position at 24 ms and the baro at 30 ms are after the 20 ms
     * checkpoint; the baro at 10/20 ms is already inside the checkpoint. */
    CHECK(candidate.applied_observations == 2u);

    /* The 32-byte IMU slot stores six floats (spec 07 §6.4), so replaying the
     * stored increments is not bit-identical to the forward run that used
     * doubles; the difference is bounded by the float quantization of the
     * increments and stays far below any navigation-relevant threshold. With
     * the checkpoint confined to a covariance boundary the decimation grouping
     * is identical, so only the float quantization remains (no phase error). */
    const double diff = max_state_diff(forward.core, shadow);
    std::printf("replay equivalence: max |active - shadow| = %.3e (float IMU slot)\n", diff);
    CHECK_NEAR(diff, 0.0, 1.0e-7);

    /* Pausing after every numerical operation reproduces the synchronous
     * shadow, while leaving the active trajectory untouched. */
    QuadCore sliced;
    CHECK(sliced.initialize(make_config(), make_init()) == kOk);
    ReplayCursor cursor;
    ReplayCandidate sliced_candidate{};
    CHECK(cursor.begin(forward.history,checkpoint_index,1u,sliced)==kOk);
    bool done=false;
    unsigned operations=0;
    while(!done && operations++<100)
        CHECK(cursor.step(forward.history,forward.last_time_us,forward.last_sequence,
                          sliced,&sliced_candidate,&done)==kOk);
    CHECK(done);
    CHECK(operations>1);
    CHECK_NEAR(max_state_diff(sliced,shadow),0.0,1e-12);
    CHECK(sliced_candidate.applied_observations==candidate.applied_observations);
    CHECK(sliced_candidate.target_imu_sequence==candidate.target_imu_sequence);
    /* An isolated source probe is not inserted into the active journal and
     * cannot be accidentally committed as a navigation correction. */
    ObservationRecord probe=baro_record(31000u,999u,1000.0);
    QuadCore isolated;
    CHECK(isolated.initialize(make_config(),make_init())==kOk);
    ReplayCursor probe_cursor;
    ReplayCandidate probe_candidate{};
    CHECK(probe_cursor.begin(forward.history,checkpoint_index,1u,isolated,&probe,1,forward.last_time_us)==kOk);
    done=false;operations=0;
    while(!done && operations++<100)
      CHECK(probe_cursor.step(forward.history,forward.last_time_us,forward.last_sequence,
                             isolated,&probe_candidate,&done)==kOk);
    CHECK(done && probe_candidate.shadow_only);
    CHECK(!probe_candidate.latest_evaluation[2].accepted);
    CHECK(engine.commit(forward.core,probe_candidate,1u,forward.last_sequence)==kErrArgument);
    CHECK_NEAR(max_state_diff(forward.core,shadow),0.0,1.0e-7);

    /* Committing the candidate at the last boundary reproduces the same state. */
    QuadCore committed;
    CHECK(committed.initialize(make_config(), make_init()) == kOk);
    CHECK(engine.commit(committed, candidate, 1u, forward.last_sequence) == kOk);
    CHECK_NEAR(max_state_diff(forward.core, committed), 0.0, 1.0e-7);

    /* Stale revision is refused. A candidate that targets a completed boundary
     * BEHIND the newest IMU is accepted: spec 05 §5.3 step 4 commits at the
     * last completed boundary and the serialized owner propagates the active
     * core forward afterwards (catch-up), so the commit itself no longer
     * requires the newest sequence. */
    QuadCore other;
    CHECK(other.initialize(make_config(), make_init()) == kOk);
    CHECK(engine.commit(other, candidate, 2u, forward.last_sequence) == kErrArgument);
    CHECK(engine.commit(other, candidate, 1u, forward.last_sequence + 1u) == kOk);
    CHECK_NEAR(max_state_diff(forward.core, other), 0.0, 1.0e-7);
}

void test_acceptance_rules() {
    InsHistory history;
    ObservationRecord record = baro_record(1000000u, 1u, 0.5);

    CHECK(history.acceptObservation(record, 1000500u, 1u, 7u) == AcceptStatus::kAccepted);
    CHECK(history.journalCount() == 1u);
    CHECK(history.journalHighWatermark() == 1u);

    /* Same measurement id and epoch: duplicate, not a second slot. */
    CHECK(history.acceptObservation(record, 1000500u, 1u, 7u) == AcceptStatus::kDuplicate);
    CHECK(history.journalCount() == 1u);

    /* Older than the 20 ms fusion window. */
    ObservationRecord old = baro_record(2000000u, 2u, 0.5);
    CHECK(history.acceptObservation(old, 2020001u, 1u, 7u) == AcceptStatus::kTooOld);

    /* Arrival before the mapped epoch: invalid. */
    CHECK(history.acceptObservation(old, 1999000u, 1u, 7u) == AcceptStatus::kTooOld);

    /* GNSS mapped through a superseded mapping epoch. */
    QuadConfig config = make_config();
    QuadInitState init = make_init();
    QuadCore core;
    CHECK(core.initialize(config, init) == kOk);
    ObservationRecord gnss = gnss_position_record(3000000u, 3u, init.nominal.pos);
    CHECK(history.acceptObservation(gnss, 3000500u, 1u, 9u) == AcceptStatus::kInvalidArgument);
    CHECK(history.acceptObservation(gnss, 3000500u, 1u, 7u) == AcceptStatus::kAccepted);

    /* Exactly at the window edge is still accepted, one microsecond later not. */
    ObservationRecord edge = baro_record(4000000u, 4u, 0.5);
    CHECK(history.acceptObservation(edge, 4020000u, 1u, 7u) == AcceptStatus::kAccepted);
    ObservationRecord edge2 = baro_record(5000000u, 5u, 0.5);
    CHECK(history.acceptObservation(edge2, 5020001u, 1u, 7u) == AcceptStatus::kTooOld);

    /* Journal capacity: 64 slots, reject afterwards without overwriting. */
    InsHistory full;
    for (std::uint32_t i = 0; i < kJournalSlots; ++i) {
        ObservationRecord item = baro_record(6000000u + i, 100u + i, 0.5);
        CHECK(full.acceptObservation(item, 6000000u + i + 100u, 1u, 7u) == AcceptStatus::kAccepted);
    }
    ObservationRecord overflow = baro_record(6100000u, 999u, 0.5);
    CHECK(full.acceptObservation(overflow, 6100100u, 1u, 7u) == AcceptStatus::kJournalFull);
    CHECK(full.journalCount() == kJournalSlots);
    const auto watermark = full.journalHighWatermark();
    full.discardJournalFrom(watermark - 2u);
    CHECK(full.journalCount() == kJournalSlots - 2u);
    CHECK(full.journal(0).id.source_sequence == 100u);
    CHECK(full.journal(kJournalSlots - 3u).id.source_sequence == 100u + kJournalSlots - 3u);
    CHECK(full.journalHighWatermark() == watermark);
    CHECK(full.acceptObservation(overflow, 6100100u, 1u, 7u) == AcceptStatus::kAccepted);
    CHECK(full.journal(kJournalSlots - 2u).journal_sequence == watermark);
}

void test_checkpoint_selection_and_imu_ring() {
    InsHistory history;
    QuadConfig config = make_config();
    /* Ring/order semantics are independent of the CR cadence: run the legacy
     * per-IMU covariance path (N=1) so every step is a legal boundary. */
    config.covariance_decimation_steps = 1u;
    const QuadInitState init = make_init();
    QuadCore core;
    CHECK(core.initialize(config, init) == kOk);
    CHECK(core.covarianceDecimationSteps() == 1u);

    for (std::uint32_t step = 1u; step <= 20u; ++step) {
        const std::uint64_t time_us = static_cast<std::uint64_t>(step) * 1000u;
        const ImuIncrement increment = static_increment(core.nominal(), 0.001);
        CHECK(core.propagate(increment) == kOk);
        CHECK(history.pushImu(time_us, increment, step));
        if ((step % 5u) == 0u) {
            QuadCheckpoint checkpoint;
            CHECK(core.saveCheckpoint(&checkpoint, 1u, 0u, 1u, time_us, step) == kOk);
            CHECK(history.pushCheckpoint(core, 1u, 0u, 1u, time_us, step));
            const auto &stored = history.checkpoint(history.checkpointCount() - 1u);
            CHECK(std::memcmp(&stored, &checkpoint, sizeof(stored)) == 0);
        }
    }
    CHECK(history.imuCount() == 20u);
    CHECK(history.checkpointCount() == 4u);

    std::uint32_t index = 0u;
    CHECK(history.findCheckpoint(12000u, &index));
    CHECK(history.checkpoint(index).sample_time_us == 10000u);
    CHECK(history.findCheckpoint(20000u, &index));
    CHECK(history.checkpoint(index).sample_time_us == 20000u);
    CHECK(!history.findCheckpoint(1000u, &index));

    /* A replay that is not aligned to a stored IMU boundary is refused. */
    QuadCore shadow;
    CHECK(shadow.initialize(make_config(), make_init()) == kOk);
    ReplayEngine engine;
    ReplayCandidate candidate;
    CHECK(history.findCheckpoint(10000u, &index));
    CHECK(engine.replay(history, index, 20000u, 999u, 1u, shadow, &candidate) ==
          kErrTimeDiscontinuity);

    /* Ring overwrite keeps the newest window. */
    for (std::uint32_t step = 21u; step <= 300u; ++step) {
        const ImuIncrement increment = static_increment(core.nominal(), 0.001);
        CHECK(history.pushImu(static_cast<std::uint64_t>(step) * 1000u, increment, step));
    }
    CHECK(history.imuCount() == kImuSlots);
    CHECK(history.imuSlot(history.imuCount() - 1u).sequence == 300u);

    /* Direct serialization also maintains chronological order after wrapping. */
    for (std::uint32_t i = 0u; i < kCheckpointSlots; ++i) {
        const std::uint32_t step = 301u + i;
        CHECK(history.pushCheckpoint(core, 1u, 0u, 1u, step * 1000u, step));
    }
    CHECK(history.checkpointCount() == kCheckpointSlots);
    CHECK(!history.findCheckpoint(300000u, &index));
    CHECK(history.findCheckpoint(301000u, &index));
    CHECK(history.checkpoint(index).imu_sequence == 301u);
    CHECK(history.findCheckpoint((300u + kCheckpointSlots) * 1000u, &index));
    CHECK(history.checkpoint(index).imu_sequence == 300u + kCheckpointSlots);
}

/*
 * CR covariance decimation: a checkpoint is only valid on a covariance
 * boundary. The accumulator phase and the interval start state are not part of
 * the 2304 B checkpoint schema, so a mid-interval snapshot cannot be replayed
 * consistently. This must fail closed, not silently persist a snapshot whose
 * restored shadow re-groups the Phi/Q intervals.
 */
void test_checkpoint_requires_covariance_boundary() {
    QuadConfig config = make_config();
    /* Exercise the production default decimation interval: make_config() pins
     * the other fixtures to their historical 10 ms cadence. */
    config.covariance_decimation_steps = 0;
    CHECK(config.covariance_decimation_steps == 0);
    CHECK(kCovarianceDecimationSteps == 20u);

    QuadCore core;
    CHECK(core.initialize(config, make_init()) == kOk);
    CHECK(core.covarianceDecimationSteps() == kCovarianceDecimationSteps);
    CHECK(core.covariancePropagationCount() == 0u);
    CHECK(core.atCovarianceBoundary());

    QuadCheckpoint checkpoint;
    for (std::uint32_t step = 1u; step <= kCovarianceDecimationSteps; ++step) {
        CHECK(core.propagate(static_increment(core.nominal(), 0.001)) == kOk);
        const bool boundary = (step % kCovarianceDecimationSteps) == 0u;
        CHECK(core.atCovarianceBoundary() == boundary);
        CHECK(core.checkpointAllowed() == boundary);
        CHECK(core.covariancePhase() ==
              static_cast<std::uint8_t>(boundary ? 0u : step));
        const Status status = core.saveCheckpoint(
            &checkpoint, 1u, 0u, 1u, static_cast<std::uint64_t>(step) * 1000u, step);
        if (boundary) {
            CHECK(status == kOk);
            CHECK(core.covariancePropagationCount() == 1u);
        } else {
            CHECK(status == kErrArgument); /* fail-closed */
        }
    }

    /* A restored checkpoint resumes with the empty phase of the saving core. */
    QuadCore restored;
    CHECK(restored.initialize(config, make_init()) == kOk);
    CHECK(restored.restoreCheckpoint(checkpoint) == kOk);
    CHECK(restored.atCovarianceBoundary());
    CHECK(restored.covariancePhase() == 0u);

    /* 0 keeps the compiled CR default (zeroed/marshalled config), > max is
     * refused instead of silently saturating. */
    QuadConfig zero = make_config();
    zero.covariance_decimation_steps = 0u;
    QuadCore defaulted;
    CHECK(defaulted.initialize(zero, make_init()) == kOk);
    CHECK(defaulted.covarianceDecimationSteps() == kCovarianceDecimationSteps);
    CHECK(defaulted.config().covariance_decimation_steps == kCovarianceDecimationSteps);

    QuadConfig too_large = make_config();
    too_large.covariance_decimation_steps =
        static_cast<std::uint8_t>(kMaxCovarianceDecimationSteps + 1u);
    QuadCore rejected;
    CHECK(rejected.initialize(too_large, make_init()) == kErrArgument);

    /* N=1 restores the per-IMU baseline: every step is a boundary. */
    QuadConfig single = make_config();
    single.covariance_decimation_steps = 1u;
    QuadCore every_step;
    CHECK(every_step.initialize(single, make_init()) == kOk);
    for (std::uint32_t step = 0u; step < 3u; ++step) {
        CHECK(every_step.propagate(static_increment(every_step.nominal(), 0.001)) == kOk);
        CHECK(every_step.atCovarianceBoundary());
    }
    CHECK(every_step.covariancePropagationCount() == 3u);
}

/* A replay target that is not a covariance boundary cannot produce a replayable
 * candidate; the engine must refuse it instead of returning a mid-interval
 * checkpoint that restoreCheckpoint() would silently clear. */
void test_replay_rejects_non_boundary_target() {
    QuadConfig config = make_config();
    const QuadInitState init = make_init();
    QuadCore core;
    CHECK(core.initialize(config, init) == kOk);
    InsHistory history;
    for (std::uint32_t step = 1u; step <= 25u; ++step) {
        const std::uint64_t time_us = static_cast<std::uint64_t>(step) * 1000u;
        const ImuIncrement increment = static_increment(core.nominal(), 0.001);
        CHECK(core.propagate(increment) == kOk);
        CHECK(history.pushImu(time_us, increment, step));
        if (step == 20u) {
            QuadCheckpoint checkpoint;
            CHECK(core.saveCheckpoint(&checkpoint, 1u, 0u, 1u, time_us, step) == kOk);
            CHECK(history.pushCheckpoint(checkpoint));
        }
    }
    std::uint32_t index = 0u;
    CHECK(history.findCheckpoint(20000u, &index));
    QuadCore shadow;
    CHECK(shadow.initialize(config, init) == kOk);
    ReplayEngine engine;
    ReplayCandidate candidate;
    CHECK(engine.replay(history, index, 25000u, 25u, 1u, shadow, &candidate) ==
          kErrTimeDiscontinuity);
    const auto probe = baro_record(24000u, 1u, 0.5);
    ReplayCursor cursor;
    CHECK(cursor.begin(history, index, 1u, shadow, &probe, 1u, 25000u) == kOk);
    bool done = false;
    for (unsigned step = 0; !done && step < 12u; ++step)
        CHECK(cursor.step(history, 25000u, 25u, shadow, &candidate, &done) == kOk);
    CHECK(done && candidate.shadow_only && candidate.checkpoint.magic == 0u);
    CHECK(candidate.latest_evaluation[2].sample_time_us == 24000u);
    CHECK(engine.commit(core, candidate, 1u, 25u) == kErrArgument);
}

void test_fixed_target_excludes_later_observation() {
    const auto config = make_config();
    const auto init = make_init();
    QuadCore core, shadow;
    CHECK(core.initialize(config, init) == kOk);
    CHECK(shadow.initialize(config, init) == kOk);
    InsHistory history;
    for (std::uint32_t step = 1; step <= 32u; ++step) {
        const auto increment = static_increment(core.nominal(), 0.001);
        CHECK(core.propagate(increment) == kOk);
        CHECK(history.pushImu(step * 1000u, increment, step));
        if (step == 20u)
            CHECK(history.pushCheckpoint(core, 1u, 0u, 1u, 20000u, step));
    }
    CHECK(history.acceptObservation(baro_record(25000u, 1u, 0.5), 27000u, 1u, 7u) ==
          AcceptStatus::kAccepted);
    ReplayCursor cursor;
    std::uint32_t index = 0;
    CHECK(history.findCheckpoint(20000u, &index));
    CHECK(cursor.begin(history, index, 1u, shadow, nullptr, 0u, 30000u) == kOk);
    CHECK(history.acceptObservation(baro_record(30200u, 2u, 0.5), 32000u, 1u, 7u) ==
          AcceptStatus::kAccepted);
    ReplayCandidate candidate{};
    bool done = false;
    for (unsigned i = 0; !done && i < 32u; ++i)
        CHECK(cursor.step(history, 30000u, 30u, shadow, &candidate, &done) == kOk);
    CHECK(done);
    CHECK(candidate.applied_observations == 1u);
    CHECK(candidate.accepted_sample_time_us[2] == 25000u);
    auto pending = history.finishReplayThrough(30000u, true);
    CHECK(pending.earliest_sample_us == 30200u && pending.latest_sample_us == 30200u);
    CHECK(pending.earliest_arrival_us == 32000u);
    CHECK(history.journalCount() == 2u && history.journal(0).pending_since_us == 0u);

    /* A failed older job must preserve both the committed history and the
       already-admitted sample deferred beyond its target. */
    CHECK(history.acceptObservation(baro_record(28000u, 3u, 0.5), 33000u, 1u, 7u) ==
          AcceptStatus::kAccepted);
    pending = history.finishReplayThrough(30000u, false);
    CHECK(pending.earliest_sample_us == 30200u && pending.earliest_arrival_us == 32000u);
    CHECK(history.journalCount() == 2u && history.journalHighWatermark() == 3u);
    CHECK(history.journal(0).id.source_sequence == 1u && history.journal(1).id.source_sequence == 2u);
    for (std::uint32_t step = 33; step <= 40u; ++step) {
        const auto increment = static_increment(core.nominal(), 0.001);
        CHECK(core.propagate(increment) == kOk);
        CHECK(history.pushImu(step * 1000u, increment, step));
    }
    CHECK(cursor.begin(history, index, 1u, shadow, nullptr, 0u, 40000u) == kOk);
    done = false;
    for (unsigned i = 0; !done && i < 32u; ++i)
        CHECK(cursor.step(history, 40000u, 40u, shadow, &candidate, &done) == kOk);
    CHECK(done);
    CHECK(candidate.applied_observations == 2u);
    CHECK(candidate.accepted_sample_time_us[2] == 30200u);
    pending = history.finishReplayThrough(40000u, true);
    CHECK(pending.earliest_sample_us == UINT64_MAX);
    CHECK(history.acceptObservation(baro_record(41000u, 4u, 0.5), 42000u, 1u, 7u) ==
          AcceptStatus::kAccepted);
    CHECK(history.acceptObservation(baro_record(42000u, 5u, 0.5), 43000u, 1u, 7u) ==
          AcceptStatus::kAccepted);
    pending = history.finishReplayThrough(UINT64_MAX, false, 42000u);
    CHECK(pending.earliest_sample_us == 42000u && pending.earliest_arrival_us == 43000u);
    CHECK(history.journalCount() == 3u && history.journal(2).id.source_sequence == 5u);
}

/*
 * Root-cause characterisation for the bench replay starvation (M3-REPLAY-COMMIT
 * analysis, not a fix): a commit calls invalidateAfter(base, revision), which
 * destroys every checkpoint created while that replay was in flight; only the
 * commit boundary is re-saved. This leaves a hole in the history between 'base'
 * and the commit boundary, and any later job whose search start falls inside
 * that hole silently selects the old base checkpoint, which re-inflates the
 * replay span (observed max_begin_gap_us = 75,003 on the H723 bench).
 * The caller must therefore reject observations whose quantized IMU boundary is
 * already committed instead of replaying them from the hole; see the CR report
 * for the minimal kf_gins_ins.cpp patch.
 */
void test_invalidate_after_creates_replay_hole() {
    InsHistory history;
    QuadConfig config = make_config();
    config.covariance_decimation_steps = 1u; /* checkpoint every step */
    QuadCore core;
    CHECK(core.initialize(config, make_init()) == kOk);
    for (std::uint32_t step = 1u; step <= 80u; ++step) {
        const std::uint64_t time_us = static_cast<std::uint64_t>(step) * 1000u;
        CHECK(core.propagate(static_increment(core.nominal(), 0.001)) == kOk);
        if ((step % 10u) == 0u) {
            QuadCheckpoint checkpoint;
            CHECK(core.saveCheckpoint(&checkpoint, 1u, 0u, 1u, time_us, step) == kOk);
            CHECK(history.pushCheckpoint(checkpoint));
        }
    }
    std::uint32_t index = 0u;
    CHECK(history.findCheckpoint(79000u, &index));
    CHECK(history.checkpoint(index).sample_time_us == 70000u); /* no hole yet */

    /* Same sequence as a commit: invalidate every checkpoint after the replay
     * base, then save the commit boundary under the new revision. */
    history.invalidateAfter(20000u, 2u);
    QuadCheckpoint committed;
    CHECK(core.saveCheckpoint(&committed, 2u, 0u, 1u, 80000u, 80u) == kOk);
    CHECK(history.pushCheckpoint(committed));

    /* 10 ms / 20 ms survive; 30..70 were created during the replay and are
     * gone; 80 ms is newer than the 79 ms search. The next job can only start
     * at 20 ms, i.e. with a 60 ms span instead of the 10 ms cadence. */
    CHECK(history.findCheckpoint(79000u, &index));
    CHECK(history.checkpoint(index).sample_time_us == 20000u);
    CHECK(history.checkpoint(index).fusion_revision == 2u);
    CHECK(history.findCheckpoint(15000u, &index));
    CHECK(history.checkpoint(index).sample_time_us == 10000u);
    CHECK(history.findCheckpoint(80000u, &index));
    CHECK(history.checkpoint(index).sample_time_us == 80000u);

    /* The 60 ms span is exactly the max_begin_gap class measured on target. */
    const std::uint64_t span_us = 80000u - 20000u;
    CHECK(span_us > kCheckpointIntervalUs * 5u);
}

/*
 * CR M3-REPLAY-ADMIT-01 (H723 bench H723-BMP-GNSS-ADMISSION-20261129): a slow
 * 100 Hz sensor (baro/mag) can capture slightly ahead of the newest 1 kHz IMU
 * increment the navigation task has already pushed. The observation was
 * admitted to the journal, but it cannot be quantized to a retained IMU
 * boundary yet. begin() must defer it to a later job (the record stays pending
 * in the journal) instead of failing the whole batch with
 * kErrTimeDiscontinuity; the deferred record must not enter the candidate set.
 */
void test_future_observation_deferred_not_failed() {
    QuadConfig config = make_config();
    config.covariance_decimation_steps = 1u; /* every IMU step is a legal boundary */
    const QuadInitState init = make_init();
    QuadCore core;
    QuadCore shadow;
    CHECK(core.initialize(config, init) == kOk);
    CHECK(shadow.initialize(config, init) == kOk);
    InsHistory history;
    for (std::uint32_t step = 1u; step <= 30u; ++step) {
        const std::uint64_t time_us = static_cast<std::uint64_t>(step) * 1000u;
        const ImuIncrement increment = static_increment(core.nominal(), 0.001);
        CHECK(core.propagate(increment) == kOk);
        CHECK(history.pushImu(time_us, increment, step));
        if (step == 20u)
            CHECK(history.pushCheckpoint(core, 1u, 0u, 1u, time_us, step));
    }
    CHECK(history.imuSampleTime(history.imuCount() - 1u) == 30000u);
    /* Captured at 31 ms, 1 ms ahead of the newest retained IMU (30 ms). */
    const ObservationRecord future = baro_record(31000u, 1u, 0.6);
    CHECK(history.acceptObservation(future, 31500u, 1u, 7u) == AcceptStatus::kAccepted);
    const auto watermark = history.journalHighWatermark();
    std::uint32_t index = 0u;
    CHECK(history.findCheckpoint(20000u, &index));
    CHECK(history.checkpoint(index).sample_time_us == 20000u);

    /* The default target spans the journal, so the batch contains a record that
     * is newer than every retained IMU increment. It must be deferred, not turn
     * into a batch failure, and it stays pending in the journal. */
    ReplayCursor cursor;
    CHECK(cursor.begin(history, index, 1u, shadow) == kOk);
    CHECK(history.journalCount() == 1u);
    CHECK(history.journal(0).pending_since_us == 31500u);
    CHECK(history.journalHighWatermark() == watermark);

    /* A job bounded by the newest retained boundary cannot apply it: the
     * deferred record is not part of that candidate and stays pending. */
    ReplayCursor bounded;
    ReplayCandidate candidate{};
    CHECK(bounded.begin(history, index, 1u, shadow, nullptr, 0u, 30000u) == kOk);
    bool done = false;
    for (unsigned step = 0u; !done && step < 64u; ++step)
        CHECK(bounded.step(history, 30000u, 30u, shadow, &candidate, &done) == kOk);
    CHECK(done);
    CHECK(candidate.applied_observations == 0u);
    CHECK(candidate.accepted_sample_time_us[2] == 0u);
    auto pending = history.finishReplayThrough(30000u, true);
    CHECK(pending.earliest_sample_us == 31000u);
    CHECK(pending.earliest_arrival_us == 31500u);
    CHECK(history.journalCount() == 1u);
    CHECK(history.journal(0).pending_since_us == 31500u);

    /* Once the IMU stream covers the capture epoch the next job applies the
     * retained observation exactly once and clears its pending flag. */
    for (std::uint32_t step = 31u; step <= 40u; ++step) {
        const std::uint64_t time_us = static_cast<std::uint64_t>(step) * 1000u;
        const ImuIncrement increment = static_increment(core.nominal(), 0.001);
        CHECK(core.propagate(increment) == kOk);
        CHECK(history.pushImu(time_us, increment, step));
    }
    ReplayCursor resumed;
    CHECK(resumed.begin(history, index, 1u, shadow, nullptr, 0u, 40000u) == kOk);
    done = false;
    for (unsigned step = 0u; !done && step < 64u; ++step)
        CHECK(resumed.step(history, 40000u, 40u, shadow, &candidate, &done) == kOk);
    CHECK(done);
    CHECK(candidate.applied_observations == 1u);
    CHECK(candidate.accepted_sample_time_us[2] == 31000u);
    CHECK(history.finishReplayThrough(40000u, true).earliest_sample_us == UINT64_MAX);
    CHECK(history.journalCount() == 1u);
    CHECK(history.journal(0).pending_since_us == 0u);
}

/*
 * The non-budget ReplayEngine::replay path has the same admission rule: a
 * journal record newer than the retained IMU horizon is deferred (it does not
 * join 'count'), so the `next_observation != count` completeness check stays
 * consistent instead of manufacturing kErrTimeDiscontinuity.
 *
 * The production caller locks target_time to a retained IMU boundary, which
 * makes this branch unreachable; the test stretches target_time past the
 * retained IMU end (while the newest retained sequence still matches) only to
 * pin the non-budget admission branch on the Host.
 */
void test_future_observation_deferred_by_replay_engine() {
    QuadConfig config = make_config();
    config.covariance_decimation_steps = 1u;
    const QuadInitState init = make_init();
    QuadCore core;
    QuadCore shadow;
    CHECK(core.initialize(config, init) == kOk);
    CHECK(shadow.initialize(config, init) == kOk);
    InsHistory history;
    for (std::uint32_t step = 1u; step <= 30u; ++step) {
        const std::uint64_t time_us = static_cast<std::uint64_t>(step) * 1000u;
        const ImuIncrement increment = static_increment(core.nominal(), 0.001);
        CHECK(core.propagate(increment) == kOk);
        CHECK(history.pushImu(time_us, increment, step));
        if (step == 20u)
            CHECK(history.pushCheckpoint(core, 1u, 0u, 1u, time_us, step));
    }
    CHECK(history.acceptObservation(baro_record(31000u, 1u, 0.6), 31500u, 1u, 7u) ==
          AcceptStatus::kAccepted);
    std::uint32_t index = 0u;
    CHECK(history.findCheckpoint(20000u, &index));
    CHECK(history.checkpoint(index).sample_time_us == 20000u);

    ReplayEngine engine;
    ReplayCandidate candidate{};
    CHECK(engine.replay(history, index, 31000u, 30u, 1u, shadow, &candidate) == kOk);
    CHECK(candidate.applied_observations == 0u);
    CHECK(candidate.accepted_sample_time_us[2] == 0u);
    CHECK(history.journalCount() == 1u);
    CHECK(history.journal(0).pending_since_us == 31500u);

    /* The IMU history catches up; the engine now applies the same record once. */
    for (std::uint32_t step = 31u; step <= 40u; ++step) {
        const std::uint64_t time_us = static_cast<std::uint64_t>(step) * 1000u;
        const ImuIncrement increment = static_increment(core.nominal(), 0.001);
        CHECK(core.propagate(increment) == kOk);
        CHECK(history.pushImu(time_us, increment, step));
    }
    ReplayCandidate applied{};
    CHECK(engine.replay(history, index, 40000u, 40u, 1u, shadow, &applied) == kOk);
    CHECK(applied.applied_observations == 1u);
    CHECK(applied.accepted_sample_time_us[2] == 31000u);
}

/*
 * The deferral rule only covers observations newer than the retained IMU
 * horizon. An observation inside the retained horizon that cannot be quantized
 * (non-uniform 10 ms increment, outside the adapter's 950..1100 us window) is a
 * genuine history discontinuity and must stay fail-closed in both replay paths.
 */
void test_unalignable_retained_gap_still_fails_closed() {
    QuadConfig config = make_config();
    config.covariance_decimation_steps = 1u;
    const QuadInitState init = make_init();
    QuadCore core;
    QuadCore shadow;
    CHECK(core.initialize(config, init) == kOk);
    CHECK(shadow.initialize(config, init) == kOk);
    InsHistory history;
    for (std::uint32_t step = 1u; step <= 20u; ++step) {
        const std::uint64_t time_us = static_cast<std::uint64_t>(step) * 1000u;
        const ImuIncrement increment = static_increment(core.nominal(), 0.001);
        CHECK(core.propagate(increment) == kOk);
        CHECK(history.pushImu(time_us, increment, step));
        if (step == 20u)
            CHECK(history.pushCheckpoint(core, 1u, 0u, 1u, time_us, step));
    }
    const ImuIncrement gap = static_increment(core.nominal(), 0.010);
    CHECK(core.propagate(gap) == kOk);
    CHECK(history.pushImu(30000u, gap, 21u));
    CHECK(history.acceptObservation(baro_record(25000u, 1u, 0.6), 25500u, 1u, 7u) ==
          AcceptStatus::kAccepted);
    std::uint32_t index = 0u;
    CHECK(history.findCheckpoint(20000u, &index));
    CHECK(history.checkpoint(index).sample_time_us == 20000u);

    ReplayEngine engine;
    ReplayCandidate candidate{};
    CHECK(engine.replay(history, index, 30000u, 21u, 1u, shadow, &candidate) ==
          kErrTimeDiscontinuity);
    ReplayCursor cursor;
    CHECK(cursor.begin(history, index, 1u, shadow, nullptr, 0u, 30000u) ==
          kErrTimeDiscontinuity);
}

void test_retire_journal_outside_replay_horizon() {
    InsHistory history;
    QuadCheckpoint checkpoint{};
    checkpoint.magic = kQuadCheckpointMagic;
    checkpoint.sample_time_us = 10000u;
    CHECK(history.pushCheckpoint(checkpoint));
    checkpoint.sample_time_us = 50000u;
    CHECK(history.pushCheckpoint(checkpoint));
    CHECK(history.acceptObservation(baro_record(15000u, 1u, 0.5), 16000u, 1u, 7u) ==
          AcceptStatus::kAccepted);
    CHECK(history.acceptObservation(baro_record(49500u, 2u, 0.5), 50000u, 1u, 7u) ==
          AcceptStatus::kAccepted);
    CHECK(history.acceptObservation(baro_record(65000u, 3u, 0.5), 66000u, 1u, 7u) ==
          AcceptStatus::kAccepted);
    CHECK(history.finishReplayThrough(65000u, true).earliest_sample_us == UINT64_MAX);
    CHECK(history.acceptObservation(baro_record(30000u, 4u, 0.5), 31000u, 1u, 7u) ==
          AcceptStatus::kAccepted);
    history.retireJournal();
    CHECK(history.journalCount() == 4u);
    history.retireJournal(40000u);
    CHECK(history.journalCount() == 3u);
    CHECK(history.journal(0).id.source_sequence == 2u);
    CHECK(history.journal(1).id.source_sequence == 3u);
    CHECK(history.journal(2).id.source_sequence == 4u);
    CHECK(history.journal(2).pending_since_us == 31000u);
}

void test_imu_time_lookup_jitter_and_wrap() {
    InsHistory history;
    std::uint64_t epochs[kImuSlots * 2u + 9u]{};
    std::uint64_t epoch = (std::uint64_t{1} << 32) - 16100u;
    for (auto &expected : epochs) {
        const auto count = static_cast<std::uint32_t>(&expected - epochs);
        const auto dt_us = 950u + (count * 37u) % 101u;
        epoch += dt_us;
        expected = epoch;
        ImuIncrement increment{};
        increment.dt = dt_us * 1e-6;
        CHECK(history.pushImu(epoch, increment, count));
        const auto first = count + 1u - history.imuCount();
        for (auto i = first; i <= count; ++i) {
            CHECK(history.imuSampleTime(i - first) == epochs[i]);
            std::uint32_t index = UINT32_MAX;
            std::uint64_t time = 0u;
            CHECK(history.nextImuAfter(epochs[i] - 1u, &index, &time));
            CHECK(index == i - first && time == epochs[i]);
            if (i != count) {
                CHECK(history.nextImuAfter(epochs[i], &index, &time));
                CHECK(index == i - first + 1u && time == epochs[i + 1u]);
                const auto half = (epochs[i] + epochs[i + 1u]) / 2u;
                CHECK(history.nearestImuTime(half, &time) && time == epochs[i]);
            }
        }
        std::uint32_t index = 0u;
        std::uint64_t time = 0u;
        CHECK(!history.nextImuAfter(epoch, &index, &time));
    }
    history.reset();
    std::uint32_t index = 0u;
    std::uint64_t time = 0u;
    CHECK(!history.nextImuAfter(0u, &index, &time));
}

} // namespace

int main() {
    std::printf("M3 replay/journal tests\n");
    test_replay_equivalence();
    test_acceptance_rules();
    test_checkpoint_selection_and_imu_ring();
    test_checkpoint_requires_covariance_boundary();
    test_replay_rejects_non_boundary_target();
    test_fixed_target_excludes_later_observation();
    test_future_observation_deferred_not_failed();
    test_future_observation_deferred_by_replay_engine();
    test_unalignable_retained_gap_still_fails_closed();
    test_invalidate_after_creates_replay_hole();
    test_retire_journal_outside_replay_horizon();
    test_imu_time_lookup_jitter_and_wrap();
    std::printf("test_replay: %d checks, %d failures\n", g_checks, g_failures);
    return (g_failures == 0) ? 0 : 1;
}
