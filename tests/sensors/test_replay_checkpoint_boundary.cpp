#include "observation_replay/ins_replay.hpp"
#include "navigation_estimator/aiding_policy.hpp"
#include "kfgins/quad_models.hpp"
#include <cassert>
#include <cstdio>

using namespace kfg;
using namespace ins;

namespace {

QuadConfig make_config() {
    QuadConfig cfg;
    /* Ten 1 ms increments give deterministic covariance boundaries. */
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

ObservationRecord baro_observation(std::uint64_t sample_time_us, std::uint32_t sequence)
{
    ObservationRecord record{};
    record.id.boot_id = 1;
    record.id.source_id = 3;
    record.id.source_sequence = sequence;
    record.id.kind = ObservationKind::kBaroHeight;
    record.sample_time_us = sample_time_us;
    record.a[0] = 5.0;
    record.b[0] = 0.5;
    return record;
}

void test_delayed_policy_transition() {
    SensorUsePolicy previous{};
    previous.policy_epoch = 1u;
    previous.use_state = SENSOR_USE_DEGRADED;
    previous.effective_time_us = 100u;
    previous.policy_expires_at_us = 300u;
    previous.header.boot_id = 1u;
    previous.header.time_epoch = 1u;
    previous.header.valid_until_us = 300u;
    auto current = previous;
    current.policy_epoch = 2u;
    current.use_state = SENSOR_USE_NORMAL;
    current.effective_time_us = 200u;
    current.policy_expires_at_us = current.header.valid_until_us = 400u;
    auto sample = previous.header;
    sample.timestamp_sample_us = 199u;
    assert(permitsDelayedGnss(current, previous, sample, 201u));
    assert(!permitsDelayedGnss(current, previous, sample, 300u));
    sample.timestamp_sample_us = 99u;
    assert(!permitsDelayedGnss(current, previous, sample, 201u));
    sample.timestamp_sample_us = 199u;
    ++sample.time_epoch;
    assert(!permitsDelayedGnss(current, previous, sample, 201u));
    --sample.time_epoch;
    auto rejected = previous;
    rejected.use_state = SENSOR_USE_REJECT;
    assert(!permitsDelayedGnss(current, rejected, sample, 201u));
    current.use_state = SENSOR_USE_REJECT;
    assert(!permitsDelayedGnss(current, previous, sample, 201u));
}

void test_gnss_queue_admission() {
    ContractHeader sample{};
    sample.schema_major = CONTRACT_SCHEMA_MAJOR;
    sample.schema_minor = CONTRACT_SCHEMA_MINOR;
    sample.profile_id = PRODUCT_PROFILE_ID;
    sample.source_id = SOURCE_GNSS;
    sample.boot_id = sample.time_epoch = sample.source_mapping_epoch = 1u;
    sample.clock_domain_id = CLOCK_DOMAIN_FCU_MONOTONIC;
    sample.source_clock_domain_id = CLOCK_DOMAIN_UTC_POSIX;
    sample.timestamp_sample_us = 100000u;
    sample.timestamp_publish_us = 149000u;
    sample.valid_until_us = 150000u;
    sample.validity_flags = VALIDITY_PAYLOAD_VALID | VALIDITY_TIME_VALID;
    sample.timestamp_flags = TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED;
    sample.timestamp_quality = TIMESTAMP_QUALITY_EXTERNAL_MAPPED;
    assert(admittedGnssStillUsable(sample, 149500u, 150300u));
    assert(!admittedGnssStillUsable(sample, 150000u, 150300u));
    assert(!admittedGnssStillUsable(sample, 149500u, 152501u));
    assert(!admittedGnssStillUsable(sample, 0u, 150300u));
    sample.source_mapping_epoch = 0u;
    assert(!admittedGnssStillUsable(sample, 149500u, 150300u));
}

void test_buffered_imu_propagation() {
    ContractHeader sample{};
    sample.schema_major = CONTRACT_SCHEMA_MAJOR;
    sample.schema_minor = CONTRACT_SCHEMA_MINOR;
    sample.profile_id = PRODUCT_PROFILE_ID;
    sample.message_type = MSG_IMU_SAMPLE;
    sample.source_id = SOURCE_IMU;
    sample.boot_id = sample.time_epoch = 1u;
    sample.clock_domain_id = CLOCK_DOMAIN_FCU_MONOTONIC;
    sample.timestamp_sample_us = 100000u;
    sample.timestamp_publish_us = 105100u;
    sample.valid_until_us = 105000u;
    sample.validity_flags = VALIDITY_PAYLOAD_VALID | VALIDITY_TIME_VALID;
    sample.timestamp_flags = TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED;
    sample.timestamp_quality = TIMESTAMP_QUALITY_HARDWARE_CAPTURED;
    ContractHeader check{};
    assert(!header_valid(&sample, 105110u));
    assert(bufferedImuPropagationHeader(sample, 105110u, check));
    assert(sample.valid_until_us == 105000u && check.valid_until_us == 116000u);
    assert(!bufferedImuPropagationHeader(sample, 116000u, check));
    sample.source_mapping_epoch = 2u;
    assert(!bufferedImuPropagationHeader(sample, 105110u, check));
    sample.source_mapping_epoch = 0u;
    sample.event_time_uncertainty_us = 101u;
    assert(!bufferedImuPropagationHeader(sample, 105110u, check));
}

void test_small_rotations() {
    const double angles[] = {0.0, 1e-13, 1e-10, 3e-8, 0.000999, 0.001001, 0.001999, 0.002001, 1.2};
    for (double angle : angles) {
        const auto rotation = vec3(0.6 * angle, 0.8 * angle, 0.0);
        const auto q = rotvecToQuat(rotation);
        const double theta = norm(rotation);
        if (theta < 1e-12) {
            assert(q.w == 1.0 && q.x == 0.0 && q.y == 0.0 && q.z == 0.0);
            continue;
        }
        const double scale = std::sin(0.5 * theta) / theta;
        assert(std::fabs(q.w - std::cos(0.5 * theta)) < 5e-16);
        assert(std::fabs(q.x - rotation(0, 0) * scale) < 5e-16);
        assert(std::fabs(q.y - rotation(1, 0) * scale) < 5e-16);
        assert(norm(quatToRotvec(q) - rotation) < 1e-15);
        assert(norm(quatToRotvec(Quat{-q.w, -q.x, -q.y, -q.z}) - rotation) < 1e-15);
    }
}
} // namespace

int main()
{
    test_delayed_policy_transition();
    test_gnss_queue_admission();
    test_buffered_imu_propagation();
    test_small_rotations();
    constexpr std::uint64_t start = 1000000;
    constexpr std::uint64_t base = start + 20000;
    constexpr std::uint64_t target = start + 80000;
    static InsHistory::CheckpointStorage checkpoints;
    static InsHistory history(checkpoints);
    static ReplayCandidate candidate;
    static QuadCore active, shadow;
    const auto config = make_config();
    const auto initial = make_init();
    assert(active.initialize(config, initial) == kOk);
    assert(shadow.initialize(config, initial) == kOk);
    const auto increment = static_increment(active.nominal(), 0.001);
    for (unsigned tick = 1; tick <= 80; ++tick) {
        const auto time = start + 1000u * tick;
        assert(active.propagate(increment) == kOk);
        assert(history.pushImu(time, increment, tick));
        if (time == base - 10000u || time == base || time == base + 10000u)
            assert(history.pushCheckpoint(active, 0, 1, 1, time, tick));
    }
    const auto historical = baro_observation(base + 150u, 1u);
    assert(history.acceptObservation(historical, target, 0, 100000) == AcceptStatus::kAccepted);
    const auto retransmitted = baro_observation(base + 151u, 1u);
    assert(history.acceptObservation(retransmitted, target, 0, 100000) == AcceptStatus::kDuplicate);
    assert(history.finishReplayThrough(base + 150u, true).earliest_sample_us == UINT64_MAX);
    std::uint32_t checkpoint;
    assert(history.findCheckpoint(base, &checkpoint));
    ReplayCursor cursor;
    assert(cursor.begin(history, checkpoint, 0, shadow, nullptr, 0, target) == kOk);
    bool done = false;
    for (unsigned n = 0; n < 128 && !done; ++n)
        assert(cursor.step(history, target, 80, shadow, &candidate, &done) == kOk);
    assert(done && candidate.checkpoint.sample_time_us == target);
    assert(candidate.intermediate_written >= 2u);
    assert(candidate.applied_observations == 0u);

    /* A new observation physically follows the base by 250 us but quantizes
     * to the base IMU tick. Rebase without spending a numeric-failure retry. */
    assert(cursor.begin(history, checkpoint, 0, shadow, nullptr, 0, target) == kOk);
    const auto pending = baro_observation(base + 250u, 2u);
    assert(history.acceptObservation(pending, target, 0, 100000) == AcceptStatus::kAccepted);
    assert(cursor.step(history, target, 80, shadow, &candidate, &done) == kErrTimeDiscontinuity);
    assert(cursor.restartRequired() && !done);
    assert(cursor.begin(history, checkpoint, 0, shadow, nullptr, 0, target) == kErrTimeDiscontinuity);
    assert(history.findCheckpoint(base - 1u, &checkpoint));
    assert(cursor.begin(history, checkpoint, 0, shadow, nullptr, 0, target) == kOk);
    for (unsigned n = 0; n < 128 && !done; ++n)
        assert(cursor.step(history, target, 80, shadow, &candidate, &done) == kOk);
    assert(done && candidate.applied_observations == 2u);
    history.reset();
    assert(history.imuCount() == 0u && history.journalCount() == 0u);
    assert(!history.findCheckpoint(target, &checkpoint));
    assert(history.acceptObservation(historical, target, 0, 100000) == AcceptStatus::kAccepted);
    assert(history.pushCheckpoint(active, 1, 1, 2, target, 80));
    /* An old checkpoint would keep this older committed observation alive. */
    history.finishReplayThrough(target, true);
    history.retireJournal();
    assert(history.journalCount() == 0u);

    /* GNSS velocity at an antenna off the rotation centre. The IMU archive
     * supplies the raw angular rate. Compare both replay paths with one direct
     * update using that raw measurement and nonzero bias/scale. */
    history.reset();
    auto rotating_init = initial;
    rotating_init.nominal.gyrbias = vec3(0.02, -0.04, 0.06);
    rotating_init.nominal.gyrscale = vec3(0.1, 0.05, -0.03);
    assert(active.initialize(config, rotating_init) == kOk);
    auto rotating = static_increment(active.nominal(), 0.001);
    rotating.dtheta = vec3(0.0004, -0.0002, 0.0006);
    for (unsigned axis = 0; axis < 3; ++axis) {
        rotating.dtheta[axis] = static_cast<float>(rotating.dtheta[axis]);
        rotating.dvel[axis] = static_cast<float>(rotating.dvel[axis]);
    }
    for (unsigned tick = 1; tick <= 20; ++tick) {
        const auto t = start + 1000u * tick;
        assert(active.propagate(rotating) == kOk);
        assert(history.pushImu(t, rotating, tick));
        if (tick == 10u) assert(history.pushCheckpoint(active, 0, 1, 1, t, tick));
    }
    GnssVelocityObs direct;
    direct.omega_ib = rotating.dtheta * (1.0 / rotating.dt);
    direct.vel_ned = gnssVelocityPrediction(active.nominal(), config, direct.omega_ib);
    direct.std = vec3(0.05, 0.05, 0.05);
    assert(active.updateGnssVelocity(direct) == kOk);
    ObservationRecord velocity{};
    velocity.id.boot_id = 1u;
    velocity.id.source_sequence = 1u;
    velocity.id.source_id = 4u;
    velocity.id.kind = ObservationKind::kGnssVelocity;
    velocity.sample_time_us = base;
    for (unsigned axis = 0; axis < 3; ++axis) {
        velocity.a[axis] = direct.vel_ned[axis];
        velocity.b[axis] = direct.std[axis];
    }
    assert(history.acceptObservation(velocity, base, 0, 100000) == AcceptStatus::kAccepted);
    assert(history.findCheckpoint(base - 1000u, &checkpoint));
    ReplayEngine replay;
    assert(replay.replay(history, checkpoint, base, 20u, 0u, shadow, &candidate) == kOk);
    assert(norm(shadow.nominal().vel - active.nominal().vel) < 1e-10);
    assert(cursor.begin(history, checkpoint, 0, shadow, nullptr, 0, base) == kOk);
    done = false;
    for (unsigned n = 0; n < 32 && !done; ++n)
        assert(cursor.step(history, base, 20u, shadow, &candidate, &done) == kOk);
    assert(done && candidate.applied_observations == 1u);
    assert(norm(shadow.nominal().vel - active.nominal().vel) < 1e-10);
    assert(norm(shadow.nominal().euler - active.nominal().euler) < 1e-10);
    std::puts("PASS: replay reused committed boundary and rebuilt intermediate checkpoints");
    return 0;
}
