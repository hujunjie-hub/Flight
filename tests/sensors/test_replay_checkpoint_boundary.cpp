#include "observation_replay/ins_replay.hpp"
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
} // namespace

int main()
{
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
        if (time == base || time == base + 10000u)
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
    const auto pending = baro_observation(base + 250u, 2u);
    assert(history.acceptObservation(pending, target, 0, 100000) == AcceptStatus::kAccepted);
    assert(cursor.begin(history, checkpoint, 0, shadow, nullptr, 0, target) == kErrTimeDiscontinuity);
    history.reset();
    assert(history.imuCount() == 0u && history.journalCount() == 0u);
    assert(!history.findCheckpoint(target, &checkpoint));
    assert(history.acceptObservation(historical, target, 0, 100000) == AcceptStatus::kAccepted);
    assert(history.pushCheckpoint(active, 1, 1, 2, target, 80));
    /* An old checkpoint would keep this older committed observation alive. */
    history.finishReplayThrough(target, true);
    history.retireJournal();
    assert(history.journalCount() == 0u);
    std::puts("PASS: replay reused committed boundary and rebuilt intermediate checkpoints");
    return 0;
}
