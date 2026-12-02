/*
 * M3 INS history / observation journal / shadow replay implementation.
 *
 * See ins_replay.hpp for the design contract.  No heap, no exceptions: the
 * rings are fixed-size members and the replay order buffer is a small stack
 * array bounded by kJournalSlots.
 */

#include "observation_replay/ins_replay.hpp"

#include <cmath>
#include <cstring>
#ifdef FLIGHT_HOST_SIL
#include <cinttypes>
#include <cstdio>
#endif
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_M3_COST_PROBE)
#include "kfgins/quad_models.hpp"
#endif

/* TEMPORARY DIAGNOSTIC (H723 M3 replay bring-up): why a resumable replay never
 * reports done. [0] at target with allow_complete=false, [1] at target with
 * allow_complete=true, [2] target-sequence mismatch, [3] unconsumed-journal
 * mismatch, [4] step() calls, [5] checkpoint-save failures at completion,
 * [6] IMU single steps, [7] observation applications. Removed with
 * FLIGHT_M3_COST_PROBE. */
#if defined(FLIGHT_M3_COST_PROBE)
extern "C" {
volatile long long m3_cursor_probe[8];
/* Per-kind innovation-gate rejections during replay evaluation; the record is
 * still committed/evaluated, so this is filter-level evidence, not data loss. */
volatile long long m3_nis_kind[5];
/* Bounded SWD log of rejected evaluations. The event number is written last. */
struct GnssVelocityRejection {
    std::uint64_t sample_us, imu_us;
    std::uint32_t event, source_sequence, journal_sequence, flags;
    float observed_mps[3], predicted_mps[3], sigma_mps[3], nis;
};
volatile GnssVelocityRejection m3_gnss_velocity_trace[16];
volatile std::uint32_t m3_gnss_velocity_trace_count;
}
static_assert(sizeof(GnssVelocityRejection) == 72u, "SWD rejection trace layout");
#endif

/* TEMPORARY H723 clinic (probe builds only): DWT cost of observation applies.
 * [0] cursor cycles [1] cursor applies [2] probe cycles [3] probe applies
 * [4] baro cycles [5] baro applies [6] gnss cycles [7] gnss applies. */
#if defined(__arm__) && defined(FLIGHT_M3_COST_PROBE)
extern "C" {
volatile long long m3_apply_probe[8];
}
static inline unsigned m3_ap_cyc() { return *(volatile unsigned *)0xE0001004u; }
#define M3_AP_BEGIN() const unsigned _m3_ap0 = m3_ap_cyc()
#define M3_AP_END(slot, kind)                                                       do {                                                                                const unsigned _m3_apd = m3_ap_cyc() - _m3_ap0;                                 m3_apply_probe[slot] += _m3_apd;                                                ++m3_apply_probe[slot + 1];                                                     const unsigned _k = static_cast<unsigned>(kind);                                if (_k == 2u) { m3_apply_probe[4] += _m3_apd; ++m3_apply_probe[5]; }            if (_k == 0u || _k == 1u) { m3_apply_probe[6] += _m3_apd;                                                   ++m3_apply_probe[7]; }                          } while (0)
#else
#define M3_AP_BEGIN() do {} while (0)
#define M3_AP_END(slot, kind) do {} while (0)
#endif

namespace ins {
namespace {

enum class ReplayClockFault : unsigned {
    kBeginMissingImu,
    kBeginBeforeCheckpoint,
    kOffsetOutsideWindow,
    kTargetBehindCursor,
    kMergeMissingImu,
    kObservationOffBoundary,
    kFinalSequence,
    kUnappliedObservation,
    kFinalCovariancePhase,
    kMissingNextImu,
    kDiscontinuousImu,
    kCount,
};

#if defined(FLIGHT_BENCH_CLOSED_LOOP) || defined(FLIGHT_M3_COST_PROBE)
extern "C" {
volatile std::uint32_t g_m3_replay_clock_faults[static_cast<unsigned>(ReplayClockFault::kCount)];
}
#endif

inline kfg::Status replayClockFault(ReplayClockFault cause) {
#if defined(FLIGHT_BENCH_CLOSED_LOOP) || defined(FLIGHT_M3_COST_PROBE)
    ++g_m3_replay_clock_faults[static_cast<unsigned>(cause)];
#else
    (void)cause;
#endif
    return kfg::kErrTimeDiscontinuity;
}

#if defined(FLIGHT_M3_COST_PROBE)
void recordVelocityRejection(const kfg::QuadCore &core, const ObservationRecord &record,
                             std::uint64_t imu_time_us, bool shadow_only)
{
    if (record.id.kind != ObservationKind::kGnssVelocity)
        return;
    const auto event = m3_gnss_velocity_trace_count + 1u;
    auto &entry = m3_gnss_velocity_trace[(event - 1u) % 16u];
    entry.event = 0;
    entry.sample_us = record.sample_time_us;
    entry.imu_us = imu_time_us;
    entry.source_sequence = record.id.source_sequence;
    entry.journal_sequence = record.journal_sequence;
    entry.flags = (shadow_only ? 1u : 0u) | (record.pending_since_us != 0u ? 2u : 0u);
    const auto predicted = kfg::gnssVelocityPrediction(
        core.nominal(), core.config(), kfg::vec3(record.omega[0], record.omega[1], record.omega[2]));
    for (unsigned axis = 0; axis < 3; ++axis) {
        entry.observed_mps[axis] = static_cast<float>(record.a[axis]);
        entry.predicted_mps[axis] = static_cast<float>(predicted(axis, 0));
        entry.sigma_mps[axis] = static_cast<float>(record.b[axis]);
    }
    entry.nis = static_cast<float>(core.diagnostics().last_nis);
    entry.event = event;
    m3_gnss_velocity_trace_count = event;
}
#endif

bool sameId(const ObservationId &a, const ObservationId &b) {
    return (a.boot_id == b.boot_id) && (a.source_id == b.source_id) &&
           (a.source_sequence == b.source_sequence) && (a.kind == b.kind);
}

bool observationLess(const ObservationRecord &a, const ObservationRecord &b) {
    if (a.sample_time_us != b.sample_time_us) {
        return a.sample_time_us < b.sample_time_us;
    }
    if (a.id.source_id != b.id.source_id) {
        return a.id.source_id < b.id.source_id;
    }
    if (a.id.source_sequence != b.id.source_sequence) {
        return a.id.source_sequence < b.id.source_sequence;
    }
    return static_cast<std::uint16_t>(a.id.kind) < static_cast<std::uint16_t>(b.id.kind);
}

#ifdef FLIGHT_HOST_SIL
void traceGnss(const ObservationRecord &record, const char *path,
               std::uint64_t imu_time_us, const kfg::Vec3 &observed,
               const kfg::Vec3 &predicted, kfg::Status status, double nis) {
    const auto innovation = predicted - observed;
    std::printf("[gnss-fusion] sample_us=%" PRIu64 " imu_us=%" PRIu64
                " sequence=%" PRIu32 " journal=%" PRIu32 " path=%s kind=%s"
                " observed=%.6f,%.6f,%.6f predicted=%.6f,%.6f,%.6f"
                " innovation=%.6f,%.6f,%.6f result=%d nis=%.6f\n",
                record.sample_time_us, imu_time_us, record.id.source_sequence,
                record.journal_sequence, path,
                record.id.kind == ObservationKind::kGnssPosition ? "position" : "velocity",
                observed(0, 0), observed(1, 0), observed(2, 0),
                predicted(0, 0), predicted(1, 0), predicted(2, 0),
                innovation(0, 0), innovation(1, 0), innovation(2, 0),
                static_cast<int>(status),
                status == kfg::kOk || status == kfg::kErrNisRejected ? nis : NAN);
}
#endif

kfg::Status applyObservation(kfg::QuadCore &core, const ObservationRecord &record) {
    switch (record.id.kind) {
    case ObservationKind::kGnssPosition: {
        kfg::GnssPositionObs observation;
        observation.blh = kfg::vec3(record.a[0], record.a[1], record.a[2]);
        observation.std = kfg::vec3(record.b[0], record.b[1], record.b[2]);
        return core.updateGnssPosition(observation);
    }
    case ObservationKind::kGnssVelocity: {
        kfg::GnssVelocityObs observation;
        observation.vel_ned = kfg::vec3(record.a[0], record.a[1], record.a[2]);
        observation.std = kfg::vec3(record.b[0], record.b[1], record.b[2]);
        observation.omega_ib = kfg::vec3(record.omega[0], record.omega[1], record.omega[2]);
        return core.updateGnssVelocity(observation);
    }
    case ObservationKind::kBaroHeight: {
        kfg::BaroObs observation;
        observation.height = record.a[0];
        observation.std = record.b[0];
        return core.updateBaro(observation);
    }
    case ObservationKind::kMagHeading: {
        /* Tilt compensation uses the state at the observation's IMU epoch. */
        const auto tilt=kfg::eulerToMatrix(kfg::vec3(core.nominal().euler(0,0),
                                                   core.nominal().euler(1,0),0));
        const auto field=kfg::matvec(tilt,kfg::vec3(record.a[0],record.a[1],record.a[2]));
        const double horizontal=std::hypot(field(0,0),field(1,0));
        if(horizontal<record.omega[1]) return kfg::kErrNisRejected;
        const double heading=record.omega[0]-std::atan2(field(1,0),field(0,0));
        return core.updateHeading(heading,record.b[0]);
    }
    }
    return kfg::kErrArgument;
}

#ifdef FLIGHT_HOST_SIL
kfg::Status applyObservationWithTrace(kfg::QuadCore &core, const ObservationRecord &record,
                                      const char *path, std::uint64_t imu_time_us) {
    const bool position = record.id.kind == ObservationKind::kGnssPosition;
    if (!position && record.id.kind != ObservationKind::kGnssVelocity)
        return applyObservation(core, record);

    const auto &nominal = core.nominal();
    auto observed = kfg::vec3(record.a[0], record.a[1], record.a[2]);
    kfg::Vec3 predicted;
    if (position) {
        /* Position in the NED tangent frame at the pre-update INS position. */
        const auto dr = kfg::earthDR(nominal.pos);
        observed = kfg::matvec(dr, observed - nominal.pos);
        predicted = kfg::matvec(dr, kfg::gnssPositionPrediction(nominal, core.config()) - nominal.pos);
    } else {
        const auto omega = kfg::vec3(record.omega[0], record.omega[1], record.omega[2]);
        predicted = kfg::gnssVelocityPrediction(nominal, core.config(), omega);
    }
    const auto status = applyObservation(core, record);
    traceGnss(record, path, imu_time_us, observed, predicted, status,
              core.diagnostics().last_nis);
    return status;
}
#endif

} // namespace

/* ------------------------------------------------------------------------- */
/* InsHistory                                                                */
/* ------------------------------------------------------------------------- */

InsHistory::InsHistory(CheckpointStorage &checkpoints) : checkpoints_(checkpoints) {
    reset();
}

void InsHistory::reset() {
    imu_base_time_us_ = 0u;
    imu_newest_time_us_ = 0u;
    imu_head_ = 0u;
    imu_count_ = 0u;
    checkpoint_head_ = 0u;
    checkpoint_count_ = 0u;
    journal_head_ = 0u;
    journal_count_ = 0u;
    journal_sequence_ = 0u;
    /* Counts hide old IMU and journal entries. Checkpoint scans also consult
     * the slot marker, so invalidate just that word even in NOLOAD memory. */
    for (auto &checkpoint : checkpoints_) {
        checkpoint.magic = 0u;
    }
}

bool InsHistory::pushImu(std::uint64_t sample_time_us, const kfg::ImuIncrement &increment,
                         std::uint32_t sequence) {
    if (!(increment.dt > 0.0)) {
        return false;
    }
    const std::uint32_t slot = imu_head_;
    ImuSlot &target = imu_[slot];
    if (imu_count_ == 0u) {
        imu_base_time_us_ = sample_time_us;
    } else if (imu_count_ == kImuSlots) {
        /* Overwriting the oldest slot: the reconstructed window base advances
         * by that slot's duration. */
        imu_base_time_us_ += imu_[(slot + 1u) % kImuSlots].dt_us;
    }
    for (int axis = 0; axis < 3; ++axis) {
        target.dtheta[axis] = static_cast<float>(increment.dtheta(axis, 0));
        target.dvel[axis] = static_cast<float>(increment.dvel(axis, 0));
    }
    target.dt_us = static_cast<std::uint32_t>(increment.dt * 1.0e6 + 0.5);
    target.sequence = sequence;
    imu_newest_time_us_ = imu_count_ == 0u ? sample_time_us : imu_newest_time_us_ + target.dt_us;
    if (slot % kImuTimeStride == 0u) {
        imu_anchor_time_us_[slot / kImuTimeStride] = imu_newest_time_us_;
    }

    imu_head_ = (imu_head_ + 1u) % kImuSlots;
    if (imu_count_ < kImuSlots) {
        ++imu_count_;
    }
    return true;
}

bool InsHistory::pushCheckpoint(const kfg::QuadCheckpoint &checkpoint) {
    if (checkpoint.magic != kfg::kQuadCheckpointMagic) {
        return false;
    }
    checkpoints_[checkpoint_head_] = checkpoint;
    advanceCheckpoint();
    return true;
}

bool InsHistory::pushCheckpoint(const kfg::QuadCore &core, std::uint32_t fusion_revision,
                                std::uint32_t origin_id, std::uint32_t state_epoch,
                                std::uint64_t sample_time_us, std::uint32_t imu_sequence) {
    // Serialization validates the state before writing any bytes to the slot.
    if (core.saveCheckpoint(&checkpoints_[checkpoint_head_], fusion_revision, origin_id,
                            state_epoch, sample_time_us, imu_sequence) != kfg::kOk)
        return false;
    advanceCheckpoint();
    return true;
}

void InsHistory::advanceCheckpoint() {
    checkpoint_head_ = (checkpoint_head_ + 1u) % kCheckpointSlots;
    if (checkpoint_count_ < kCheckpointSlots) {
        ++checkpoint_count_;
    }
}

const ImuSlot &InsHistory::imuSlot(std::uint32_t index) const {
    const std::uint32_t slot = (imu_head_ + kImuSlots - imu_count_ + index) % kImuSlots;
    return imu_[slot];
}

std::uint64_t InsHistory::imuSampleTime(std::uint32_t index) const {
    if (index + 1u == imu_count_) {
        return imu_newest_time_us_;
    }
    std::uint64_t time_us = imu_base_time_us_;
    const auto first = (imu_head_ + kImuSlots - imu_count_) % kImuSlots;
    const auto slot = (first + index) % kImuSlots;
    const auto from_anchor = slot % kImuTimeStride;
    std::uint32_t start = 0u;
    if (from_anchor <= index) {
        time_us = imu_anchor_time_us_[slot / kImuTimeStride];
        start = index - from_anchor;
    }
    for (auto i = start + 1u; i <= index; ++i) {
        time_us += imu_[(first + i) % kImuSlots].dt_us;
    }
    return time_us;
}

std::uint32_t InsHistory::imuSequence(std::uint32_t index) const {
    const std::uint32_t slot = (imu_head_ + kImuSlots - imu_count_ + index) % kImuSlots;
    return imu_[slot].sequence;
}

const kfg::QuadCheckpoint &InsHistory::checkpoint(std::uint32_t index) const {
    return checkpoints_[index % kCheckpointSlots];
}

const ObservationRecord &InsHistory::journal(std::uint32_t index) const {
    const std::uint32_t slot = (journal_head_ + kJournalSlots - journal_count_ + index) % kJournalSlots;
    return journal_[slot];
}

bool InsHistory::hasObservation(const ObservationId &id) const {
    for (std::uint32_t i = 0; i < journal_count_; ++i) {
        const ObservationRecord &record = journal(i);
        if (sameId(record.id, id)) {
            return true;
        }
    }
    return false;
}

AcceptStatus InsHistory::acceptObservation(const ObservationRecord &observation,
                                           std::uint64_t arrival_us,
                                           std::uint32_t current_mapping_epoch,
                                           std::uint32_t max_age_us) {
    if (observation.sample_time_us == 0u) {
        return AcceptStatus::kInvalidArgument;
    }
    if (arrival_us < observation.sample_time_us) {
        return AcceptStatus::kTooOld; /* mapped epoch in the future is invalid */
    }
    if ((arrival_us - observation.sample_time_us) > max_age_us) {
        return AcceptStatus::kTooOld;
    }
    /* A GNSS observation mapped through a superseded mapping cannot be placed
     * on the current time axis; natively timed sources carry epoch 0. */
    if ((observation.mapping_epoch != 0u) && (observation.mapping_epoch != current_mapping_epoch)) {
        return AcceptStatus::kInvalidArgument;
    }
    if (hasObservation(observation.id)) {
        return AcceptStatus::kDuplicate;
    }
    if (journal_count_ >= kJournalSlots) {
        return AcceptStatus::kJournalFull;
    }

    ObservationRecord stored = observation;
    stored.pending_since_us = arrival_us;
    stored.journal_sequence = journal_sequence_;
    stored.result = ObservationResult::kAccepted;
    journal_[journal_head_] = stored;
    journal_head_ = (journal_head_ + 1u) % kJournalSlots;
    ++journal_count_;
    ++journal_sequence_;
    return AcceptStatus::kAccepted;
}

bool InsHistory::findCheckpoint(std::uint64_t sample_time_us, std::uint32_t *index) const {
    if (index == nullptr) {
        return false;
    }
    bool found = false;
    std::uint64_t best_time = 0u;
    std::uint32_t best_index = 0u;

    for (std::uint32_t i = 0; i < checkpoint_count_; ++i) {
        const std::uint32_t slot = (checkpoint_head_ + kCheckpointSlots - checkpoint_count_ + i) %
                                   kCheckpointSlots;
        if (checkpoints_[slot].magic == kfg::kQuadCheckpointMagic &&
            checkpoints_[slot].sample_time_us <= sample_time_us) {
            if (!found || (checkpoints_[slot].sample_time_us >= best_time)) {
                best_time = checkpoints_[slot].sample_time_us;
                best_index = slot;
                found = true;
            }
        }
    }
    if (found) {
        *index = best_index;
    }
    return found;
}

void InsHistory::invalidateAfter(std::uint64_t time, std::uint32_t revision) {
    for (auto &cp : checkpoints_) {
        if (cp.magic != kfg::kQuadCheckpointMagic) continue;
        if (cp.sample_time_us > time) cp.magic = 0;
        else cp.fusion_revision = revision;
    }
}
#if defined(FLIGHT_M3_BENCH_ALL_AIDING)
std::uint32_t InsHistory::normalizePendingSampleTimesOnce(
    std::uint64_t minimum_sample_time_us) {
    std::uint32_t clamped = 0u;
    const auto first = (journal_head_ + kJournalSlots - journal_count_) % kJournalSlots;
    for (std::uint32_t i = 0; i < journal_count_; ++i) {
        auto &record = journal_[(first + i) % kJournalSlots];
        if (record.pending_since_us == 0u) continue;
        if (record.id.reserved & kBenchEpochNormalised) continue;
        record.id.reserved |= kBenchEpochNormalised;
        if (record.sample_time_us < minimum_sample_time_us)
            record.sample_time_us = minimum_sample_time_us;
        ++clamped;
    }
    return clamped;
}
#endif
void InsHistory::retireJournal(std::uint64_t minimum_checkpoint_us) {
    std::uint64_t oldest = UINT64_MAX;
    for (const auto &cp : checkpoints_) {
        if (cp.magic == kfg::kQuadCheckpointMagic && cp.sample_time_us >= minimum_checkpoint_us &&
            cp.sample_time_us < oldest) {
            oldest = cp.sample_time_us;
        }
    }
    if (oldest == UINT64_MAX) return;

    const auto first = (journal_head_ + kJournalSlots - journal_count_) % kJournalSlots;
    const auto retain_from = oldest > 550u ? oldest - 550u : 0u;
    std::uint32_t kept = 0u;
    for (std::uint32_t i = 0u; i < journal_count_; ++i) {
        const auto &record = journal_[(first + i) % kJournalSlots];
        if (record.pending_since_us == 0u && record.sample_time_us < retain_from) continue;
        if (kept != i) journal_[(first + kept) % kJournalSlots] = record;
        ++kept;
    }
    journal_head_ = (first + kept) % kJournalSlots;
    journal_count_ = kept;
}
void InsHistory::discardJournalFrom(std::uint32_t first_sequence) {
    while (journal_count_ != 0u) {
        const auto slot = (journal_head_ + kJournalSlots - 1u) % kJournalSlots;
        if (journal_[slot].journal_sequence - first_sequence >= 0x80000000u)
            break;
        journal_head_ = slot;
        --journal_count_;
    }
    /* Keep the next sequence monotonic even when a pending replay is dropped. */
}
PendingReplay InsHistory::finishReplayThrough(std::uint64_t target_us, bool committed,
                                              std::uint64_t discard_arrivals_through_us) {
    PendingReplay pending;
    const auto first = (journal_head_ + kJournalSlots - journal_count_) % kJournalSlots;
    std::uint32_t kept = 0;
    for (std::uint32_t i = 0; i < journal_count_; ++i) {
        auto &record = journal_[(first + i) % kJournalSlots];
        if (record.pending_since_us && record.sample_time_us <= target_us &&
            (committed || record.pending_since_us <= discard_arrivals_through_us)) {
            if (!committed) continue;
            record.pending_since_us = 0;
        }
        if (record.pending_since_us) {
            if (record.sample_time_us < pending.earliest_sample_us)
                pending.earliest_sample_us = record.sample_time_us;
            if (record.sample_time_us > pending.latest_sample_us)
                pending.latest_sample_us = record.sample_time_us;
            if (record.pending_since_us < pending.earliest_arrival_us)
                pending.earliest_arrival_us = record.pending_since_us;
        }
        if (kept != i)
            journal_[(first + kept) % kJournalSlots] = record;
        ++kept;
    }
    journal_count_ = kept;
    journal_head_ = (first + kept) % kJournalSlots;
    return pending;
}
bool InsHistory::nextImuAfter(std::uint64_t time_us, std::uint32_t *index,
                             std::uint64_t *sample_time_us) const {
    if (!index || !sample_time_us || !imu_count_ || time_us >= imu_newest_time_us_)
        return false;
    if (time_us < imu_base_time_us_) {
        *index = 0;
        *sample_time_us = imu_base_time_us_;
        return true;
    }
    const auto newest = (imu_head_ + kImuSlots - 1u) % kImuSlots;
    if (imu_count_ == 1u || time_us >= imu_newest_time_us_ - imu_[newest].dt_us) {
        *index = imu_count_ - 1u;
        *sample_time_us = imu_newest_time_us_;
        return true;
    }

    const auto first = (imu_head_ + kImuSlots - imu_count_) % kImuSlots;
    const auto first_anchor = (kImuTimeStride - first % kImuTimeStride) % kImuTimeStride;
    const auto anchor_time = [&](std::uint32_t offset) {
        const auto physical = (first + first_anchor + offset * kImuTimeStride) % kImuSlots;
        return imu_anchor_time_us_[physical / kImuTimeStride];
    };
    std::uint32_t lo = 0u;
    std::uint32_t hi = first_anchor < imu_count_ ?
        1u + (imu_count_ - 1u - first_anchor) / kImuTimeStride : 0u;
    while (lo < hi) {
        const auto midpoint = lo + (hi - lo) / 2u;
        if (anchor_time(midpoint) <= time_us) {
            lo = midpoint + 1u;
        } else {
            hi = midpoint;
        }
    }
    auto i = lo ? first_anchor + (lo - 1u) * kImuTimeStride : 0u;
    auto sample = lo ? anchor_time(lo - 1u) : imu_base_time_us_;
    for (++i; i < imu_count_; ++i) {
        sample += imu_[(first + i) % kImuSlots].dt_us;
        if (sample > time_us) {
            *index = i;
            *sample_time_us = sample;
            return true;
        }
    }
    return false;
}
bool InsHistory::nearestImuTime(std::uint64_t raw, std::uint64_t *boundary) const {
    if (!boundary || !imu_count_)
        return false;
    std::uint32_t next_index = 0;
    auto next_time = imu_newest_time_us_;
    if (!nextImuAfter(raw, &next_index, &next_time))
        next_index = 0;
    if (next_index > 0u) {
        const auto previous = next_time - imuSlot(next_index).dt_us;
        if (raw - previous <= next_time - raw)
            next_time = previous;
    }
    *boundary = next_time;
    const auto distance = next_time > raw ? next_time - raw : raw - next_time;
    return distance <= 550u;
}

/* ------------------------------------------------------------------------- */
/* ReplayEngine                                                              */
/* ------------------------------------------------------------------------- */

ReplayEngine::ReplayEngine() = default;

bool ReplayEngine::observationBefore(const ObservationRecord &lhs, const ObservationRecord &rhs) {
    return observationLess(lhs, rhs);
}

kfg::Status ReplayEngine::replay(const InsHistory &history, std::uint32_t checkpoint_index,
                                 std::uint64_t target_time_us, std::uint32_t target_imu_sequence,
                                 std::uint32_t base_fusion_revision, kfg::QuadCore &shadow,
                                 ReplayCandidate *candidate) const {
    if (candidate == nullptr) {
        return kfg::kErrArgument;
    }
#if defined(FLIGHT_M3_FULL_RATE_AIDING)
    candidate->intermediate_written = 0u;
#endif
    if (history.checkpointCount() == 0u) {
        return kfg::kErrArgument;
    }

    const kfg::QuadCheckpoint &base = history.checkpoint(checkpoint_index);
    candidate->shadow_only=false;
#if defined(FLIGHT_M3_COST_PROBE)
    std::memset(candidate->pending_velocity, 0, sizeof(candidate->pending_velocity));
#endif
    for(auto &evaluation:candidate->latest_evaluation) evaluation=ObservationEvaluation{};
    std::memset(candidate->accepted_sample_time_us,0,sizeof(candidate->accepted_sample_time_us));
    if (base.sample_time_us >= target_time_us) {
        return kfg::kErrArgument; /* nothing to replay */
    }
    kfg::Status status = shadow.restoreCheckpoint(base);
    if (status != kfg::kOk) {
        return status;
    }

    /* Collect and order the journal observations inside the replay window.
     * A record whose sample epoch is newer than the newest retained IMU
     * increment cannot be quantized to an IMU boundary yet: the slow aiding
     * streams (100 Hz) capture ahead of the 1 kHz IMU increments the
     * navigation task has not pushed yet, so this window is normal.  Defer the
     * record to a later job (it stays pending in the journal) instead of
     * failing the whole batch; the deferred record never joins 'count', so the
     * 'next_observation != count' completeness check below stays consistent. */
    std::uint32_t order[kJournalSlots];
    std::uint64_t quantized[kJournalSlots];
    std::uint32_t count = 0u;
    const std::uint32_t imu_count = history.imuCount();
    const std::uint64_t imu_end = imu_count ? history.imuSampleTime(imu_count - 1u) : 0u;
    for (std::uint32_t i = 0; i < history.journalCount(); ++i) {
        const ObservationRecord &record = history.journal(i);
        if ((record.sample_time_us > base.sample_time_us) &&
            (record.sample_time_us <= target_time_us)) {
            if (!imu_count || (record.sample_time_us > imu_end)) {
                continue; /* not quantizable yet: delay, keep pending */
            }
            if (!history.nearestImuTime(record.sample_time_us, &quantized[i]))
                return kfg::kErrTimeDiscontinuity;
            /* A processed observation just after the base in raw time can
             * quantize to the base itself. Its correction is already captured
             * by this checkpoint. Pending observations may not use this case. */
            if (quantized[i] == base.sample_time_us && !record.pending_since_us)
                continue;
            if (quantized[i] <= base.sample_time_us)
                return kfg::kErrTimeDiscontinuity;
            order[count++] = i;
        }
    }
    /* Insertion sort: at most 64 entries, deterministic order. */
    for (std::uint32_t i = 1u; i < count; ++i) {
        const std::uint32_t key = order[i];
        std::uint32_t j = i;
        while ((j > 0u) && observationLess(history.journal(order[j - 1u]), history.journal(key))) {
            order[j] = order[j - 1u];
            --j;
        }
        order[j] = key;
    }
    /* The loop above sorted descending; reverse it into ascending order. */
    for (std::uint32_t i = 0u; i < count / 2u; ++i) {
        const std::uint32_t tmp = order[i];
        order[i] = order[count - 1u - i];
        order[count - 1u - i] = tmp;
    }

    /* Walk the retained IMU slots after the checkpoint up to the target. */
    std::uint32_t next_observation = 0u;
    std::uint32_t applied = 0u;
    std::uint32_t last_sequence = base.imu_sequence;

    for (std::uint32_t i = 0; i < history.imuCount(); ++i) {
        const std::uint64_t sample_time_us = history.imuSampleTime(i);
        if (sample_time_us <= base.sample_time_us) {
            continue;
        }
        if (sample_time_us > target_time_us) {
            break;
        }

        const ImuSlot &slot = history.imuSlot(i);
        kfg::ImuIncrement increment;
        increment.dt = static_cast<double>(slot.dt_us) * 1.0e-6;
        increment.dtheta = kfg::vec3(slot.dtheta[0], slot.dtheta[1], slot.dtheta[2]);
        increment.dvel = kfg::vec3(slot.dvel[0], slot.dvel[1], slot.dvel[2]);
        status = shadow.propagate(increment, false);
        if (status != kfg::kOk) {
            return status;
        }
        last_sequence = slot.sequence;

        /* Apply every observation quantized to this boundary, in order. */
        while (next_observation < count) {
            ObservationRecord record = history.journal(order[next_observation]);
            /* Nearest IMU endpoint, tie to the earlier endpoint. Never split
               coning/sculling intervals or rewrite the raw sample epoch. */
            const auto nearest=quantized[order[next_observation]];
            if(nearest<sample_time_us) return kfg::kErrTimeDiscontinuity;
            if(nearest>sample_time_us) break;
            /* The velocity model removes the filter bias and scale itself. */
            if(record.id.kind==ObservationKind::kGnssVelocity) {
                for(int axis=0;axis<3;++axis)
                    record.omega[axis]=increment.dtheta(axis,0)/increment.dt;
            }
            M3_AP_BEGIN();
#ifdef FLIGHT_HOST_SIL
            const auto observation_status = applyObservationWithTrace(shadow, record, "full", sample_time_us);
#else
            const auto observation_status = applyObservation(shadow, record);
#endif
            M3_AP_END(0, record.id.kind);
            if(observation_status!=kfg::kOk && observation_status!=kfg::kErrNisRejected)
                return observation_status;
#if defined(FLIGHT_M3_COST_PROBE)
            if (observation_status == kfg::kErrNisRejected) {
                const unsigned nis_kind = static_cast<unsigned>(record.id.kind);
                if (nis_kind >= 1u && nis_kind <= 4u) ++m3_nis_kind[nis_kind];
                recordVelocityRejection(shadow, record, sample_time_us, false);
            }
            if (record.id.kind == ObservationKind::kGnssVelocity && record.pending_since_us) {
                candidate->pending_velocity[order[next_observation]] = {record.journal_sequence,
                    observation_status == kfg::kOk
                        ? VelocityEvaluation::kAccepted : VelocityEvaluation::kRejected};
            }
#endif
            {
                unsigned kind=static_cast<unsigned>(record.id.kind);
                if(kind>=1 && kind<=4) candidate->latest_evaluation[kind-1]={
                    record.id.source_id,record.id.source_sequence,record.policy_epoch,
                    record.sample_time_us,observation_status==kfg::kOk};
            }
            if (observation_status == kfg::kOk) {
                ++applied;
                const auto kind=static_cast<unsigned>(record.id.kind);
                if(kind>=1u&&kind<=4u)candidate->accepted_sample_time_us[kind-1u]=record.sample_time_us;
            }
            ++next_observation;
        }
    }

    if (last_sequence != target_imu_sequence || next_observation != count) {
        return kfg::kErrTimeDiscontinuity;
    }
    /* CR covariance decimation: a candidate is only replayable if it lands on a
     * covariance boundary. A mid-interval target would need the accumulator
     * phase and the interval start state, which are not in the checkpoint
     * schema, so refuse it instead of emitting a snapshot whose restored shadow
     * would re-group the covariance intervals. */
    if (!shadow.atCovarianceBoundary()) {
        return kfg::kErrTimeDiscontinuity;
    }

    status = shadow.saveCheckpoint(&candidate->checkpoint, base_fusion_revision, base.origin_id,
                                   base.state_epoch, target_time_us, target_imu_sequence);
    if (status != kfg::kOk) {
        return status;
    }
    candidate->base_fusion_revision = base_fusion_revision;
    candidate->journal_high_watermark = history.journalHighWatermark();
    candidate->applied_observations = applied;
    candidate->target_imu_sequence = target_imu_sequence;
    return kfg::kOk;
}

kfg::Status ReplayCursor::begin(const InsHistory &h, std::uint32_t index,
                                std::uint32_t revision, kfg::QuadCore &shadow,
                                const ObservationRecord *probes,unsigned probe_count,
                                std::uint64_t target) {
    cancel();
    if(index>=h.checkpointCount() || probe_count>2 || (probe_count && !probes)) return kfg::kErrArgument;
    const auto &base=h.checkpoint(index);
    auto result=shadow.restoreCheckpoint(base);
    if(result!=kfg::kOk) return result;
    count_=next_=applied_=0; revision_=revision; watermark_=h.journalHighWatermark();
    sequence_=base.imu_sequence; base_time_=time_=base.sample_time_us;
#if defined(FLIGHT_M3_FULL_RATE_AIDING)
    intermediate_written_ = 0u;
#endif
    origin_=base.origin_id; state_=base.state_epoch;
    std::memset(accepted_,0,sizeof(accepted_));
#if defined(FLIGHT_M3_COST_PROBE)
    std::memset(pending_velocity_, 0, sizeof(pending_velocity_));
#endif
    for(auto &evaluation:latest_evaluation_) evaluation=ObservationEvaluation{};
    probe_count_=probe_count;
    for(unsigned i=0;i<probe_count;++i) probes_[i]=probes[i];
    const auto imu_count=h.imuCount();
    const auto imu_end=imu_count ? h.imuSampleTime(imu_count-1u) : 0u;
    for(std::uint32_t i=0;i<h.journalCount()+probe_count;++i) {
        unsigned slot=i<h.journalCount() ? i : kJournalSlots+i-h.journalCount();
        const auto &r=record(h,slot);
        if(r.sample_time_us<=base_time_ || r.sample_time_us>target) continue;
        /* A slow aiding stream can capture slightly ahead of the newest IMU
         * increment the navigation task has pushed.  Such a record cannot be
         * quantized to a retained IMU boundary yet; defer it to a later job
         * (it stays pending in the journal) instead of refusing the batch.  It
         * does not enter 'count_', so the job completes over the records it can
         * serve and the caller's existing NOT_READY path waits for the next IMU
         * batch to cover the deferred epoch (CR M3-REPLAY-ADMIT-01). */
        if(!imu_count || r.sample_time_us>imu_end) continue;
        std::uint64_t endpoint=0;
        if(!h.nearestImuTime(r.sample_time_us,&endpoint))
            return replayClockFault(ReplayClockFault::kBeginMissingImu);
        if(endpoint == base_time_ && !r.pending_since_us)
            continue; /* The committed checkpoint already includes this boundary. */
        if(endpoint<=base_time_)
            return replayClockFault(ReplayClockFault::kBeginBeforeCheckpoint);
        if(endpoint>target) continue;
        const auto offset_us = endpoint - base_time_;
        if (offset_us > UINT32_MAX) return replayClockFault(ReplayClockFault::kOffsetOutsideWindow);
        std::uint32_t j=count_;
        while(j && observationLess(r,record(h,order_[j-1]))) {
            order_[j]=order_[j-1]; quantized_offset_us_[j]=quantized_offset_us_[j-1]; --j;
        }
        order_[j]=static_cast<std::uint8_t>(slot);
        quantized_offset_us_[j]=static_cast<std::uint32_t>(offset_us);
        ++count_;
    }
    active_=true; return kfg::kOk;
}
kfg::Status ReplayCursor::step(const InsHistory &h,std::uint64_t target,
                               std::uint32_t target_sequence,kfg::QuadCore &shadow,
                               ReplayCandidate *out,bool *done,bool allow_complete) {
    if(!active_ || !out || !done) return kfg::kErrArgument;
    *done=false;
#if defined(FLIGHT_M3_COST_PROBE)
    ++m3_cursor_probe[4];
#endif
    if(target<time_) return replayClockFault(ReplayClockFault::kTargetBehindCursor);
    /* Spec 05 §5.3 step 3: observations that arrive while the replay is in
     * flight must be merged into the candidate, not silently dropped. The
     * active cursor therefore absorbs new journal records whose quantized IMU
     * endpoint is still in the future; an observation whose epoch has already
     * been replayed invalidates the candidate (the caller restarts). Probe
     * cursors keep the conservative cancel-on-insert behaviour: a probe is a
     * shadow-only diagnostic and must not change the active chain. */
    if(watermark_!=h.journalHighWatermark()) {
        if(probe_count_!=0) {
            /* A probe carries its own pinned records; active journal insertions
             * must not restart it, otherwise a continuous observation stream
             * prevents every degraded-source recovery evaluation from ever
             * completing (H723 2026-11-28). */
            watermark_=h.journalHighWatermark();
        } else {
        const std::uint32_t high=h.journalHighWatermark();
        for(std::uint32_t i=0;i<h.journalCount();++i) {
            const ObservationRecord &r=h.journal(i);
            if(r.journal_sequence < watermark_ || r.journal_sequence >= high) continue;
            if(r.sample_time_us>target) continue;
            if(r.sample_time_us<=base_time_) {
                restart_required_=true;
                return kfg::kErrTimeDiscontinuity;
            }
            std::uint64_t endpoint=0;
            if(!h.nearestImuTime(r.sample_time_us,&endpoint))
                return replayClockFault(ReplayClockFault::kMergeMissingImu);
            if(endpoint<=time_) {
                /* This also covers a sample just after the checkpoint whose
                 * nearest retained IMU boundary is the checkpoint itself. */
                restart_required_=true;
                return kfg::kErrTimeDiscontinuity;
            }
            /* Observations beyond this candidate's target stay in the journal
             * for the next replay; they are not part of the current candidate. */
            if(endpoint>target) continue;
            const auto offset_us = endpoint - base_time_;
            if (offset_us > UINT32_MAX) return replayClockFault(ReplayClockFault::kOffsetOutsideWindow);
            /* Insert (slot, endpoint) keeping ascending (endpoint, order) order. */
            std::uint32_t pos=count_;
            while(pos>0u && (quantized_offset_us_[pos-1u]>offset_us ||
                  (quantized_offset_us_[pos-1u]==offset_us && observationLess(r,record(h,order_[pos-1u]))))) {
                order_[pos]=order_[pos-1u];
                quantized_offset_us_[pos]=quantized_offset_us_[pos-1u];
                --pos;
            }
            order_[pos]=static_cast<std::uint8_t>(i);
            quantized_offset_us_[pos]=static_cast<std::uint32_t>(offset_us);
            ++count_;
        }
        watermark_=high;
        }
    }
    const auto elapsed_us = time_ - base_time_;
    if(next_<count_ && quantized_offset_us_[next_]<=elapsed_us) {
        if(quantized_offset_us_[next_]!=elapsed_us || !increment_.dt)
            return replayClockFault(ReplayClockFault::kObservationOffBoundary);
#if defined(FLIGHT_M3_COST_PROBE)
        ++m3_cursor_probe[7];
#endif
        auto observation=record(h,order_[next_]);
        if(observation.id.kind==ObservationKind::kGnssVelocity)
            for(unsigned axis=0;axis<3;++axis)
                observation.omega[axis]=increment_.dtheta(axis,0)/increment_.dt;
        M3_AP_BEGIN();
#ifdef FLIGHT_HOST_SIL
        auto result=applyObservationWithTrace(shadow,observation,probe_count_ ? "probe" : "cursor",time_);
#else
        auto result=applyObservation(shadow,observation);
#endif
        M3_AP_END(probe_count_ ? 2 : 0, observation.id.kind);
        if(result!=kfg::kOk && result!=kfg::kErrNisRejected) return result;
        const auto kind=static_cast<unsigned>(observation.id.kind);
#if defined(FLIGHT_M3_COST_PROBE)
        if (result == kfg::kErrNisRejected && kind >= 1u && kind <= 4u) {
            ++m3_nis_kind[kind];
            recordVelocityRejection(shadow, observation, time_, probe_count_ != 0u);
        }
        if (probe_count_ == 0u && observation.id.kind == ObservationKind::kGnssVelocity &&
            observation.pending_since_us) {
            pending_velocity_[order_[next_]] = {observation.journal_sequence,
                result == kfg::kOk ? VelocityEvaluation::kAccepted : VelocityEvaluation::kRejected};
        }
#endif
        if(kind>=1 && kind<=4) latest_evaluation_[kind-1]={observation.id.source_id,
            observation.id.source_sequence,observation.policy_epoch,observation.sample_time_us,result==kfg::kOk};
        if(result==kfg::kOk) {
            ++applied_;
            if(kind>=1 && kind<=4) accepted_[kind-1]=observation.sample_time_us;
        }
        ++next_; return kfg::kOk;
    }
    if(time_==target) {
        if(!allow_complete) {
#if defined(FLIGHT_M3_COST_PROBE)
            ++m3_cursor_probe[0];
#endif
            return kfg::kOk; /* stay resumable until a legal boundary */
        }
#if defined(FLIGHT_M3_COST_PROBE)
        ++m3_cursor_probe[1];
#endif
        if(sequence_!=target_sequence || next_!=count_) {
#if defined(FLIGHT_M3_COST_PROBE)
            if(sequence_!=target_sequence) ++m3_cursor_probe[2];
            if(next_!=count_) ++m3_cursor_probe[3];
#endif
            return replayClockFault(sequence_ != target_sequence ? ReplayClockFault::kFinalSequence
                                                                 : ReplayClockFault::kUnappliedObservation);
        }
        /* A consistency probe returns evidence only. A correction needs a
         * complete covariance boundary to yield a replayable checkpoint. */
        if (probe_count_ != 0u) {
            out->checkpoint.magic = 0;
        } else {
            if(!shadow.atCovarianceBoundary()) {
#if defined(FLIGHT_M3_COST_PROBE)
                ++m3_cursor_probe[5];
#endif
                return replayClockFault(ReplayClockFault::kFinalCovariancePhase);
            }
            const auto result=shadow.saveCheckpoint(&out->checkpoint,revision_,origin_,state_,time_,sequence_);
            if(result!=kfg::kOk) {
#if defined(FLIGHT_M3_COST_PROBE)
                ++m3_cursor_probe[5];
#endif
                return result;
            }
        }
        out->base_fusion_revision=revision_; out->journal_high_watermark=watermark_;
        out->applied_observations=applied_; out->target_imu_sequence=sequence_;
        std::memcpy(out->accepted_sample_time_us,accepted_,sizeof(accepted_));
#if defined(FLIGHT_M3_COST_PROBE)
        std::memcpy(out->pending_velocity, pending_velocity_, sizeof(pending_velocity_));
#endif
        for(unsigned i=0;i<4;++i) out->latest_evaluation[i]=latest_evaluation_[i];
        out->shadow_only=probe_count_!=0;
#if defined(FLIGHT_M3_FULL_RATE_AIDING)
        out->intermediate_written = intermediate_written_;
#endif
        *done=true; cancel(); return kfg::kOk;
    }
#if defined(FLIGHT_M3_FULL_RATE_AIDING)
    /* Pending observations at this boundary were handled above. Keep
     * replacement checkpoints private until the entire candidate commits. */
    if (probe_count_ == 0u && shadow.atCovarianceBoundary()) {
        const auto previous = intermediate_written_ == 0u ? base_time_ :
            out->intermediate[(intermediate_written_ - 1u) % kReplayIntermediateSlots].sample_time_us;
        if (time_ - previous >= kReplayIntermediateIntervalUs) {
            auto &slot = out->intermediate[intermediate_written_ % kReplayIntermediateSlots];
            const auto result = shadow.saveCheckpoint(&slot, revision_, origin_, state_, time_, sequence_);
            if (result != kfg::kOk)
                return result;
            ++intermediate_written_;
        }
    }
#endif
    /* Search by physical epoch each slice; the IMU ring may advance between
     * calls, so a saved logical ring index would silently select a new slot. */
    std::uint32_t index=0;
    std::uint64_t t=0;
    if(!h.nextImuAfter(time_,&index,&t))
        return replayClockFault(ReplayClockFault::kMissingNextImu);
    const auto &s=h.imuSlot(index);
    if(t>target || t-time_!=s.dt_us)
        return replayClockFault(ReplayClockFault::kDiscontinuousImu);
    increment_.dt=s.dt_us*1e-6;
    increment_.dtheta=kfg::vec3(s.dtheta[0],s.dtheta[1],s.dtheta[2]);
    increment_.dvel=kfg::vec3(s.dvel[0],s.dvel[1],s.dvel[2]);
    auto result=shadow.propagate(increment_, false);
    if(result!=kfg::kOk) return result;
#if defined(FLIGHT_M3_COST_PROBE)
    ++m3_cursor_probe[6];
#endif
    time_=t; sequence_=s.sequence; return kfg::kOk;
}

kfg::Status ReplayEngine::commit(kfg::QuadCore &active, const ReplayCandidate &candidate,
                                 std::uint32_t current_fusion_revision,
                                 std::uint32_t last_imu_sequence) {
    if (candidate.shadow_only || candidate.base_fusion_revision != current_fusion_revision) {
        return kfg::kErrArgument; /* stale candidate: a newer commit happened */
    }
    /* Spec 05 §5.3 step 4: the candidate targets a completed boundary that may
     * be behind the newest IMU. The caller propagates the active core forward
     * from that boundary before the next publish, so no rewind can escape. */
    (void)last_imu_sequence;
    return active.restoreCheckpoint(candidate.checkpoint);
}

} // namespace ins
