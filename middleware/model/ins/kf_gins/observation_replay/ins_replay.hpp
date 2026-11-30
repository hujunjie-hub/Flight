/*
 * M3 INS history, observation journal and shadow replay.
 *
 * Owner: Agent B.  Authority: spec 05 §5.2/§5.3 (fixed-lag history, journal,
 * checkpoint and P4 atomic commit) and spec 07 §6.4 (memory).
 *
 * Design boundaries:
 *   - The active filter state is written by the prediction path only.  This
 *     module never mutates an active QuadCore: it restores a checkpoint into a
 *     separate shadow core, replays, and hands the candidate back for the
 *     caller to commit at an IMU boundary.
 *   - Observations enter one journal; the arrival queue and the processed
 *     index reference the same slot (no second payload copy).
 *   - A replayed observation is applied at most once, in deterministic
 *     (sample_time, source_id, source_sequence, kind) order.
 *
 * Memory (spec 07 §6.4, reduced by CR M3-MEM-01): 128 x 32 B IMU slots,
 * 12 x 2304 B checkpoints,
 * 32 x 320 B journal slots. The rings are static members: no heap.
 */

#ifndef INS_REPLAY_HPP
#define INS_REPLAY_HPP

#include <cstddef>
#include <cstdint>

#include "kfgins/quad_core.hpp"

namespace ins {

#if defined(FLIGHT_M3_BENCH_ALL_AIDING) || defined(FLIGHT_M3_FULL_RATE_AIDING)
/* The four full-rate streams use the larger fixed history during measurement.
 * The default target keeps the reduced arena. */
constexpr std::uint32_t kImuSlots = 256u;
constexpr std::uint32_t kCheckpointSlots = 24u;
/* Bench four-source profile: 200 observation records/s over a 240 ms replay
 * horizon plus deferred/pending records can approach the old 64-slot ring and
 * produce a transient kJournalFull push reject (H723 2026-11-29: 2 rejects in
 * 300 s). 128 slots (41 KB, bench RAM still inside the 320 KB region) gives
 * ~640 ms of journal headroom; production keeps 32 slots. */
constexpr std::uint32_t kJournalSlots = 128u;
#else
constexpr std::uint32_t kImuSlots = 128u;
constexpr std::uint32_t kCheckpointSlots = 12u;
constexpr std::uint32_t kJournalSlots = 32u;
#endif
constexpr std::uint32_t kJournalSlotBytes = 320u;
constexpr std::uint64_t kMaxObservationAgeUs = 20000u;
constexpr std::uint64_t kCheckpointIntervalUs = 8000u;

/* Fixed 32-byte IMU slot: six float increments + dt_us + sequence.  The sample
 * time is reconstructed from the ring base time (spec 07 §6.4). */
struct ImuSlot {
    float dtheta[3];
    float dvel[3];
    std::uint32_t dt_us;
    std::uint32_t sequence;
};

enum class ObservationKind : std::uint16_t {
    kGnssPosition = 1,
    kGnssVelocity = 2,
    kBaroHeight = 3,
    kMagHeading = 4
};

enum class ObservationResult : std::int32_t {
    kAccepted = 0,
    kRejectedNis = 1,
    kRejectedRange = 2,
    kRejectedStale = 3,
    kRejectedVersion = 4
};

struct ObservationId {
    std::uint64_t boot_id;
    std::uint32_t source_id;
    std::uint32_t source_sequence;
    ObservationKind kind;
    std::uint16_t reserved;
};

/* One journal record.  'payload' holds the standardized observation in the
 * same units the estimator consumes; it is never re-parsed from the wire. */
struct ObservationRecord {
    ObservationId id;
    std::uint64_t sample_time_us;
    std::uint64_t pending_since_us; /* Zero after the job evaluates this record. */
    std::uint32_t policy_epoch;
    std::uint32_t noise_profile;
    std::uint32_t calibration_version;
    std::uint32_t mapping_epoch;
    std::uint32_t journal_sequence;
    ObservationResult result;
    /* Payload: interpreted by 'kind'.
     *   GNSS position : a = blh, b = std
     *   GNSS velocity : a = velocity NED, b = std, omega = body rate
     *   Baro height   : a(0) = relative height, b(0) = std
     */
    double a[3];
    double b[3];
    double omega[3];
};

struct PendingReplay {
    std::uint64_t earliest_sample_us = UINT64_MAX;
    std::uint64_t latest_sample_us = 0u;
    std::uint64_t earliest_arrival_us = UINT64_MAX;
};

enum class AcceptStatus {
    kAccepted = 0,
    kDuplicate = 1,
    kTooOld = 2,
    kJournalFull = 3,
    kInvalidArgument = 4
};

struct ObservationEvaluation {
    std::uint32_t source_id=0, source_sequence=0, policy_epoch=0;
    std::uint64_t sample_time_us=0;
    bool accepted=false;
};
#if defined(FLIGHT_M3_COST_PROBE)
enum class VelocityEvaluation : std::uint8_t { kNotEvaluated, kAccepted, kRejected };
struct PendingVelocityEvaluation {
    std::uint32_t journal_sequence;
    VelocityEvaluation outcome;
};
#endif
#if defined(FLIGHT_M3_FULL_RATE_AIDING)
constexpr unsigned kReplayIntermediateSlots = 4u;
constexpr std::uint64_t kReplayIntermediateIntervalUs = 20000u;
#endif

/* Candidate handed back by the replay; the caller owns the commit decision. */
struct ReplayCandidate {
    kfg::QuadCheckpoint checkpoint; /* resulting state at the target boundary */
    std::uint32_t base_fusion_revision;
    std::uint32_t journal_high_watermark;
    std::uint32_t applied_observations;
    std::uint32_t target_imu_sequence;
    std::uint64_t accepted_sample_time_us[4]; /* per observation kind, internal */
    ObservationEvaluation latest_evaluation[4];
    bool shadow_only=false; /* Probe candidates can never be committed. */
#if defined(FLIGHT_M3_FULL_RATE_AIDING)
    kfg::QuadCheckpoint intermediate[kReplayIntermediateSlots];
    unsigned intermediate_written = 0u;
#endif
#if defined(FLIGHT_M3_COST_PROBE)
    PendingVelocityEvaluation pending_velocity[kJournalSlots]{};
#endif
};

class InsHistory {
public:
    InsHistory();

    void reset();

    /* IMU ring.  Returns false when the ring is full (the caller must keep
     * propagating and count the overwrite; the ring never grows). */
    bool pushImu(std::uint64_t sample_time_us, const kfg::ImuIncrement &increment,
                 std::uint32_t sequence);

    /* Checkpoint ring on a delta_x = 0 boundary. */
    bool pushCheckpoint(const kfg::QuadCheckpoint &checkpoint);
    bool pushCheckpoint(const kfg::QuadCore &core, std::uint32_t fusion_revision,
                        std::uint32_t origin_id, std::uint32_t state_epoch,
                        std::uint64_t sample_time_us, std::uint32_t imu_sequence);

    /* Journal insertion with validation and de-duplication.  A rejected
     * observation is not stored: this is the arrival-side gate (age, epoch,
     * payload validity).  'now_us' is the arrival time used only for age.
     * 'max_age_us' is the producer-declared event TTL for this source: an
     * EXTERNAL_MAPPED observation (GNSS) reaches the FCU after the receiver
     * Output Delay, so its intrinsic event age already exceeds the 20 ms
     * native-sample budget. The TTL is per source (spec 05 section 11 /
     * CR-GNSS-TIME-01), never a second private 20 ms gate for every source. */
    AcceptStatus acceptObservation(const ObservationRecord &observation, std::uint64_t arrival_us,
                                   std::uint32_t current_policy_epoch,
                                   std::uint32_t current_mapping_epoch,
                                   std::uint32_t max_age_us = kMaxObservationAgeUs);

    std::uint32_t imuCount() const { return imu_count_; }
    std::uint32_t checkpointCount() const { return checkpoint_count_; }
    std::uint32_t journalCount() const { return journal_count_; }
    std::uint32_t journalHighWatermark() const { return journal_sequence_; }

    /* Logical index: 0 is the oldest retained entry, count-1 the newest. */
    const ImuSlot &imuSlot(std::uint32_t index) const;
    std::uint64_t imuSampleTime(std::uint32_t index) const;
    std::uint32_t imuSequence(std::uint32_t index) const;

    /* Slot index as returned by findCheckpoint(). */
    const kfg::QuadCheckpoint &checkpoint(std::uint32_t index) const;
    const ObservationRecord &journal(std::uint32_t index) const;

    /* Most recent checkpoint whose sample time is <= 'sample_time_us'.  The
     * search is O(1) through the generation ring (spec 05 §5.3 step 5). */
    bool findCheckpoint(std::uint64_t sample_time_us, std::uint32_t *index) const;
    void invalidateAfter(std::uint64_t correction_start_us, std::uint32_t revision);
#if defined(FLIGHT_M3_BENCH_ALL_AIDING)
    /* Bench data-completeness profile (CR M3-BENCH-REPLAY-EPOCH-01): a pending
     * observation whose epoch cannot be served from any retained checkpoint is
     * normalised once to 'minimum_sample_time_us' instead of being evicted.
     * The record is flagged (ObservationId::reserved) so a second attempt
     * falls through to the normal bounded retry/failure path. The observation
     * payload is unchanged; only the bench replay epoch is normalised. */
    static constexpr std::uint16_t kBenchEpochNormalised = 0x8000u;
    std::uint32_t normalizePendingSampleTimesOnce(std::uint64_t minimum_sample_time_us);
#endif
    /* Reclaim committed observations preceding every replayable checkpoint.
     * Call only while no replay cursor indexes the journal. */
    void retireJournal(std::uint64_t minimum_checkpoint_us = 0u);
    void discardJournalFrom(std::uint32_t first_sequence);
    /* Mark or remove pending records covered by the job. Records after
     * the target retain their original arrival time and deadline. */
    PendingReplay finishReplayThrough(std::uint64_t target_us, bool committed,
                                      std::uint64_t discard_arrivals_through_us = UINT64_MAX);
    bool nearestImuTime(std::uint64_t raw_time_us, std::uint64_t *boundary_us) const;
    bool nextImuAfter(std::uint64_t time_us, std::uint32_t *index,
                      std::uint64_t *sample_time_us) const;

private:
    static constexpr std::uint32_t kImuTimeStride = 16u;
    static_assert(kImuSlots % kImuTimeStride == 0u, "IMU time index must fit the ring");
    void advanceCheckpoint();
    bool hasObservation(const ObservationId &id, std::uint64_t sample_time_us) const;

    ImuSlot imu_[kImuSlots];
    /* Keep one absolute epoch per physical block. Other times are reconstructed
     * from at most one block of stored dt_us, including across ring wrap. */
    std::uint64_t imu_anchor_time_us_[kImuSlots / kImuTimeStride];
    std::uint64_t imu_base_time_us_;
    std::uint64_t imu_newest_time_us_;
    std::uint32_t imu_head_;
    std::uint32_t imu_count_;

    kfg::QuadCheckpoint checkpoints_[kCheckpointSlots];
    std::uint32_t checkpoint_head_;
    std::uint32_t checkpoint_count_;

    ObservationRecord journal_[kJournalSlots];
    std::uint32_t journal_head_;
    std::uint32_t journal_count_;
    std::uint32_t journal_sequence_;
};

class ReplayEngine {
public:
    ReplayEngine();

    /* Replays every journal observation inside (checkpoint_time, target_time]
     * on top of the checkpoint into 'shadow', propagating the stored IMU
     * increments in between.  The caller passes the fusion revision the
     * candidate is based on; the active filter is not touched at all. */
    kfg::Status replay(const InsHistory &history, std::uint32_t checkpoint_index,
                       std::uint64_t target_time_us, std::uint32_t target_imu_sequence,
                       std::uint32_t base_fusion_revision, kfg::QuadCore &shadow,
                       ReplayCandidate *candidate) const;

    /* Commits a candidate into 'active' when the candidate target is the last
     * completed IMU boundary and the fusion revision still matches. */
    kfg::Status commit(kfg::QuadCore &active, const ReplayCandidate &candidate,
                       std::uint32_t current_fusion_revision, std::uint32_t last_imu_sequence);

    static bool observationBefore(const ObservationRecord &lhs, const ObservationRecord &rhs);
};

/* Resumable shadow cursor. The owner pins journal retirement while active.
 * New records are merged ahead of the cursor or request a restart when their
 * epoch was already replayed. One step performs one propagation or update. */
class ReplayCursor {
public:
    kfg::Status begin(const InsHistory &history, std::uint32_t checkpoint_index,
                      std::uint32_t revision, kfg::QuadCore &shadow,
                      const ObservationRecord *probes=nullptr, unsigned probe_count=0,
                      std::uint64_t target_time=UINT64_MAX);
    /* 'allow_complete=false' keeps the cursor resumable when it reaches the
     * target mid-interval; the caller completes only on a covariance boundary
     * so the candidate target is the last committed IMU boundary. */
    kfg::Status step(const InsHistory &history, std::uint64_t target_time,
                     std::uint32_t target_sequence, kfg::QuadCore &shadow,
                     ReplayCandidate *candidate, bool *done,
                     bool allow_complete=true);
    void cancel() { active_ = false; restart_required_ = false; }
    bool active() const { return active_; }
    bool restartRequired() const { return restart_required_; }
    std::uint64_t baseTime() const { return base_time_; }
    /* Current replayed epoch; the serialized owner uses it to tell whether the
     * cursor already sits on the replay target (commit-boundary check). */
    std::uint64_t replayTimeUs() const { return time_; }
#if defined(FLIGHT_M3_COST_PROBE)
    /* TEMPORARY H723 bring-up diagnostics (see ins_replay.cpp). */
    std::uint32_t probeCount() const { return count_; }
    std::uint32_t probeNext() const { return next_; }
#endif
private:
#if defined(FLIGHT_M3_FULL_RATE_AIDING)
    unsigned intermediate_written_ = 0u;
#endif
    bool restart_required_ = false;
    const ObservationRecord &record(const InsHistory &h,unsigned index) const {
        return index<kJournalSlots ? h.journal(index) : probes_[index-kJournalSlots];
    }
    static_assert(kJournalSlots + 2u <= UINT8_MAX + 1u, "Replay slot index must fit");
    std::uint8_t order_[kJournalSlots+2]{};
    /* IMU endpoint in microseconds relative to base_time_. Absolute epochs
     * stay 64-bit in the journal and checkpoints. */
    std::uint32_t quantized_offset_us_[kJournalSlots+2]{};
    ObservationRecord probes_[2]{};
    unsigned probe_count_=0;
    ObservationEvaluation latest_evaluation_[4]{};
#if defined(FLIGHT_M3_COST_PROBE)
    PendingVelocityEvaluation pending_velocity_[kJournalSlots]{};
#endif
    std::uint64_t accepted_[4]{};
    std::uint32_t count_=0, next_=0, applied_=0, revision_=0, watermark_=0;
    std::uint32_t sequence_=0, origin_=0, state_=0;
    std::uint64_t base_time_=0, time_=0;
    kfg::ImuIncrement increment_{};
    bool active_=false;
};

} // namespace ins

#endif // INS_REPLAY_HPP
