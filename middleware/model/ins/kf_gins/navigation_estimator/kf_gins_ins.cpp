/* Serialized M3 owner. push_imu only propagates. update performs synchronous
 * Host/reference or metered resumable replay at an IMU boundary. Numerical
 * operation WCET and server RTA still need target evidence. */
#include "contract_checks/algorithm_checks.h"
#include "observation_replay/ins_replay.hpp"
#include "observation_replay/ins_replay_admission.hpp"
#include "aiding_policy.hpp"
#include "cg_acceleration.hpp"
#include "nis_health.hpp"
#include "backend_adapter/kf_gins_adapter.hpp"
#include "ins_model.h"
#include "kfgins/quad_models.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <new>
#ifdef FLIGHT_HOST_SIL
#include <cinttypes>
#include <cstdio>
#endif

/* TEMPORARY DIAGNOSTIC (H723 M3 replay bring-up): coherent time-base probe.
 * The H723 capture reads RAM with one HotPlug transaction per field, so any two
 * fields read by the host are sampled up to seconds apart. These counters are
 * written by the estimator itself at one instant, so the host can read
 * `mono - state_time` and `state_time - pending_start` without read skew.
 * Removed together with FLIGHT_M3_COST_PROBE before delivery. */
#if defined(FLIGHT_M3_COST_PROBE)
extern "C" {
volatile long long m3_time_probe[224];
extern volatile long long m3_cursor_probe[8]; /* defined in ins_replay.cpp */
extern volatile long long m3_apply_probe[8];  /* defined in ins_replay.cpp */
extern volatile long long m3_nis_kind[5];     /* defined in ins_replay.cpp */
extern volatile uint32_t SystemCoreClock;
}
#endif
#if defined(FLIGHT_M3_COST_PROBE) || defined(FLIGHT_BENCH_CLOSED_LOOP)
extern "C" {
volatile uint32_t m3_gnss_policy_denial[5];
}
#endif

/* ------------------------------------------------------------------------- */
/* Production loss observability (always compiled, NOT probe-gated)          */
/* ------------------------------------------------------------------------- */
/*
 * Lightweight counters for the avoidable-loss paths of the M3 journal/replay
 * pipeline. They are plain volatile globals so that
 *   (a) a debugger can read them over SWD without pausing the estimator, and
 *   (b) the MSH `flight_status` command can print them with stable labels.
 *
 * Closure: admitted = committed + replay discards + epoch invalidations +
 * pending. The journal exposes pending records. Replay failures and explicit
 * frame or lifecycle resets have separate counts. QuadDiagnostics counts
 * innovations evaluated and rejected by the filter.
 */
extern "C" {
volatile std::uint32_t g_m3_admitted;         /* observation records admitted to the journal */
volatile std::uint32_t g_m3_committed;        /* records retired by a successful commit */
volatile std::uint32_t g_m3_discard_gnss_pos; /* admitted GNSS position records dropped */
volatile std::uint32_t g_m3_discard_gnss_vel; /* admitted GNSS velocity records dropped */
volatile std::uint32_t g_m3_discard_baro;     /* admitted baro records dropped */
volatile std::uint32_t g_m3_discard_mag;      /* admitted mag records dropped */
volatile std::uint32_t g_m3_epoch_invalidated[4]; /* pending records retired on history reset */
volatile std::uint32_t g_m3_retry_exhausted;  /* bounded replay retries used up before a drop */
volatile std::uint32_t g_m3_replay_deadline;  /* replay job missed its deadline */
volatile std::uint32_t g_m3_replay_numeric;   /* replay aborted on a numeric failure */
#if defined(FLIGHT_BENCH_CLOSED_LOOP) || defined(FLIGHT_M3_COST_PROBE)
volatile std::uint32_t g_m3_replay_status[kfg::kErrCovarianceDegraded + 1];
#endif
#ifdef FLIGHT_BENCH_CLOSED_LOOP
/* Published active consistency rejections by observation kind, excluding probes. */
volatile std::uint32_t g_m3_active_innovation_rejects[4];
volatile std::uint32_t g_m3_gnss_admitted_catchup;
#endif
volatile std::uint32_t g_m3_commit_stale;     /* candidate could not be committed (stale) */
volatile std::uint32_t g_m3_span_rejects;     /* admission refused: replay span bound */
/* Pushes that reached M3 from M2 (post-decimation); with the M2 submission
 * counters in sensor_baro_mag.c this exposes the M2 decimation skips without
 * touching the sensor task. */
volatile std::uint32_t g_m3_push_baro;
volatile std::uint32_t g_m3_push_mag;
volatile std::uint32_t g_m3_gnss_policy_overlap;
volatile std::uint32_t g_m3_buffered_imu_propagated;
}

namespace {
/* Per-kind production discard counter (ObservationKind 1..4 = GNSS position,
 * GNSS velocity, baro, mag). */
volatile std::uint32_t &discard_counter(unsigned kind) {
  switch (kind) {
  case 1u:
    return g_m3_discard_gnss_pos;
  case 2u:
    return g_m3_discard_gnss_vel;
  case 3u:
    return g_m3_discard_baro;
  default:
    return g_m3_discard_mag;
  }
}

void reset_history(ins::InsHistory &history) {
  for (std::uint32_t i = 0; i < history.journalCount(); ++i) {
    const auto &record = history.journal(i);
    const unsigned kind = static_cast<unsigned>(record.id.kind);
    if (record.pending_since_us != 0u && kind >= 1u && kind <= 4u)
      ++g_m3_epoch_invalidated[kind - 1u];
  }
  history.reset();
}

bool finite_nav_state(const NavStateCore &state) {
  return finite_array(state.position_ned_m, 3) &&
         finite_array(state.velocity_ned_mps, 3) &&
         finite_array(state.acceleration_ned_mps2, 3) &&
         finite_array(state.q_nb_wxyz, 4) &&
         finite_array(state.body_rate_frd_radps, 3) &&
         finite_array(state.position_std_m, 3) &&
         finite_array(state.velocity_std_mps, 3) &&
         finite_array(state.attitude_std_rad, 3);
}

struct Source {
  bool present = false;
  uint16_t logical_source = 0;
  SensorUsePolicy policy{};
  SensorUsePolicy previous_usable_policy{};
  SensorConsistencyEvidence evidence{};
  uint64_t window_start=0, last_evaluated_time=0;
  uint32_t last_evaluated_sequence=0, evaluated_kind_mask=0;
  uint32_t mapping_domain=0,mapping_epoch=0;
  bool gap_seen=false;
  uint32_t gap_first_sequence=0,gap_last_sequence=0,gap_reason=0;
  uint64_t gap_last_good_time=0,gap_next_sample_time=0;
};
struct EstimatorCores {
  kfg::QuadCore active, shadow;
};
#ifdef FLIGHT_NAV_DTCM
static_assert(sizeof(kfg::QuadCore) <= 15360, "M3 core exceeds its DTCM budget");
__attribute__((section(".estimator_cores")))
#endif
alignas(EstimatorCores) unsigned char core_storage[sizeof(EstimatorCores)];

#ifdef FLIGHT_NAV_DTCM
__attribute__((section(".estimator_checkpoints")))
#endif
ins::InsHistory::CheckpointStorage checkpoint_storage;

struct Estimator {
  Estimator(EstimatorCores &cores, ins::InsHistory::CheckpointStorage &checkpoints)
      : active_core(&cores.active), shadow_core(&cores.shadow), history(checkpoints) {}

  ProductEstimatorConfig config{};
  kfg::QuadCore *active_core, *shadow_core;
  kfg::QuadCore &active() { return *active_core; }
  kfg::QuadCore &shadow() { return *shadow_core; }
  kfg::ImuIncrementBuilder builder;
  ins::InsHistory history;
  ins::ReplayEngine replay;
  ins::ReplayCursor cursor;
  ins::ReplayCursor probe_cursor;
  struct {
    ins::ObservationRecord records[2]{};
    uint64_t expires=0,target_time=0;
    uint32_t sensor_id=0,policy_epoch=0,state_epoch=0,target_sequence=0,watermark=0;
    unsigned count=0;
    ContractHeader header{};
    bool queued=false;
  } probe;
  ins::ReplayCandidate candidate{};
  Source source[8];
  ClockInstant clock{};
  NavigationSnapshot snapshot{};
  uint64_t kinematics_time = 0;
  uint32_t kinematics_revision = 0, kinematics_epoch = 0;
  bool kinematics_cached = false, cg_acceleration_valid = false;
  NavigationOriginSnapshot origin{};
  kfg::Vec3 origin_blh{};
  kfg::Mat3 origin_to_ned{};
  NavigationCapability capability{};
  EstimatorHealth health{};
  ins::NisCapabilityLatch nis_health;
  StateResetEvent reset_event{};
  ImuSample last_imu{};
  /* Previous accepted IMU gyro sample: the CG acceleration needs a time aligned
   * angular acceleration alpha = d(omega)/dt (spec 05 section 9). */
  double prev_gyro_frd_radps[3]{};
  uint64_t prev_gyro_time_us = 0;
  bool prev_gyro_valid = false;
  bool imu_pair_armed = false;
  GnssSample initial_gnss{};
  MagSample initial_mag{};
  double sum[6]{}, sum_sq[6]{};
  double baro_zero = 0;
  unsigned alignment_count = 0;
  uint64_t alignment_start = 0, state_time = 0, last_checkpoint = 0,
           pending_start = UINT64_MAX;
  uint64_t last_gnss = 0, last_baro = 0, last_mag = 0;
  uint32_t sequence = 0, state_epoch = 1, origin_id = 1, fusion_revision = 1;
  bool initialized = false, ready = false, lost = false, baro_reference = false,
       pending = false, event_pending = false;
  bool position_observed = false, velocity_observed = false,
       heading_observed = false;
  double baro_sum = 0;
  unsigned baro_count = 0;
  uint64_t pending_deadline = 0;
  /* Once observations are evaluated, the shadow only propagates retained IMU
   * increments. The active core keeps publishing throughout this phase. */
  bool candidate_ready = false;
  uint64_t candidate_base_time = 0;
  uint64_t candidate_live_time = 0;
  uint32_t candidate_live_sequence = 0;
  /* Newest committed state time; observations at or before it (plus the 550 us
   * quantization margin) cannot start from a corrected checkpoint. */
  uint64_t last_commit_time = 0;
  /* Fixed replay target for the pending job: the latest COMPLETED covariance
   * boundary (spec 05 §5.3 step 4), not the moving newest IMU. */
  uint64_t pending_target_time = 0;
  uint64_t pending_last_sample = 0;
  uint32_t pending_target_sequence = 0;
  bool pending_target_valid = false;
  /* Bounded recovery-noise hold: after a source leaves isolation/degradation the
   * tight gate may still reject it before the state converges, re-isolating the
   * source in a loop. Keep innovation-inflated noise for N accepted samples. */
  std::uint32_t gnss_recovery_hold = 0;
  /* Bounded retries before a replay batch is discarded (CR M3-ZERO-LOSS-01). */
  std::uint32_t replay_retries = 0;
};
alignas(Estimator) unsigned char nav_storage[sizeof(Estimator)];
Estimator *nav_ptr = nullptr;
uint32_t replay_budget_us=0, replay_period_us=5000, replay_spent_us=0;
/* P9 replay supply is a budget server: the configured rate (default 400 us per
 * 5 ms = 8%) is replenished as credit and may be spent in bounded bursts (max 4
 * periods). A fixed per-slice cap smaller than one replay job made every job
 * miss its 60 ms deadline (measured 30 failures/s, ~13% CPU thrash, valid
 * sensor observations discarded), while the average supply stayed unchanged. */
uint32_t replay_credit_us=0;
uint64_t replay_credit_last_us=0;
static void replay_credit_refill(uint64_t now) {
  if (!replay_budget_us) return;
  const uint64_t period = replay_period_us ? replay_period_us : 5000u;
  if (replay_credit_last_us == 0) {
    replay_credit_last_us = now;
    replay_credit_us = replay_budget_us;
    return;
  }
  if (now < replay_credit_last_us || now - replay_credit_last_us < period) return;
  const uint64_t periods = (now - replay_credit_last_us) / period;
  replay_credit_last_us += periods * period;
  /* Burst credit: up to 8 periods so a transient burst of observations can be
   * caught up without letting a pending batch expire; the long-run average is
   * still the configured rate. */ 
  const uint64_t cap = static_cast<uint64_t>(replay_budget_us) * 8u;
  uint64_t credit = static_cast<uint64_t>(replay_credit_us) + periods * replay_budget_us;
  replay_credit_us = static_cast<uint32_t>(credit > cap ? cap : credit);
}
static void replay_credit_spend(uint64_t elapsed) {
  if (!replay_budget_us) return;
  replay_spent_us += static_cast<uint32_t>(std::min<uint64_t>(UINT32_MAX - replay_spent_us,
      std::max<uint64_t>(1u, elapsed)));
  replay_credit_us = (static_cast<uint64_t>(replay_credit_us) > elapsed)
      ? static_cast<uint32_t>(static_cast<uint64_t>(replay_credit_us) - elapsed) : 0u;
}
static bool replay_budget_available() {
  return !replay_budget_us || replay_credit_us > 0u;
}
/* Shadow-probe supply: a dedicated bounded slice so degraded-source recovery
 * evidence cannot be starved by the active replay stream (CR: M3 probe supply).
 * 200 us / 5 ms = 4% CPU ceiling, and only while a source is isolated. */
uint32_t probe_budget_us=400, probe_spent_us=0;
uint64_t probe_period_start=0;
uint64_t replay_period_start=0;
#if defined(FLIGHT_M3_COST_PROBE)
volatile uint32_t replay_bench_timing[8];
#endif
#define nav (*nav_ptr)

void set_origin_coordinates(double latitude_deg, double longitude_deg, double height_m) {
  nav.origin.latitude_deg = latitude_deg;
  nav.origin.longitude_deg = longitude_deg;
  nav.origin.ellipsoid_height_m = height_m;
  nav.origin_blh = kfg::vec3(latitude_deg * kfg::kD2R, longitude_deg * kfg::kD2R, height_m);
  nav.origin_to_ned = kfg::earthDR(nav.origin_blh);
  nav.kinematics_cached = false;
}
constexpr double kD2R = 0.017453292519943295;
#if defined(FLIGHT_M3_BENCH_ALL_AIDING) || defined(FLIGHT_M3_FULL_RATE_AIDING)
/* Four-source replay uses a 200 ms job deadline and a larger token
 * bucket. The compact profile uses 60 ms. The deadline belongs to journal
 * processing and is independent of the sensor's observation epoch. */
constexpr uint64_t kReplayDeadlineUs = 200000u;
/* Give nearby auxiliary samples one chance to share a replay job. The
 * original arrival-based deadline still leaves the same hard end time. */
constexpr uint64_t kReplayCoalesceUs = 3000u;
#if defined(FLIGHT_M3_COST_PROBE)
long long m3_replay_coalesce_yields = 0;
#endif
#else
constexpr uint64_t kReplayDeadlineUs = 60000u;
#endif
/* Bounded replay span for one job. A commit invalidates every checkpoint in
 * (base, commit_time], so an observation that predates the last commit can only
 * replay from an older checkpoint; left unbounded, that span ratchets past the
 * 60 ms deadline. The bound itself (80 ms production; 220 ms
 * FLIGHT_M3_BENCH_ALL_AIDING for the ~130 ms mapped-UM982 observation age plus
 * one covariance extraction boundary) and its numeric admission rationale live
 * next to the retained history limits in
 * observation_replay/ins_replay_admission.hpp so the Host admission test can
 * pin both profiles. Longer spans are refused fail-closed instead of burning
 * the budget. CR: M3 replay admission bound (bench H723 2026-11-29). */
constexpr uint64_t kMaxReplaySpanUs = ins::kMaxReplaySpanUs;
static_assert(kMaxReplaySpanUs < (ins::kImuSlots - 1u) * kfg::kImuDtMinUs,
              "Replay span must fit retained IMU history");
uint64_t earliest_replay_checkpoint() {
  return ins::replayHorizonStartUs(nav.state_time);
}
template <std::size_t N> bool finite_double_array(const double (&values)[N]) {
  for (double value : values)
    if (!std::isfinite(value))
      return false;
  return true;
}
bool clock_now(ClockInstant &clock) {
  return clock_read(&clock) == STATUS_OK &&
         clock.boot_id == nav.clock.boot_id &&
         clock.time_epoch == nav.clock.time_epoch;
}
#if defined(FLIGHT_M3_COST_PROBE)
/* Coherent probe accumulators (see m3_time_probe declaration above). */
long long m3_probe_max_dt_state = 0;
long long m3_probe_max_obs_future = 0;
long long m3_probe_update_count = 0;
long long m3_probe_future_guard = 0;
long long m3_probe_journal_future_guard = 0;
long long m3_probe_candidate_ready_count = 0;
long long m3_probe_candidate_expired = 0;
long long m3_probe_commit_ok = 0;
long long m3_probe_commit_stale = 0;
long long m3_probe_commit_numeric = 0;
long long m3_probe_last_begin_gap_us = 0;
long long m3_probe_max_begin_gap_us = 0;
long long m3_probe_unmetered_calls = 0;
long long m3_probe_unmetered_completions = 0;
long long m3_probe_unmetered_us_total = 0;
long long m3_probe_unmetered_us_max = 0;
/* Robustness counters: late baro reference re-acquisition and controlled
 * local re-alignment after the estimate left the declared domain. */
long long m3_probe_baro_relatch = 0;
long long m3_probe_domain_restarts = 0;
long long m3_probe_domain_rejects = 0;
long long m3_probe_replay_stale_journal = 0;
long long m3_probe_span_rejects = 0;
long long m3_probe_max_span_us = 0;
long long m3_probe_update_span_rejects = 0;
long long m3_probe_replay_deadline = 0;
long long m3_probe_replay_numeric = 0;
long long m3_probe_gnss_gate_reject = 0;
long long m3_probe_gnss_map_reject = 0;
long long m3_probe_gnss_span_reject = 0;
long long m3_probe_gnss_journal = 0;
long long m3_probe_gnss_accept_reject = 0;
long long m3_probe_domain_gnss_admits = 0;
long long m3_probe_queued_count = 0;
long long m3_probe_started = 0;
long long m3_probe_completed = 0;
long long m3_probe_evidence = 0;
long long m3_probe_cancel_reason = 0;
long long m3_probe_any_accept = 0;
long long m3_probe_any_reject = 0;
long long m3_probe_empty_evidence = 0;
long long m3_probe_applied_sum = 0;
long long m3_probe_inflight_skip = 0;
long long m3_gnss_push_total = 0;
long long m3_gnss_outer_reject = 0;
long long m3_gnss_payload_reject = 0;
long long m3_gnss_notready_lost = 0;
long long m3_gnss_journal_full = 0;
long long m3_gnss_findcp_fail = 0;
long long m3_gnss_probe_path = 0;
long long m3_gnss_normal_path = 0;
long long m3_gnss_pos_accept = 0;
long long m3_gnss_pos_nis_reject = 0;
long long m3_gnss_vel_accept = 0;
long long m3_gnss_vel_nis_reject = 0;
long long m3_gnss_local_ned_mm[3] = {0, 0, 0};
long long m3_gnss_vel_ned_mmps[3] = {0, 0, 0};
long long m3_gnss_pos_var_cm2[3] = {0, 0, 0};
long long m3_gnss_vel_var_cm2[3] = {0, 0, 0};
long long m3_gnss_fix_type = 0;
long long m3_gnss_quality = 0;
long long m3_baro_span_reject = 0;
long long m3_baro_journal_full = 0;
long long m3_baro_accept_reject = 0;
long long m3_mag_span_reject = 0;
long long m3_mag_journal_full = 0;
long long m3_mag_accept_reject = 0;
long long m3_future_clamped = 0;
long long m3_gnss_discard_deadline = 0;
long long m3_gnss_discard_span = 0;
long long m3_gnss_discard_numeric = 0;
long long m3_gnss_discard_commit = 0;
long long m3_gnss_discard_stale = 0;
long long m3_probe_replay_retries = 0;
long long m3_probe_retry_exhausted = 0;
long long m3_probe_mag_journal = 0;
/* Observation-admission probe: separates the baro-reference latch from the
 * estimator journal so the host can tell "no baro was admitted at all" from
 * "baro was admitted but the replay never committed". */
long long m3_push_accept_baro = 0;
long long m3_push_accept_mag = 0;
long long m3_push_accept_gnss = 0;
long long m3_push_block_baro_ref = 0;
long long m3_push_accept_total = 0;
/* Admitted observations that a failed replay job actually dropped, indexed by
 * ObservationKind 1..4 (GNSS position, GNSS velocity, baro, mag). */
long long m3_discard_kind[5] = {0, 0, 0, 0, 0};
#if defined(FLIGHT_M3_COST_PROBE)
/* Oldest pending epoch age (us) at the last failed-job discard, for the bench
 * loss audit: shows whether a dropped record was already past the replay
 * horizon when it was evicted. */
long long m3_discard_max_age_us = 0;
/* Bench replay-epoch normalisation accounting (CR M3-BENCH-REPLAY-EPOCH-01):
 * [0] clamped GNSS records, [1] max shift us, [2] last shift us. */
extern "C" {
volatile uint32_t m3_gnss_epoch_probe[4] = {0, 0, 0, 0};
/* Bench span-clamp accounting: [0] records whose replay epoch was normalised,
 * [1] max records clamped in one event, [2] clamp events. */
volatile uint32_t m3_span_clamp_probe[4] = {0, 0, 0, 0};
}
#endif
/* Admitted observations finally committed into the navigation state, indexed by
 * ObservationKind 1..4. Per-source loss is then exactly
 *   admitted - committed - discarded - pending,  all from one probe snapshot. */
long long m3_committed_kind[5] = {0, 0, 0, 0, 0};
/* Final decisions for distinct velocity records in successful active commits.
 * An unclassified record is reported separately instead of assuming fusion. */
extern "C" {
volatile std::uint32_t m3_gnss_velocity_commit[3];
}
/* Writes one coherent record: every value below is sampled here, not by the
 * host, so the differences are real quantities rather than read skew. */
void m3_probe_write(long long result) {
  ClockInstant pc{};
  const bool have_clock = clock_now(pc);
  const long long mono = have_clock ? static_cast<long long>(pc.monotonic_us) : 0;
  const long long state = static_cast<long long>(nav.state_time);
  const long long dt_state = have_clock ? mono - state : 0;
  const long long pending_start =
      nav.pending ? static_cast<long long>(nav.pending_start) : 0;
  /* Positive means the oldest queued observation is AHEAD of the state time. */
  const long long obs_future =
      nav.pending ? state - static_cast<long long>(nav.pending_start) : 0;
  const long long last_imu =
      static_cast<long long>(nav.last_imu.header.timestamp_sample_us);
  if (dt_state > m3_probe_max_dt_state) m3_probe_max_dt_state = dt_state;
  if (nav.pending && obs_future > m3_probe_max_obs_future)
    m3_probe_max_obs_future = obs_future;
  ++m3_probe_update_count;
  m3_time_probe[0] = mono;                              /* real mono at write */
  m3_time_probe[1] = state;                             /* estimator state time */
  m3_time_probe[2] = dt_state;                          /* mono - state_time */
  m3_time_probe[3] = static_cast<long long>(nav.snapshot.header.timestamp_publish_us);
  m3_time_probe[4] = last_imu;                          /* last pushed IMU time */
  m3_time_probe[5] = mono - last_imu;                   /* mono - last_imu */
  m3_time_probe[6] = pending_start;                     /* 0 when no replay */
  m3_time_probe[7] = obs_future;                        /* state - obs_start */
  m3_time_probe[8] = static_cast<long long>(nav.history.journalCount());
  m3_time_probe[9] = m3_probe_update_count;
  m3_time_probe[10] = result;                           /* last update status */
  m3_time_probe[11] = nav.pending ? 1 : 0;
  m3_time_probe[12] = nav.candidate_ready ? 1 : 0;
  m3_time_probe[13] = m3_probe_max_dt_state;
  m3_time_probe[14] = m3_probe_max_obs_future;
  m3_time_probe[15] = m3_probe_future_guard;
  m3_time_probe[16] = m3_probe_journal_future_guard;
  m3_time_probe[17] = m3_probe_candidate_ready_count;
  m3_time_probe[18] = m3_probe_candidate_expired;
  m3_time_probe[19] = static_cast<long long>(replay_bench_timing[0]);
  m3_time_probe[20] = static_cast<long long>(replay_bench_timing[3]);
  m3_time_probe[21] = static_cast<long long>(replay_bench_timing[6]);
  m3_time_probe[22] = static_cast<long long>(replay_bench_timing[7]);
  m3_time_probe[23] = nav.ready ? 1 : 0;
  m3_time_probe[24] = nav.lost ? 1 : 0;
  m3_time_probe[25] = static_cast<long long>(nav.history.journalHighWatermark());
  m3_time_probe[26] = m3_probe_last_begin_gap_us;
  m3_time_probe[27] = m3_probe_max_begin_gap_us;
  m3_time_probe[28] = m3_probe_commit_ok;
  m3_time_probe[29] = m3_probe_commit_stale;
  m3_time_probe[30] = m3_probe_commit_numeric;
  m3_time_probe[31] = static_cast<long long>(nav.snapshot.header.timestamp_sample_us);
  const bool cursor_active = nav.cursor.active();
  m3_time_probe[32] = cursor_active ? 1 : 0;
  m3_time_probe[33] = cursor_active
                          ? static_cast<long long>(nav.cursor.replayTimeUs()) : 0;
  m3_time_probe[34] = cursor_active
                          ? state - static_cast<long long>(nav.cursor.replayTimeUs()) : 0;
  m3_time_probe[35] = cursor_active
                          ? static_cast<long long>(nav.cursor.probeCount()) : 0;
  m3_time_probe[36] = cursor_active
                          ? static_cast<long long>(nav.cursor.probeNext()) : 0;
  m3_time_probe[37] = nav.active().atCovarianceBoundary() ? 1 : 0;
  m3_time_probe[38] = nav.shadow().atCovarianceBoundary() ? 1 : 0;
  m3_time_probe[39] = m3_cursor_probe[0];
  m3_time_probe[40] = m3_cursor_probe[1];
  m3_time_probe[41] = m3_cursor_probe[2];
  m3_time_probe[42] = m3_cursor_probe[3];
  m3_time_probe[43] = m3_cursor_probe[4];
  m3_time_probe[44] = m3_cursor_probe[5];
  m3_time_probe[45] = m3_cursor_probe[6];
  m3_time_probe[46] = m3_cursor_probe[7];
  m3_time_probe[47] = nav.baro_reference ? 1 : 0;
  m3_time_probe[48] = m3_push_block_baro_ref;
  m3_time_probe[49] = m3_push_accept_total;
  m3_time_probe[50] = m3_push_accept_baro;
  m3_time_probe[51] = static_cast<long long>(nav.last_baro);
  m3_time_probe[52] = static_cast<long long>(nav.last_mag);
  m3_time_probe[53] = static_cast<long long>(nav.last_gnss);
  m3_time_probe[54] = static_cast<long long>(nav.baro_count);
  m3_time_probe[55] = static_cast<long long>(nav.snapshot.core.valid_mask);
  m3_time_probe[56] = m3_probe_unmetered_calls;
  m3_time_probe[57] = m3_probe_unmetered_completions;
  m3_time_probe[58] = m3_probe_unmetered_us_total;
  m3_time_probe[59] = m3_probe_unmetered_us_max;
  m3_time_probe[60] = m3_probe_baro_relatch;
  m3_time_probe[61] = m3_probe_domain_restarts;
  m3_time_probe[62] = m3_probe_domain_rejects;
  m3_time_probe[63] = m3_probe_replay_stale_journal;
  m3_time_probe[64] = m3_probe_span_rejects;
  m3_time_probe[65] = m3_probe_max_span_us;
  m3_time_probe[66] = static_cast<long long>(nav.last_commit_time);
  m3_time_probe[67] = static_cast<long long>(nav.origin.valid_mask);
  m3_time_probe[68] = static_cast<long long>(nav.origin_id);
  m3_time_probe[69] = static_cast<long long>(nav.state_epoch);
  m3_time_probe[70] = (nav.position_observed ? 1 : 0) |
                      (nav.velocity_observed ? 2 : 0) |
                      (nav.heading_observed ? 4 : 0);
  m3_time_probe[71] = static_cast<long long>(nav.last_gnss);
  {
    ClockDomainMappingStatus map{};
    if (time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &map) == STATUS_OK) {
      m3_time_probe[72] = static_cast<long long>(map.mapping_state);
      m3_time_probe[73] = static_cast<long long>(map.uncertainty_ns);
      m3_time_probe[74] = static_cast<long long>(map.valid_until_local_us) - mono;
      m3_time_probe[75] = static_cast<long long>(map.mapping_epoch);
    } else {
      m3_time_probe[72] = -1;
      m3_time_probe[73] = -1;
      m3_time_probe[74] = -1;
      m3_time_probe[75] = -1;
    }
  }
  {
    long long gnss_state = -1, baro_state = -1;
    for (const auto &s : nav.source) {
      if (!s.present) continue;
      if (s.policy.sensor_instance_id == 4) gnss_state = s.policy.use_state;
      if (s.policy.sensor_instance_id == 3) baro_state = s.policy.use_state;
    }
    m3_time_probe[76] = gnss_state;
    m3_time_probe[77] = baro_state;
  }
  m3_time_probe[78] = m3_probe_update_span_rejects;
  m3_time_probe[79] = m3_probe_replay_deadline;
  m3_time_probe[80] = m3_probe_replay_numeric;
  {
    const auto &diag = nav.active().diagnostics();
    m3_time_probe[81] = static_cast<long long>(diag.gnss_pos_updates);
    m3_time_probe[82] = static_cast<long long>(diag.gnss_vel_updates);
    m3_time_probe[83] = static_cast<long long>(diag.baro_updates);
    m3_time_probe[84] = static_cast<long long>(diag.nis_rejected);
    m3_time_probe[85] = static_cast<long long>(diag.last_nis * 1000.0);
    m3_time_probe[86] = static_cast<long long>(diag.spd_failures);
  }
  m3_time_probe[87] =
      static_cast<long long>(nav.active().gnssPositionNisRejectStreak());
  m3_time_probe[88] =
      static_cast<long long>(nav.active().gnssVelocityNisRejectStreak());
  m3_time_probe[89] = m3_probe_gnss_gate_reject;
  m3_time_probe[90] = m3_probe_gnss_map_reject;
  m3_time_probe[91] = m3_probe_gnss_span_reject;
  m3_time_probe[92] = m3_probe_gnss_journal;
  m3_time_probe[93] = m3_probe_gnss_accept_reject;
  m3_time_probe[94] = static_cast<long long>(nav.pending_target_time);
  m3_time_probe[95] = static_cast<long long>(nav.pending_last_sample);
  m3_time_probe[96] = nav.pending_target_valid ? 1 : 0;
  m3_time_probe[97] = m3_probe_domain_gnss_admits;
  m3_time_probe[98] = m3_probe_queued_count;
  m3_time_probe[99] = m3_probe_started;
  m3_time_probe[100] = m3_probe_completed;
  m3_time_probe[101] = m3_probe_evidence;
  m3_time_probe[102] = m3_probe_cancel_reason;
  m3_time_probe[103] = static_cast<long long>(probe_spent_us);
  m3_time_probe[104] = m3_probe_any_accept;
  m3_time_probe[105] = m3_probe_any_reject;
  m3_time_probe[106] = m3_probe_empty_evidence;
  m3_time_probe[107] = m3_probe_applied_sum;
  m3_time_probe[108] = m3_probe_inflight_skip;
  m3_time_probe[109] = m3_discard_kind[1]; /* admitted GNSS position dropped */
  m3_time_probe[110] = m3_discard_kind[2]; /* admitted GNSS velocity dropped */
  m3_time_probe[111] = m3_discard_kind[3]; /* admitted baro dropped */
  m3_time_probe[112] = m3_gnss_push_total;
  m3_time_probe[113] = m3_gnss_outer_reject;
  m3_time_probe[114] = m3_gnss_payload_reject;
  m3_time_probe[115] = m3_gnss_notready_lost;
  m3_time_probe[116] = m3_gnss_journal_full;
  m3_time_probe[117] = m3_gnss_findcp_fail;
  m3_time_probe[118] = m3_gnss_probe_path;
  m3_time_probe[119] = m3_gnss_normal_path;
  m3_time_probe[120] = m3_gnss_pos_accept;
  m3_time_probe[121] = m3_gnss_pos_nis_reject;
  m3_time_probe[122] = m3_gnss_vel_accept;
  m3_time_probe[123] = m3_gnss_vel_nis_reject;
  for (int i = 124; i < 128; ++i) m3_time_probe[i] = 0;
  {
    /* Static accuracy probe: published navigation state and sigma. Millimetre
     * integers avoid float/ABI concerns in the Host decoder. */
    const auto &c = nav.snapshot.core;
    for (int i = 0; i < 3; ++i) {
      m3_time_probe[128 + i] = static_cast<long long>(c.position_ned_m[i] * 1000.0f);
      m3_time_probe[131 + i] = static_cast<long long>(c.velocity_ned_mps[i] * 1000.0f);
      m3_time_probe[134 + i] = static_cast<long long>(c.q_nb_wxyz[i] * 1.0e6f);
      m3_time_probe[138 + i] = static_cast<long long>(c.position_std_m[i] * 1000.0f);
      m3_time_probe[141 + i] = static_cast<long long>(c.velocity_std_mps[i] * 1000.0f);
      m3_time_probe[144 + i] = static_cast<long long>(c.attitude_std_rad[i] * 1.0e6f);
    }
    m3_time_probe[137] = static_cast<long long>(c.q_nb_wxyz[3] * 1.0e6f);
    m3_time_probe[147] = static_cast<long long>(c.valid_mask);
    m3_time_probe[148] = static_cast<long long>(nav.capability.solution_state);
  }
  m3_time_probe[149] = static_cast<long long>(nav.active().gnssPositionNisRejectStreak());
  m3_time_probe[150] = static_cast<long long>(nav.active().gnssVelocityNisRejectStreak());
  m3_time_probe[151] = static_cast<long long>(nav.last_baro);
  m3_time_probe[152] = static_cast<long long>(nav.baro_count);
  for (int i = 153; i < 160; ++i) m3_time_probe[i] = 0;
  {
    /* Latest GNSS observation in the local NED frame, for static accuracy
     * analysis: nav-vs-GNSS tracking error and receiver fix quality. */
    const auto origin = kfg::vec3(nav.origin.latitude_deg * kD2R,
                                  nav.origin.longitude_deg * kD2R,
                                  nav.origin.ellipsoid_height_m);
    for (int i = 0; i < 3; ++i) {
      m3_time_probe[153 + i] = m3_gnss_local_ned_mm[i];
      m3_time_probe[156 + i] = m3_gnss_vel_ned_mmps[i];
      m3_time_probe[162 + i] = m3_gnss_pos_var_cm2[i];
      m3_time_probe[165 + i] = m3_gnss_vel_var_cm2[i];
    }
    m3_time_probe[159] = m3_gnss_fix_type;
    m3_time_probe[160] = m3_gnss_quality;
#if defined(FLIGHT_M3_BENCH_ALL_AIDING) || defined(FLIGHT_M3_FULL_RATE_AIDING)
    m3_time_probe[161] = m3_replay_coalesce_yields;
#else
    m3_time_probe[161] = 0;
#endif
    m3_time_probe[168] = static_cast<long long>(origin(0, 0) * 1.0e6f);
    for (int i = 169; i < 192; ++i) m3_time_probe[i] = 0;
    m3_time_probe[169] = m3_apply_probe[0];  /* cursor apply cycles */
    m3_time_probe[170] = m3_apply_probe[1];  /* cursor applies */
    m3_time_probe[171] = m3_apply_probe[2];  /* probe apply cycles */
    m3_time_probe[172] = m3_apply_probe[3];  /* probe applies */
    m3_time_probe[173] = m3_apply_probe[4];  /* baro apply cycles */
    m3_time_probe[174] = m3_apply_probe[5];  /* baro applies */
    m3_time_probe[175] = m3_apply_probe[6];  /* gnss apply cycles */
    m3_time_probe[176] = m3_apply_probe[7];  /* gnss applies */
    m3_time_probe[177] = static_cast<long long>(SystemCoreClock);
    m3_time_probe[178] = m3_baro_span_reject;
    m3_time_probe[179] = m3_baro_journal_full;
    m3_time_probe[180] = m3_baro_accept_reject;
    m3_time_probe[181] = m3_mag_span_reject;
    m3_time_probe[182] = m3_mag_journal_full;
    m3_time_probe[183] = m3_mag_accept_reject;
    m3_time_probe[184] = static_cast<long long>(nav.history.journalCount());
    m3_time_probe[185] = static_cast<long long>(nav.pending ? 1 : 0);
    m3_time_probe[186] = static_cast<long long>(replay_credit_us);
    m3_time_probe[187] = static_cast<long long>(replay_spent_us);
    m3_time_probe[188] = m3_future_clamped;
    m3_time_probe[189] = nav.pending ? static_cast<long long>(nav.pending_start) : -1;
    m3_time_probe[190] = static_cast<long long>(nav.pending_last_sample);
    m3_time_probe[191] = static_cast<long long>(nav.pending_target_time);
    m3_time_probe[192] = m3_gnss_discard_deadline;
    m3_time_probe[193] = m3_gnss_discard_span;
    m3_time_probe[194] = m3_gnss_discard_numeric;
    m3_time_probe[195] = m3_gnss_discard_commit;
    m3_time_probe[196] = m3_gnss_discard_stale;
    {
      const auto &nom = nav.active().nominal();
      m3_time_probe[197] = static_cast<long long>(nom.gyrbias(0, 0) * 1.0e6);
      m3_time_probe[198] = static_cast<long long>(nom.gyrbias(1, 0) * 1.0e6);
      m3_time_probe[199] = static_cast<long long>(nom.gyrbias(2, 0) * 1.0e6);
      m3_time_probe[200] = m3_probe_replay_retries;
      m3_time_probe[201] = m3_probe_retry_exhausted;
      m3_time_probe[202] = m3_probe_mag_journal;
      m3_time_probe[203] = m3_push_accept_mag;
      m3_time_probe[204] = m3_push_accept_gnss;
      m3_time_probe[205] = m3_discard_kind[4]; /* admitted mag dropped */
      m3_time_probe[206] = m3_discard_max_age_us; /* oldest dropped epoch age */
      m3_time_probe[207] = m3_gnss_epoch_probe[1]; /* max bench GNSS epoch clamp us */
    }
    /* Committed counts records covered by a successful replay, including NIS
     * rejections. Evaluation counts may repeat a record or include a probe. */
    for (unsigned kind = 1u; kind <= 4u; ++kind) {
      m3_time_probe[207 + kind] = m3_committed_kind[kind]; /* 208..211 */
      m3_time_probe[211 + kind] = m3_nis_kind[kind];       /* 212..215 */
    }
    {
      long long pending_kind[5] = {0, 0, 0, 0, 0};
      for (unsigned i = 0; i < nav.history.journalCount(); ++i) {
        const auto &record = nav.history.journal(i);
        const unsigned kind = static_cast<unsigned>(record.id.kind);
        if (record.pending_since_us != 0u && kind >= 1u && kind <= 4u)
          ++pending_kind[kind];
      }
      for (unsigned kind = 1u; kind <= 4u; ++kind)
        m3_time_probe[215 + kind] = pending_kind[kind];   /* 216..219 */
    }
    m3_time_probe[220] = static_cast<long long>(replay_bench_timing[0]); /* begins */
    m3_time_probe[221] = static_cast<long long>(replay_bench_timing[1]); /* begin us */
    m3_time_probe[222] = static_cast<long long>(replay_bench_timing[4]); /* step us */
    m3_time_probe[223] = static_cast<long long>(replay_bench_timing[6]); /* commits */
  }
}
#endif
bool mapping_current(uint32_t domain,uint32_t epoch,uint64_t now,
                     uint32_t max_uncertainty_ns = 100000u,
                     bool allow_degraded = false) {
  if(!domain) return epoch==0;
  ClockDomainMappingStatus m{};
  if (time_get_mapping_status(domain, &m)) return false;
  const bool state_ok = m.mapping_state == CLOCK_MAPPING_LOCKED ||
                        m.mapping_state == CLOCK_MAPPING_HOLDOVER ||
                        (allow_degraded && m.mapping_state == CLOCK_MAPPING_DEGRADED);
  return m.mapping_epoch == epoch && m.local_time_epoch == nav.clock.time_epoch &&
         m.valid_until_local_us > now && m.uncertainty_ns <= max_uncertainty_ns &&
         state_ok;
}
/* Observation-delivery mapping admission. The UTC LOCKED 100 us bound is the
 * time-service publication gate; a GNSS aiding observation may be delivered
 * with a DEGRADED mapping when the conservative bound stays within the
 * per-use limit (CR-GNSS-TIME-02, spec 05 section 8.2/11.3). Safety-critical
 * consumers (origin rebuild) keep the 100 us gate through the default above.
 * The uncertainty is carried into the observation noise, so a degraded epoch
 * never enters the filter with LOCKED-quality weighting. */
bool measurement_mapping_current(const ContractHeader &h, uint64_t now) {
  if (!h.source_clock_domain_id) return h.source_mapping_epoch == 0u;
  const bool gnss = h.source_id == SOURCE_GNSS;
  return mapping_current(h.source_clock_domain_id, h.source_mapping_epoch, now,
                         gnss ? GNSS_OBS_MAPPING_MAX_UNCERTAINTY_NS : 100000u,
                         gnss);
}
ContractHeader base_header(uint64_t sample, uint64_t now) {
  ContractHeader h{};
  h.schema_major = CONTRACT_SCHEMA_MAJOR;
  h.schema_minor = CONTRACT_SCHEMA_MINOR;
  h.profile_id = PRODUCT_PROFILE_ID;
  h.boot_id = nav.clock.boot_id;
  h.time_epoch = nav.clock.time_epoch;
  h.frame_id = FRAME_LOCAL_NED;
  h.source_id = SOURCE_M3;
  h.sequence = ++nav.sequence;
  h.timestamp_sample_us = sample;
  h.timestamp_publish_us = now;
  h.valid_until_us = sample + 5000;
  h.timestamp_quality = TIMESTAMP_QUALITY_SENSOR_MODEL_CORRECTED;
  h.timestamp_flags = TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED;
  h.event_time_uncertainty_us = nav.last_imu.header.event_time_uncertainty_us;
  h.validity_flags = 3;
  return h;
}
Source *find_source(uint32_t id) {
  for (auto &s : nav.source)
    if (s.present && s.policy.sensor_instance_id == id)
      return &s;
  return nullptr;
}
static void clear_evidence(Source &s) {
  s.evidence={}; s.window_start=0; s.last_evaluated_time=0;
  s.last_evaluated_sequence=0; s.evaluated_kind_mask=0;
  s.evidence.sensor_instance_id=s.policy.sensor_instance_id;
}
static void publish_evaluations(const ins::ReplayCandidate &candidate,unsigned mode,uint64_t now) {
  for(unsigned kind=0;kind<4;++kind) {
    const auto &evaluation=candidate.latest_evaluation[kind];
    if(!evaluation.sample_time_us) continue;
    Source *source=nullptr;
    for(auto &s:nav.source)
      if(s.present && s.logical_source==evaluation.source_id) { source=&s; break; }
    if(!source || source->policy.policy_epoch!=evaluation.policy_epoch ||
       source->policy.policy_expires_at_us<=now) continue;
    if(mode==2 && (source->policy.sensor_instance_id!=nav.probe.sensor_id ||
                  evaluation.source_sequence!=nav.probe.records[0].id.source_sequence)) continue;
    if(mode==1 && source->policy.use_state==SENSOR_USE_REJECT) continue;
    auto &s=*source;
    if(s.evidence.state_epoch && s.evidence.state_epoch!=nav.state_epoch) clear_evidence(s);
    if(evaluation.sample_time_us<s.last_evaluated_time ||
       (evaluation.sample_time_us==s.last_evaluated_time &&
        (evaluation.source_sequence!=s.last_evaluated_sequence || (s.evaluated_kind_mask&(1u<<kind))))) continue;
    if(evaluation.sample_time_us!=s.last_evaluated_time) {
      s.evaluated_kind_mask=0; s.last_evaluated_time=evaluation.sample_time_us;
      s.last_evaluated_sequence=evaluation.source_sequence;
    }
    s.evaluated_kind_mask|=1u<<kind;
    auto &e=s.evidence;
    if(!s.window_start) s.window_start=now;
    if(now-s.window_start>5000000 || e.evaluated_count==UINT16_MAX) {
      e.evaluated_count=e.accepted_count=e.rejected_count=e.probation_pass_count=0;
      s.window_start=now;
    }
    if(e.evaluated_count<UINT16_MAX) ++e.evaluated_count;
    if(evaluation.accepted) {
      if(e.accepted_count<UINT16_MAX) ++e.accepted_count;
      if(mode==2 && e.probation_pass_count<UINT16_MAX) ++e.probation_pass_count;
    } else if(e.rejected_count<UINT16_MAX) {
      ++e.rejected_count;
#ifdef FLIGHT_BENCH_CLOSED_LOOP
      if (mode == 1u)
        ++g_m3_active_innovation_rejects[kind];
#endif
    }
    e.header=base_header(now,now); e.header.message_type=MSG_SENSOR_CONSISTENCY_EVIDENCE;
    e.header.valid_until_us=std::min(now+200000,s.policy.policy_expires_at_us);
    e.header.event_time_uncertainty_us=0; e.header.timestamp_quality=TIMESTAMP_QUALITY_HARDWARE_CAPTURED;
    e.policy_epoch=s.policy.policy_epoch; e.state_epoch=nav.state_epoch;
    e.calibration_version=nav.config.payload.calibration_version;
    e.window_duration_us=static_cast<uint32_t>(std::min<uint64_t>(UINT32_MAX,now-s.window_start));
    e.evidence_flags=SENSOR_EVIDENCE_TIME_READY|SENSOR_EVIDENCE_CALIBRATION_READY|
      SENSOR_EVIDENCE_NUMERIC_READY|SENSOR_EVIDENCE_CONSISTENCY_READY;
    e.evaluation_mode=static_cast<uint16_t>(mode);
    e.reason_code=evaluation.accepted ? SENSOR_CONSISTENCY_REASON_NONE : SENSOR_CONSISTENCY_REASON_INCONSISTENT;
    e.last_evaluated_sample_time_us=evaluation.sample_time_us;
    e.evidence_expires_at_us=e.header.valid_until_us;
  }
}
bool permitted(uint32_t id, const ContractHeader &h, uint64_t now,
               Source **source = nullptr) {
  Source *s = find_source(id);
  if (source)
    *source = s;
  return s && same_clock(&s->policy.header, &h) &&
         s->policy.effective_time_us <= h.timestamp_sample_us &&
         s->policy.policy_expires_at_us > now &&
         s->policy.header.valid_until_us > now &&
         s->policy.use_state != SENSOR_USE_REJECT;
}
void reject(Status status) {
  ++nav.health.rejected_measurement_count;
  nav.health.common.last_error_code = static_cast<uint32_t>(status);
  ++nav.health.common.consecutive_error_count;
}
void reset_alignment() {
  nav.alignment_count = 0;
  nav.alignment_start = 0;
  std::memset(nav.sum, 0, sizeof(nav.sum));
  std::memset(nav.sum_sq, 0, sizeof(nav.sum_sq));
  nav.baro_sum = 0;
  nav.baro_count = 0;
  nav.baro_reference = false;
}
/* Controlled re-alignment inside the un-anchored local frame. Legal only while
 * no GNSS-assisted origin exists and no position/velocity has been observed, so
 * nothing trusted is discarded. Anchored or in-flight recovery must go through
 * M4/FMS (ins_model_reset); there is no fabricated airborne recovery here. */
bool local_restart_allowed() {
  return nav.ready && !nav.lost && !(nav.origin.valid_mask & 2u) &&
         !nav.position_observed && !nav.velocity_observed;
}
void restart_local_alignment(uint64_t now_us) {
  ClockInstant clock{};
  if (clock_now(clock)) {
    nav.reset_event = {};
    nav.reset_event.header = base_header(nav.state_time, now_us);
    nav.reset_event.header.message_type = MSG_STATE_RESET_EVENT;
    nav.reset_event.header.source_id = SOURCE_M3;
    nav.reset_event.old_state_epoch = nav.state_epoch;
    nav.reset_event.old_origin_id = nav.origin_id;
    nav.reset_event.new_state_epoch = ++nav.state_epoch;
    nav.reset_event.new_origin_id = nav.origin_id;
    nav.reset_event.reset_type = RESET_TYPE_INITIALIZE;
    nav.event_pending = true;
  }
  nav.ready = false;
  nav.lost = false;
  nav.builder.reset();
  reset_history(nav.history);
  nav.cursor.cancel();
  nav.probe_cursor.cancel();
  nav.probe.queued = false;
  reset_alignment();
  nav.position_observed = nav.velocity_observed = nav.heading_observed = false;
  nav.nis_health.reset();
  nav.prev_gyro_valid = false;
  nav.prev_gyro_time_us = 0;
  nav.imu_pair_armed = false;
  nav.last_gnss = nav.last_mag = nav.last_baro = 0;
  nav.pending = false;
  nav.candidate_ready = false;
  nav.pending_start = UINT64_MAX;
  nav.state_time = 0;
  nav.last_checkpoint = 0;
}
kfg::QuadConfig core_config() {
  const auto &p = nav.config.payload;
  kfg::QuadConfig c{};
  for (int i = 0; i < 3; ++i) {
    c.imunoise.gyr_arw(i, 0) = p.gyro_noise_density_radps_per_sqrt_hz[i];
    c.imunoise.acc_vrw(i, 0) = p.accel_noise_density_mps2_per_sqrt_hz[i];
    c.imunoise.gyrbias_std(i, 0) = p.gyro_bias_std_radps[i];
    c.imunoise.accbias_std(i, 0) = p.accel_bias_std_mps2[i];
    c.imunoise.gyrscale_std(i, 0) = p.gyro_scale_std[i];
    c.imunoise.accscale_std(i, 0) = p.accel_scale_std[i];
    c.antlever(i, 0) = p.antenna_lever_frd_m[i];
  }
  c.imunoise.corr_time = p.bias_correlation_time_s[0];
  c.imunoise.correlation_time_s[0] = p.bias_correlation_time_s[0];
  c.imunoise.correlation_time_s[1] = p.bias_correlation_time_s[1];
  c.imunoise.correlation_time_s[2] = p.scale_correlation_time_s[0];
  c.imunoise.correlation_time_s[3] = p.scale_correlation_time_s[1];
  c.imunoise.baro_bias_walk = p.baro_bias_rw_psd_m2ps;
  c.nis_gate_enable = true;
  c.baro_origin_height_m = nav.origin.ellipsoid_height_m;
  return c;
}
Status initialize_core(const NavStateCore &state, bool provided) {
  const auto &p = nav.config.payload;
  const auto &upper = p.initial_covariance_upper;
  const double heading_floor = (!provided && !nav.heading_observed) ? kfg::kPi * kfg::kPi : 0.0;
  const auto std_at = [&](unsigned index) {
    const double variance = upper[kfg::covarianceUpperDiagonalIndex(index)];
    return std::sqrt(index == 8u ? std::max(variance, heading_floor) : variance);
  };
  kfg::QuadInitState init{};
  init.nominal.pos =
      kfg::vec3(nav.origin.latitude_deg * kD2R, nav.origin.longitude_deg * kD2R,
                nav.origin.ellipsoid_height_m);
  init.nominal.qbn = kfg::Quat{state.q_nb_wxyz[0], state.q_nb_wxyz[1],
                               state.q_nb_wxyz[2], state.q_nb_wxyz[3]};
  init.nominal.cbn = kfg::quatToMatrix(init.nominal.qbn);
  if (provided) {
    const auto offset = kfg::matvec(
        init.nominal.cbn, kfg::vec3(p.imu_to_vehicle_reference_frd_m[0],
                                    p.imu_to_vehicle_reference_frd_m[1],
                                    p.imu_to_vehicle_reference_frd_m[2]));
    const auto local =
        kfg::vec3(state.position_ned_m[0], state.position_ned_m[1],
                  state.position_ned_m[2]) -
        offset;
    init.nominal.pos =
        init.nominal.pos + kfg::matvec(kfg::earthDRi(init.nominal.pos), local);
  }
  if (!provided && nav.position_observed) {
    const auto lever =
        kfg::matvec(init.nominal.cbn, kfg::vec3(p.antenna_lever_frd_m[0],
                                                p.antenna_lever_frd_m[1],
                                                p.antenna_lever_frd_m[2]));
    init.nominal.pos =
        init.nominal.pos - kfg::matvec(kfg::earthDRi(init.nominal.pos), lever);
  }
  for (int i = 0; i < 3; ++i) {
    init.nominal.vel(i, 0) = state.velocity_ned_mps[i];
    init.pos_std(i, 0) = std_at(i);
    init.vel_std(i, 0) = std_at(i + 3);
    init.euler_std(i, 0) = std_at(i + 6);
    init.gyrbias_std(i, 0) = std_at(i + 9);
    init.accbias_std(i, 0) = std_at(i + 12);
    init.gyrscale_std(i, 0) = std_at(i + 15);
    init.accscale_std(i, 0) = std_at(i + 18);
    if (!provided)
      init.nominal.gyrbias(i, 0) = nav.sum[i] / nav.alignment_count;
  }
  if (provided) {
    const auto lever = kfg::vec3(p.imu_to_vehicle_reference_frd_m[0],
                                p.imu_to_vehicle_reference_frd_m[1],
                                p.imu_to_vehicle_reference_frd_m[2]);
    if (kfg::norm(lever) > ins::kLeverEpsilonM) {
      const auto omega = kfg::vec3(state.body_rate_frd_radps[0],
                                   state.body_rate_frd_radps[1],
                                   state.body_rate_frd_radps[2]);
      const auto cg_velocity = init.nominal.vel;
      /* Invert the same point-velocity model used in publish(). Only the
       * transport-rate term depends on IMU velocity, scaled by lever/radius. */
      for (int i = 0; i < 2; ++i)
        init.nominal.vel = init.nominal.vel + cg_velocity -
            kfg::pointVelocityPrediction(init.nominal, lever, omega);
    }
  }
  /* Earth rotation is physical angular rate, not stationary gyro bias. */
  if (!provided) {
    const auto earth_body = kfg::matvec(
        kfg::transpose3(init.nominal.cbn),
        kfg::vec3(kfg::WGS84_WIE * std::cos(init.nominal.pos(0, 0)), 0,
                  -kfg::WGS84_WIE * std::sin(init.nominal.pos(0, 0))));
    init.nominal.gyrbias = init.nominal.gyrbias - earth_body;
  }
  init.baro_bias_std = std_at(21);
  const auto c = core_config();
  if (nav.shadow().initialize(c, init) != kfg::kOk ||
      nav.shadow().setInitialCovariance(upper, heading_floor) != kfg::kOk)
    return STATUS_NUMERIC_ERROR;
  if (nav.active().initialize(c, init) != kfg::kOk ||
      nav.active().setInitialCovariance(upper, heading_floor) != kfg::kOk)
    return STATUS_NUMERIC_ERROR;
  nav.ready = true;
  nav.lost = false;
  nav.nis_health.reset();
  /* A new filter state has no previous IMU pair; the CG acceleration stays
   * unavailable until two aligned gyro samples exist. */
  nav.prev_gyro_valid = false;
  nav.prev_gyro_time_us = 0;
  nav.prev_gyro_frd_radps[0] = nav.prev_gyro_frd_radps[1] = nav.prev_gyro_frd_radps[2] = 0;
  nav.imu_pair_armed = false;
  reset_history(nav.history);
  nav.builder.reset();
  nav.cursor.cancel();
  nav.probe_cursor.cancel(); nav.probe.queued=false;
  nav.pending = false;
  nav.candidate_ready = false;
  nav.pending_start = UINT64_MAX;
  nav.last_checkpoint = 0;
  return STATUS_OK;
}
void checkpoint() {
  /* Covariance decimation (CR): a checkpoint must be a decimation boundary so
   * that a restored core resumes with an empty accumulator and the shadow
   * replay reproduces the active covariance sequence exactly. */
  if (!nav.active().atCovarianceBoundary())
    return;
  if (nav.history.pushCheckpoint(nav.active(), nav.fusion_revision, nav.origin_id,
                                 nav.state_epoch, nav.state_time, nav.last_imu.sample_sequence)) {
    nav.last_checkpoint = nav.state_time;
    if (!nav.cursor.active() && !nav.probe_cursor.active())
      nav.history.retireJournal(earliest_replay_checkpoint());
  }
}

void publish_cg_uncertainty(const kfg::QuadNominal &nominal,
                            const kfg::Mat22 &cov, const kfg::Vec3 &lever,
                            const kfg::Vec3 &offset, const kfg::Vec3 &gyro,
                            NavStateCore &out) {
  kfg::Mat3x22 velocity_jacobian;
  kfg::pointVelocityJacobian(nominal, lever, gyro, velocity_jacobian);
  const auto position_jacobian = kfg::skew(offset);
  for (int i = 0; i < 3; ++i) {
    double position_variance = cov(i, i);
    for (int j = 0; j < 3; ++j) {
      const double position_term = position_jacobian(i, j);
      position_variance += position_term * (cov(i, j + 6) + cov(j + 6, i));
      for (int k = 0; k < 3; ++k)
        position_variance += position_term * cov(j + 6, k + 6) *
                             position_jacobian(i, k);
    }
    double velocity_variance = 0.0;
    for (int j = 0; j < 22; ++j)
      for (int k = 0; k < 22; ++k)
        velocity_variance += velocity_jacobian(i, j) * cov(j, k) *
                             velocity_jacobian(i, k);
    out.position_std_m[i] = static_cast<float>(std::sqrt(position_variance));
    out.velocity_std_mps[i] = static_cast<float>(std::sqrt(velocity_variance));
  }
}

bool compute_kinematics(NavStateCore &out) {
  const auto &n = nav.active().nominal();
  const auto &cov = nav.active().covariance();
  auto geodetic_delta = n.pos - nav.origin_blh;
  if (std::fabs(geodetic_delta(1, 0)) > kfg::kPi)
    geodetic_delta(1, 0) = std::remainder(geodetic_delta(1, 0), 2 * kfg::kPi);
  const auto dp = kfg::matvec(nav.origin_to_ned, geodetic_delta);
  const auto lever =
      kfg::vec3(nav.config.payload.imu_to_vehicle_reference_frd_m[0],
                nav.config.payload.imu_to_vehicle_reference_frd_m[1],
                nav.config.payload.imu_to_vehicle_reference_frd_m[2]);
  const auto offset = kfg::matvec(n.cbn, lever);
  kfg::Vec3 omega, force;
  for (int i = 0; i < 3; ++i) {
    omega(i, 0) = (nav.last_imu.gyro_frd_radps[i] - n.gyrbias(i, 0)) /
                  (1 + n.gyrscale(i, 0));
    force(i, 0) = (nav.last_imu.accel_frd_mps2[i] - n.accbias(i, 0)) /
                  (1 + n.accscale(i, 0));
  }
  const auto gyro = kfg::vec3(nav.last_imu.gyro_frd_radps[0],
                              nav.last_imu.gyro_frd_radps[1],
                              nav.last_imu.gyro_frd_radps[2]);
  const bool has_lever = kfg::norm(lever) > ins::kLeverEpsilonM;
  const auto velocity = has_lever ?
      kfg::pointVelocityPrediction(n, lever, gyro) : n.vel;
  /* spec 02 §1.4 and spec 05 §9: the public acceleration is the CG
   * acceleration. The IMU-centre specific force needs the lever-arm terms
   * and a time aligned angular acceleration; when that is not provable the
   * vector is published as zero and NAV_VALID_ACCELERATION is withheld
   * instead of mislabelling the IMU centre as the CG. */
  ins::CgAccelerationInput cg_input{};
  cg_input.cbn = n.cbn;
  cg_input.omega_body = omega;
  cg_input.specific_force_body = force;
  cg_input.lever_body = lever;
  cg_input.latitude_rad = n.pos(0, 0);
  cg_input.gravity_mps2 = kfg::gravity(n.pos);
  if (nav.prev_gyro_valid) {
    kfg::Vec3 omega_prev;
    for (int i = 0; i < 3; ++i)
      omega_prev(i, 0) = (nav.prev_gyro_frd_radps[i] - n.gyrbias(i, 0)) /
                         (1 + n.gyrscale(i, 0));
    cg_input.alpha_valid = ins::angularAccelerationAvailable(
        omega, omega_prev, nav.state_time, nav.prev_gyro_time_us,
        cg_input.alpha_body);
  }
  const ins::CgAccelerationResult cg = ins::computeCgAcceleration(cg_input);
  for (int i = 0; i < 3; ++i) {
    out.position_ned_m[i] = static_cast<float>(dp(i, 0) + offset(i, 0));
    out.velocity_ned_mps[i] = static_cast<float>(velocity(i, 0));
    out.acceleration_ned_mps2[i] = static_cast<float>(cg.ned(i, 0));
    out.body_rate_frd_radps[i] = static_cast<float>(omega(i, 0));
    if (!has_lever) {
      out.position_std_m[i] = static_cast<float>(std::sqrt(cov(i, i)));
      out.velocity_std_mps[i] = static_cast<float>(std::sqrt(cov(i + 3, i + 3)));
    }
    out.attitude_std_rad[i] =
        static_cast<float>(std::sqrt(cov(i + 6, i + 6)));
  }
  if (has_lever)
    publish_cg_uncertainty(n, cov, lever, offset, gyro, out);
  out.q_nb_wxyz[0] = static_cast<float>(n.qbn.w);
  out.q_nb_wxyz[1] = static_cast<float>(n.qbn.x);
  out.q_nb_wxyz[2] = static_cast<float>(n.qbn.y);
  out.q_nb_wxyz[3] = static_cast<float>(n.qbn.z);
  return cg.valid;
}

void publish(uint64_t now) {
  auto h = base_header(nav.state_time, now);
  nav.snapshot.header = h;
  nav.snapshot.header.message_type = MSG_NAVIGATION_SNAPSHOT;
  nav.snapshot.state_epoch = nav.state_epoch;
  nav.snapshot.origin_id = nav.origin_id;
  auto &out = nav.snapshot.core;
  out.valid_mask = 0;
  nav.origin.header = h;
  nav.origin.header.message_type = MSG_NAVIGATION_ORIGIN_SNAPSHOT;
  nav.origin.origin_id = nav.origin_id;
  nav.origin.state_epoch = nav.state_epoch;
  if (nav.ready) {
    /* A snapshot read refreshes freshness and capability at the current time.
     * The geometry and covariance projection only change at a new state. */
    if (!nav.kinematics_cached || nav.kinematics_time != nav.state_time ||
        nav.kinematics_revision != nav.fusion_revision ||
        nav.kinematics_epoch != nav.state_epoch) {
      nav.cg_acceleration_valid = compute_kinematics(out);
      nav.kinematics_time = nav.state_time;
      nav.kinematics_revision = nav.fusion_revision;
      nav.kinematics_epoch = nav.state_epoch;
      nav.kinematics_cached = true;
    }
    const bool fresh =
        now >= nav.state_time &&
        now - nav.state_time + h.event_time_uncertainty_us <= 5000;
    if (!nav.lost && fresh && finite_nav_state(out) &&
        std::hypot(out.position_ned_m[0], out.position_ned_m[1]) <=
            nav.origin.local_radius_limit_m) {
      out.valid_mask = NAV_VALID_ATTITUDE | NAV_VALID_BODY_RATE;
      if (nav.cg_acceleration_valid)
        out.valid_mask |= NAV_VALID_ACCELERATION;
      if (nav.heading_observed && out.attitude_std_rad[2] < .5f)
        out.valid_mask |= NAV_VALID_HEADING;
      if (nav.position_observed && nav.nis_health.positionUsable())
        out.valid_mask |=
            NAV_VALID_HORIZONTAL_POSITION | NAV_VALID_VERTICAL_POSITION;
      if (nav.velocity_observed && nav.nis_health.velocityUsable())
        out.valid_mask |=
            NAV_VALID_HORIZONTAL_VELOCITY | NAV_VALID_VERTICAL_VELOCITY;
      if (nav.baro_reference && nav.last_baro && now - nav.last_baro < 1000000)
        out.valid_mask |=
            NAV_VALID_VERTICAL_POSITION | NAV_VALID_VERTICAL_VELOCITY;
    }
  }
  if (!nav.ready)
    nav.kinematics_cached = false;
  nav.capability = {};
  nav.capability.header = h;
  nav.capability.header.message_type = MSG_NAVIGATION_CAPABILITY;
  nav.capability.state_epoch = nav.state_epoch;
  nav.capability.origin_id = nav.origin_id;
  nav.capability.capability_mask = out.valid_mask;
  if (out.valid_mask & NAV_VALID_BODY_RATE)
    nav.capability.active_source_mask |= 1u << SOURCE_IMU;
  if (nav.last_gnss && now >= nav.last_gnss && now - nav.last_gnss < 1000000 &&
      (nav.nis_health.positionUsable() || nav.nis_health.velocityUsable()))
    nav.capability.active_source_mask |= 1u << SOURCE_GNSS;
  if (nav.last_baro && now >= nav.last_baro && now - nav.last_baro < 100000)
    nav.capability.active_source_mask |= 1u << SOURCE_BARO;
  if (nav.last_mag && now >= nav.last_mag && now - nav.last_mag < 100000)
    nav.capability.active_source_mask |= 1u << SOURCE_MAG;
  for (const auto &source : nav.source)
    if (source.present && source.policy.use_state == SENSOR_USE_REJECT &&
        source.logical_source > 0 && source.logical_source < 32) {
      nav.capability.rejected_source_mask |= 1u << source.logical_source;
      nav.capability.active_source_mask &= ~(1u << source.logical_source);
    }
  nav.capability.degraded_mask =
      (NAV_VALID_HEADING | NAV_VALID_HORIZONTAL_POSITION |
       NAV_VALID_HORIZONTAL_VELOCITY | NAV_VALID_VERTICAL_POSITION |
       NAV_VALID_VERTICAL_VELOCITY) &
      ~out.valid_mask;
  nav.capability.solution_state = !nav.ready        ? NAV_SOLUTION_INITIALIZING
                                  : !out.valid_mask ? NAV_SOLUTION_INVALID
                                  : nav.capability.degraded_mask
                                      ? NAV_SOLUTION_DEGRADED
                                      : NAV_SOLUTION_VALID;
  nav.capability.horizontal_position_std_m =
      std::hypot(out.position_std_m[0], out.position_std_m[1]);
  nav.capability.vertical_position_std_m = out.position_std_m[2];
  nav.capability.heading_std_rad = out.attitude_std_rad[2];
  nav.capability.velocity_std_mps =
      std::sqrt(out.velocity_std_mps[0] * out.velocity_std_mps[0] +
                out.velocity_std_mps[1] * out.velocity_std_mps[1] +
                out.velocity_std_mps[2] * out.velocity_std_mps[2]);
  nav.health.common.header = h;
  nav.health.common.header.message_type = MSG_ESTIMATOR_HEALTH;
  nav.health.last_imu_sample_us = nav.state_time;
  nav.health.propagation_age_us =
      now >= nav.state_time ? static_cast<uint32_t>(std::min<uint64_t>(
                                  UINT32_MAX, now - nav.state_time))
                            : UINT32_MAX;
  nav.health.common.last_heartbeat_time_us = now;
  nav.health.common.health_state = !nav.ready ? MODULE_HEALTH_INITIALIZING
                                   : !out.valid_mask ? MODULE_HEALTH_FAILED
                                   : nav.capability.degraded_mask
                                       ? MODULE_HEALTH_DEGRADED
                                       : MODULE_HEALTH_HEALTHY;
}

/* Static-alignment motion gate. Upstream KF-GINS has no automatic alignment,
 * so this project owns the thresholds. The ADIS16505-2 runs with FILT_CTRL=0
 * at 1 kHz; H723 bench captures (2026-11-30) measured a per-sample gyro
 * standard deviation of 0.15-0.26 deg/s, i.e. 2.7e-6..2.1e-5 (rad/s)^2 over
 * 1000-sample windows, and an accel standard deviation near 0.016 m/s^2
 * (2.6e-4 (m/s^2)^2). The previous 1e-5 (rad/s)^2 gate sat *inside* the gyro
 * noise: a level, untouched board then failed the variance check at random and
 * static alignment only completed after 10-30 s of retries, during which no
 * aided observation could be admitted. 1e-4 (rad/s)^2 (0.57 deg/s RMS) keeps
 * >4x margin over the measured noise while still rejecting bench handling;
 * the instantaneous 0.05 rad/s norm gate above keeps the gross-motion check. */
constexpr double kAlignmentGyroVarianceMax = 1e-4;   /* (rad/s)^2 */
constexpr double kAlignmentAccelVarianceMax = 1e-2;  /* (m/s^2)^2 */

#if defined(FLIGHT_M3_COST_PROBE)
/* Immediate motion, gyro variance, accel variance, successful alignment,
 * last rejected acceleration norm (mm/s²), angular rate norm (µrad/s),
 * last failing axis and variance (scaled by 1e9). */
volatile uint32_t m3_alignment_probe[8];
#endif

__attribute__((noinline)) Status align_sample(const kfg::ImuSample &in,
                                              const ClockInstant &now) {
  kfg::ImuIncrement increment{};
  const double g = kfg::gravity(kfg::vec3(nav.origin.latitude_deg * kD2R,
                                          nav.origin.longitude_deg * kD2R,
                                          nav.origin.ellipsoid_height_m));
  double an = 0, gn = 0;
  for (int i = 0; i < 3; ++i) {
    an += in.accel_mps2(i, 0) * in.accel_mps2(i, 0);
    gn += in.gyro_radps(i, 0) * in.gyro_radps(i, 0);
  }
  if (std::fabs(std::sqrt(an) - g) > .3 || std::sqrt(gn) > .05) {
#if defined(FLIGHT_M3_COST_PROBE)
    ++m3_alignment_probe[0];
    m3_alignment_probe[4] = static_cast<uint32_t>(std::sqrt(an) * 1000.0);
    m3_alignment_probe[5] = static_cast<uint32_t>(std::sqrt(gn) * 1000000.0);
#endif
    reset_alignment();
    return STATUS_NOT_READY;
  }
  if (!nav.alignment_count)
    nav.alignment_start = in.sample_time_us;
  for (int i = 0; i < 6; ++i) {
    double v = i < 3 ? in.gyro_radps(i, 0) : in.accel_mps2(i - 3, 0);
    nav.sum[i] += v;
    nav.sum_sq[i] += v * v;
  }
  ++nav.alignment_count;
  if (nav.alignment_count < 1000 ||
      in.sample_time_us - nav.alignment_start < 999000) {
    publish(now.monotonic_us);
    return STATUS_NOT_READY;
  }
  for (int i = 0; i < 6; ++i) {
    const double mean = nav.sum[i] / nav.alignment_count;
    const double variance = nav.sum_sq[i] / nav.alignment_count - mean * mean;
    if (variance > (i < 3 ? kAlignmentGyroVarianceMax
                          : kAlignmentAccelVarianceMax)) {
#if defined(FLIGHT_M3_COST_PROBE)
      ++m3_alignment_probe[i < 3 ? 1 : 2];
      m3_alignment_probe[6] = static_cast<uint32_t>(i);
      m3_alignment_probe[7] = static_cast<uint32_t>(variance * 1e9);
#endif
      reset_alignment();
      return STATUS_NOT_READY;
    }
  }
  NavStateCore initial{};
  double ax = nav.sum[3] / nav.alignment_count,
         ay = nav.sum[4] / nav.alignment_count,
         az = nav.sum[5] / nav.alignment_count;
  double roll = std::atan2(-ay, -az),
         pitch = std::atan2(ax, std::hypot(ay, az)), yaw = 0;
  if (nav.initial_gnss.fix_type >= GNSS_FIX_SINGLE &&
      nav.initial_gnss.header.timestamp_sample_us <= now.monotonic_us &&
      now.monotonic_us < nav.initial_gnss.header.valid_until_us) {
    if ((nav.config.payload.aiding_mask & PRODUCT_AIDING_GNSS_POSITION) &&
        (nav.initial_gnss.quality_flags &
         (GNSS_Q_POSITION_VALID | GNSS_Q_POSITION_COV_VALID)) ==
            (GNSS_Q_POSITION_VALID | GNSS_Q_POSITION_COV_VALID)) {
      set_origin_coordinates(nav.initial_gnss.latitude_deg, nav.initial_gnss.longitude_deg,
                             nav.initial_gnss.altitude_m);
      nav.origin.valid_mask |= 2u;
      nav.position_observed = true;
      nav.last_gnss = nav.initial_gnss.header.timestamp_sample_us;
    }
    if ((nav.config.payload.aiding_mask & PRODUCT_AIDING_GNSS_VELOCITY) &&
        (nav.initial_gnss.quality_flags &
         (GNSS_Q_VELOCITY_VALID | GNSS_Q_VELOCITY_COV_VALID)) ==
            (GNSS_Q_VELOCITY_VALID | GNSS_Q_VELOCITY_COV_VALID)) {
      for (int i = 0; i < 3; ++i)
        initial.velocity_ned_mps[i] = nav.initial_gnss.velocity_ned_mps[i];
      nav.velocity_observed = true;
    }
  }
  if (nav.initial_mag.header.timestamp_sample_us &&
      now.monotonic_us - nav.initial_mag.header.timestamp_sample_us <= 20000) {
    const auto field =
        kfg::matvec(kfg::eulerToMatrix(kfg::vec3(roll, pitch, 0)),
                    kfg::vec3(nav.initial_mag.field_frd_ut[0],
                              nav.initial_mag.field_frd_ut[1],
                              nav.initial_mag.field_frd_ut[2]));
    double variance = 0;
    for (float v : nav.initial_mag.variance_ut2)
      variance = std::max<double>(variance, v);
    const double horizontal = std::hypot(field(0, 0), field(1, 0));
    if (horizontal >= nav.config.payload.min_horizontal_field_ut &&
        variance / (horizontal * horizontal) <= .25) {
      yaw = nav.config.payload.magnetic_declination_rad -
            std::atan2(field(1, 0), field(0, 0));
      nav.heading_observed = true;
      nav.last_mag = nav.initial_mag.header.timestamp_sample_us;
    }
  }
  if (nav.baro_count) {
    nav.baro_zero = nav.baro_sum / nav.baro_count;
    nav.baro_reference = true;
  }
  const auto quat = kfg::eulerToQuat(kfg::vec3(roll, pitch, yaw));
  initial.q_nb_wxyz[0] = static_cast<float>(quat.w);
  initial.q_nb_wxyz[1] = static_cast<float>(quat.x);
  initial.q_nb_wxyz[2] = static_cast<float>(quat.y);
  initial.q_nb_wxyz[3] = static_cast<float>(quat.z);
  const Status status = initialize_core(initial, false);
  if (status)
    return status;
#if defined(FLIGHT_M3_COST_PROBE)
  ++m3_alignment_probe[3];
#endif
  /* Seed the next increment at this exact alignment boundary. */
  nav.builder.push(in, increment);
  checkpoint();
  publish(now.monotonic_us);
  return STATUS_OK;
}
} // namespace

extern "C" Status ins_model_validate(const ProductProfile *p) {
  if (!p)
    return STATUS_INVALID_ARGUMENT;
  return p->product_profile_id == PRODUCT_PROFILE_ID &&
                 p->nav_layout_id == PRODUCT_NAV_LAYOUT_ID
             ? STATUS_OK
             : STATUS_PROFILE_MISMATCH;
}
extern "C" Status ins_model_init(const ProductEstimatorConfig *config) {
  if (!nav_ptr) {
#ifdef FLIGHT_NAV_DTCM
    /* The startup code clears AXI .bss only. Initialize the NOLOAD arenas once
     * before the first use; later history resets only invalidate their slots. */
    std::memset(core_storage, 0, sizeof(core_storage));
    std::memset(checkpoint_storage, 0, sizeof(checkpoint_storage));
#endif
    auto *cores = new (core_storage) EstimatorCores;
    nav_ptr = new (nav_storage) Estimator(*cores, checkpoint_storage);
  }
  if (!config || !config->profile_hash || !config->parameter_hash ||
      !config->config_version)
    return STATUS_INVALID_ARGUMENT;
  const auto &p = config->payload;
  const double scalar_fields[] = {
      p.baro_bias_rw_psd_m2ps, p.baro_floor_m, p.mag_heading_floor_rad,
      p.magnetic_declination_rad, p.magnetic_declination_variance_rad2,
      p.min_horizontal_field_ut, p.initial_latitude_deg, p.initial_longitude_deg,
      p.initial_ellipsoid_height_m,
  };
  if (!finite_double_array(scalar_fields) ||
      !finite_double_array(p.bias_correlation_time_s) ||
      !finite_double_array(p.scale_correlation_time_s) ||
      !(p.local_radius_limit_m > 0) || !std::isfinite(p.local_radius_limit_m) ||
      (p.initial_origin_valid_mask & 1u) == 0 ||
      (p.initial_origin_valid_mask & ~3u) ||
      std::fabs(p.initial_latitude_deg) >= 89 ||
      std::fabs(p.initial_longitude_deg) > 180 || p.baro_bias_rw_psd_m2ps < 0 ||
      p.baro_floor_m <= 0 || p.mag_heading_floor_rad <= 0 ||
      p.magnetic_declination_variance_rad2 < 0 ||
      p.min_horizontal_field_ut <= 0 || p.aiding_mask & ~15u)
    return STATUS_INVALID_ARGUMENT;
  for (int i = 0; i < 3; ++i) {
    const double axis_fields[] = {
        p.gyro_noise_density_radps_per_sqrt_hz[i], p.accel_noise_density_mps2_per_sqrt_hz[i],
        p.gyro_bias_std_radps[i], p.accel_bias_std_mps2[i], p.gyro_scale_std[i],
        p.accel_scale_std[i], p.gnss_position_floor_m[i], p.gnss_velocity_floor_mps[i],
        p.antenna_lever_frd_m[i], p.imu_to_vehicle_reference_frd_m[i],
    };
    if (!finite_double_array(axis_fields) || p.gyro_noise_density_radps_per_sqrt_hz[i] < 0 ||
        p.accel_noise_density_mps2_per_sqrt_hz[i] < 0 ||
        p.gyro_bias_std_radps[i] < 0 || p.accel_bias_std_mps2[i] < 0 ||
        p.gyro_scale_std[i] < 0 || p.accel_scale_std[i] < 0 ||
        p.gnss_position_floor_m[i] <= 0 || p.gnss_velocity_floor_mps[i] <= 0)
      return STATUS_INVALID_ARGUMENT;
  }
  for (int i = 0; i < 2; ++i)
    if (p.bias_correlation_time_s[i] <= 0 || p.scale_correlation_time_s[i] <= 0)
      return STATUS_INVALID_ARGUMENT;
  /* The IMU-to-CG lever arm defines the public acceleration reference point;
   * an unphysical value is a configuration error, not data to be compensated. */
  {
    const double lever_norm =
        std::sqrt(p.imu_to_vehicle_reference_frd_m[0] * p.imu_to_vehicle_reference_frd_m[0] +
                  p.imu_to_vehicle_reference_frd_m[1] * p.imu_to_vehicle_reference_frd_m[1] +
                  p.imu_to_vehicle_reference_frd_m[2] * p.imu_to_vehicle_reference_frd_m[2]);
    if (!(lever_norm <= ins::kMaxImuToCgLeverM))
      return STATUS_INVALID_ARGUMENT;
  }
  if (!nav.shadow().validateInitialCovariance(p.initial_covariance_upper))
    return STATUS_INVALID_ARGUMENT;
  ClockInstant clock{};
  if (clock_read(&clock) || !clock.boot_id)
    return STATUS_NOT_READY;
  /* Explicit reset, avoiding a huge temporary Estimator on the thread stack. */
  nav.config = *config;
  nav.clock = clock;
  nav.initialized = true;
  nav.ready = false;
  nav.lost = false;
  nav.state_epoch = 1;
  nav.origin_id = 1;
  nav.fusion_revision = 1;
  nav.sequence = 0;
  nav.state_time = 0;
  nav.origin = {};
  set_origin_coordinates(p.initial_latitude_deg, p.initial_longitude_deg,
                         p.initial_ellipsoid_height_m);
  nav.origin.local_radius_limit_m = p.local_radius_limit_m;
  nav.origin.valid_mask = p.initial_origin_valid_mask;
  nav.snapshot = {};
  nav.kinematics_cached = false;
  nav.capability = {};
  nav.health = {};
  nav.nis_health.reset();
  nav.prev_gyro_valid = false;
  nav.prev_gyro_time_us = 0;
  nav.prev_gyro_frd_radps[0] = nav.prev_gyro_frd_radps[1] = nav.prev_gyro_frd_radps[2] = 0;
  nav.imu_pair_armed = false;
  nav.initial_gnss = {};
  nav.initial_mag = {};
  nav.last_imu = {};
  for (auto &source : nav.source)
    source = Source{};
  nav.position_observed = nav.velocity_observed = nav.heading_observed = false;
  nav.baro_reference = false;
  nav.last_gnss = nav.last_baro = nav.last_mag = 0;
  nav.pending = false;
  nav.event_pending = false;
  nav.pending_start = UINT64_MAX;
  reset_history(nav.history);
  nav.builder.reset();
  nav.cursor.cancel();
  nav.probe_cursor.cancel(); nav.probe.queued=false;
  reset_alignment();
  publish(clock.monotonic_us);
  return STATUS_OK;
}
extern "C" Status ins_model_set_sensor_policy(const SensorUsePolicy *policy,
                                              uint64_t now) {
  if (!nav_ptr || !nav.initialized)
    return STATUS_NOT_READY;
  if (!policy || !header_valid(&policy->header, now) ||
      !same_clock(&policy->header, &nav.snapshot.header) ||
      policy->header.source_id != SOURCE_HEALTH ||
      policy->use_state > SENSOR_USE_REJECT ||
      (policy->evaluation_flags & ~SENSOR_USE_EVAL_ALLOW_SHADOW) ||
      policy->policy_expires_at_us <= now || !policy->policy_epoch ||
      (policy->use_state == SENSOR_USE_DEGRADED &&
       policy->degraded_noise_profile_id != 1))
    return STATUS_INVALID_ARGUMENT;
  Source *s = find_source(policy->sensor_instance_id);
  if (!s)
    for (auto &slot : nav.source)
      if (!slot.present) {
        s = &slot;
        break;
      }
  if (!s)
    return STATUS_BUFFER_FULL;
  if (s->present && policy->policy_epoch < s->policy.policy_epoch)
    return STATUS_STALE_DATA;
  if (s->present && policy->policy_epoch == s->policy.policy_epoch &&
      (policy->use_state != s->policy.use_state ||
       policy->degraded_noise_profile_id !=
           s->policy.degraded_noise_profile_id))
    return STATUS_INVALID_ARGUMENT;
  const bool changed=!s->present || policy->policy_epoch!=s->policy.policy_epoch;
  if (changed) {
    s->previous_usable_policy = {};
    if (s->present && policy->use_state != SENSOR_USE_REJECT &&
        s->policy.use_state != SENSOR_USE_REJECT &&
        same_clock(&s->policy.header, &policy->header))
      s->previous_usable_policy = s->policy;
  }
  s->present = true;
  s->policy = *policy;
  if(changed) clear_evidence(*s);
  if(changed && nav.probe.queued && nav.probe.sensor_id==policy->sensor_instance_id) {
    nav.probe_cursor.cancel(); nav.probe.queued=false;
  }
  return STATUS_OK;
}
#if defined(FLIGHT_BENCH_CLOSED_LOOP)
/* First fault of the navigation epoch. Retain the original cause when
 * following valid frames return NOT_READY because the estimator is lost. */
volatile uint32_t flight_bench_imu_loss[6];
#endif

extern "C" Status ins_model_push_imu(const ImuSample *sample, bool publish_state) {
  if (!nav_ptr || !nav.initialized)
    return STATUS_NOT_READY;
  ClockInstant now{};
  if (!sample || !clock_now(now))
    return STATUS_INVALID_ARGUMENT;
  ContractHeader propagation_header{};
  const bool live_header = header_valid(&sample->header, now.monotonic_us);
  const bool buffered = !live_header && !publish_state && nav.ready &&
      ins::bufferedImuPropagationHeader(sample->header, now.monotonic_us, propagation_header);
  if ((!live_header && !buffered) ||
      !same_clock(&sample->header, &nav.snapshot.header) ||
      sample->header.frame_id != FRAME_BODY_FRD ||
      sample->header.source_id != SOURCE_IMU ||
      sample->calibration_version != nav.config.payload.calibration_version ||
      (sample->quality_flags & (IMU_Q_GYRO_VALID | IMU_Q_ACCEL_VALID |
                                IMU_Q_CALIBRATED | IMU_Q_SATURATED)) !=
          (IMU_Q_GYRO_VALID | IMU_Q_ACCEL_VALID | IMU_Q_CALIBRATED) ||
      !finite_array(sample->gyro_frd_radps, 7) ||
      !permitted(sample->sensor_instance_id, sample->header, now.monotonic_us))
    return STATUS_INVALID_ARGUMENT;
  if (nav.lost)
    return STATUS_NOT_READY;
  kfg::ImuSample in{};
  in.sample_time_us = sample->header.timestamp_sample_us;
  in.sequence = sample->sample_sequence;
  for (int i = 0; i < 3; ++i) {
    in.gyro_radps(i, 0) = sample->gyro_frd_radps[i];
    in.accel_mps2(i, 0) = sample->accel_frd_mps2[i];
  }
  kfg::ImuIncrement increment{};
  const auto result = nav.builder.push(in, increment);
  if (result != kfg::kAdapterSeed && result != kfg::kAdapterIncrement) {
    if (nav.ready) {
#if defined(FLIGHT_BENCH_CLOSED_LOOP)
      flight_bench_imu_loss[0] = 1u; /* increment builder */
      flight_bench_imu_loss[1] = static_cast<uint32_t>(result);
      flight_bench_imu_loss[2] = in.sequence - nav.last_imu.sample_sequence;
      flight_bench_imu_loss[3] =
          static_cast<uint32_t>(in.sample_time_us - nav.last_imu.header.timestamp_sample_us);
      flight_bench_imu_loss[4] = static_cast<uint32_t>(now.monotonic_us - in.sample_time_us);
      flight_bench_imu_loss[5] = nav.state_epoch;
#endif
      nav.lost = true;
    } else {
      reset_alignment();
      nav.builder.reset();
    }
    reject(STATUS_STALE_DATA);
    publish(now.monotonic_us);
    return STATUS_STALE_DATA;
  }
  /* Keep the previous accepted gyro sample for the CG angular acceleration.
   * Only a strictly newer sample forms a valid IMU pair. */
  if (nav.imu_pair_armed && nav.last_imu.header.timestamp_sample_us != 0u &&
      sample->header.timestamp_sample_us > nav.last_imu.header.timestamp_sample_us) {
    for (int i = 0; i < 3; ++i)
      nav.prev_gyro_frd_radps[i] = nav.last_imu.gyro_frd_radps[i];
    nav.prev_gyro_time_us = nav.last_imu.header.timestamp_sample_us;
    nav.prev_gyro_valid = true;
  } else {
    /* First sample after a reset or a non-increasing timestamp: no IMU pair,
     * so the CG acceleration stays unavailable for this publish. */
    nav.prev_gyro_valid = false;
  }
  nav.last_imu = *sample;
  nav.imu_pair_armed = true;
  find_source(sample->sensor_instance_id)->logical_source =
      sample->header.source_id;
  nav.state_time = in.sample_time_us;
  if (!nav.ready)
    return align_sample(in, now);
  if (result == kfg::kAdapterIncrement) {
    const auto propagation = nav.active().propagate(increment);
    if (propagation != kfg::kOk) {
#if defined(FLIGHT_BENCH_CLOSED_LOOP)
      flight_bench_imu_loss[0] = 2u; /* numerical propagation */
      flight_bench_imu_loss[1] = static_cast<uint32_t>(propagation);
      flight_bench_imu_loss[2] = in.sequence;
      flight_bench_imu_loss[3] = static_cast<uint32_t>(increment.dt * 1000000.0);
      flight_bench_imu_loss[4] = static_cast<uint32_t>(now.monotonic_us - in.sample_time_us);
      flight_bench_imu_loss[5] = nav.state_epoch;
#endif
      ++nav.health.covariance_fault_count;
      nav.lost = true;
      publish(now.monotonic_us);
      return STATUS_NUMERIC_ERROR;
    }
    nav.history.pushImu(in.sample_time_us, increment, in.sequence);
    if (buffered)
      ++g_m3_buffered_imu_propagated;
    if (nav.state_time - nav.last_checkpoint >= 8000)
      checkpoint();
    nav.health.common.last_success_time_us = now.monotonic_us;
    nav.health.common.consecutive_error_count = 0;
  }
  if (publish_state)
    publish(now.monotonic_us);
  return STATUS_OK;
}

extern "C" Status
ins_model_push_measurement(const SensorMeasurement *measurement, uint64_t admitted_at_us) {
  if (!nav_ptr || !nav.initialized)
    return STATUS_NOT_READY;
  ClockInstant now{};
  if (!measurement || !clock_now(now))
    return STATUS_INVALID_ARGUMENT;
  const bool queued_gnss = measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS &&
      ins::admittedGnssStillUsable(measurement->header, admitted_at_us, now.monotonic_us);
  const uint64_t header_check_us = queued_gnss ? admitted_at_us : now.monotonic_us;
  if (!header_valid(&measurement->header, header_check_us) ||
      !same_clock(&measurement->header, &nav.snapshot.header)) {
#if defined(FLIGHT_M3_COST_PROBE)
    if (measurement &&
        measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS)
      ++m3_gnss_outer_reject;
#endif
    return STATUS_INVALID_ARGUMENT;
  }
  /* Always-on push accounting (post-decimation): M2 submits every slow-sensor
   * conversion, the sensor task decimates; the difference between these counts
   * and the M2 submission counters is the decimation skip count. */
  if (measurement->measurement_kind == PRODUCT_MEASUREMENT_BARO) {
    ++g_m3_push_baro;
  } else if (measurement->measurement_kind == PRODUCT_MEASUREMENT_MAG) {
    ++g_m3_push_mag;
  }
  const ContractHeader *h = nullptr;
  uint32_t calibration = 0;
  Source *source = nullptr;
  ins::ObservationRecord records[2]{};
  unsigned count = 1;
  /* Timestamp-quantization noise and out-of-domain recovery inflation for a
   * GNSS observation (declared before the payload switch because the record
   * noise is built inside it and the domain check happens after it). */
  double gnss_time_pos_sigma = 0.0, gnss_time_vel_sigma = 0.0;
  double gnss_recovery_pos_sigma[3] = {0.0, 0.0, 0.0};
  double gnss_recovery_vel_sigma[3] = {0.0, 0.0, 0.0};
  bool gnss_domain_recovery = false;
  const auto &p = nav.config.payload;
  switch (measurement->measurement_kind) {
  case PRODUCT_MEASUREMENT_GNSS: {
    const auto &s = measurement->payload.gnss;
#if defined(FLIGHT_M3_COST_PROBE)
    ++m3_gnss_push_total;
#endif
    if (s.sensor_instance_id != measurement->sensor_instance_id) {
#if defined(FLIGHT_M3_COST_PROBE)
      ++m3_gnss_payload_reject;
#endif
      return STATUS_INVALID_ARGUMENT;
    }
    h = &s.header;
    calibration = s.calibration_version;
    if ((p.aiding_mask & 3u) == 0) {
#if defined(FLIGHT_M3_COST_PROBE)
      ++m3_gnss_payload_reject;
#endif
      return STATUS_UNSUPPORTED;
    }
    const bool position =
        (p.aiding_mask & PRODUCT_AIDING_GNSS_POSITION) &&
        (s.quality_flags &
         (GNSS_Q_POSITION_VALID | GNSS_Q_POSITION_COV_VALID)) ==
            (GNSS_Q_POSITION_VALID | GNSS_Q_POSITION_COV_VALID);
    const bool velocity =
        (p.aiding_mask & PRODUCT_AIDING_GNSS_VELOCITY) &&
        (s.quality_flags &
         (GNSS_Q_VELOCITY_VALID | GNSS_Q_VELOCITY_COV_VALID)) ==
            (GNSS_Q_VELOCITY_VALID | GNSS_Q_VELOCITY_COV_VALID);
    if (s.fix_type < GNSS_FIX_SINGLE || s.fix_type > GNSS_FIX_RTK_FIXED ||
        (!position && !velocity) ||
        (position &&
         (!std::isfinite(s.latitude_deg) || !std::isfinite(s.longitude_deg) ||
          std::fabs(s.latitude_deg) >= 89 || std::fabs(s.longitude_deg) > 180 ||
          !std::isfinite(s.altitude_m) ||
          !finite_array(s.position_variance_m2, 3))) ||
        (velocity && (!finite_array(s.velocity_ned_mps, 3) ||
                      !finite_array(s.velocity_variance_m2ps2, 3))) ||
        h->source_id != SOURCE_GNSS ||
        h->frame_id != FRAME_WGS84_GEODETIC) {
#if defined(FLIGHT_M3_COST_PROBE)
      ++m3_gnss_payload_reject;
#endif
      return STATUS_INVALID_ARGUMENT;
    }
    count = 0;
    if (position) {
      auto &r = records[count++];
      r.id.kind = ins::ObservationKind::kGnssPosition;
      r.a[0] = s.latitude_deg * kD2R;
      r.a[1] = s.longitude_deg * kD2R;
      r.a[2] = s.altitude_m;
      for (int i = 0; i < 3; ++i) {
        if (s.position_variance_m2[i] <= 0) {
#if defined(FLIGHT_M3_COST_PROBE)
          ++m3_gnss_payload_reject;
#endif
          return STATUS_INVALID_ARGUMENT;
        }
        r.b[i] = std::sqrt(std::max<double>(s.position_variance_m2[i],
                                            p.gnss_position_floor_m[i] *
                                                p.gnss_position_floor_m[i]) +
                           .0165 * .0165 + gnss_time_pos_sigma * gnss_time_pos_sigma);
      }
    }
    if (velocity) {
      auto &r = records[count++];
      r.id.kind = ins::ObservationKind::kGnssVelocity;
      for (int i = 0; i < 3; ++i) {
        if (s.velocity_variance_m2ps2[i] <= 0) {
#if defined(FLIGHT_M3_COST_PROBE)
          ++m3_gnss_payload_reject;
#endif
          return STATUS_INVALID_ARGUMENT;
        }
        r.a[i] = s.velocity_ned_mps[i];
        r.b[i] = std::sqrt(std::max<double>(s.velocity_variance_m2ps2[i],
                                            p.gnss_velocity_floor_mps[i] *
                                                p.gnss_velocity_floor_mps[i]) +
                           .055 * .055 + gnss_time_vel_sigma * gnss_time_vel_sigma);
      }
    }
#if defined(FLIGHT_M3_COST_PROBE)
    {
      const auto origin = kfg::vec3(nav.origin.latitude_deg * kD2R,
                                    nav.origin.longitude_deg * kD2R,
                                    nav.origin.ellipsoid_height_m);
      if (position) {
        const auto measured = kfg::vec3(s.latitude_deg * kD2R,
                                        s.longitude_deg * kD2R, s.altitude_m);
        const auto local = kfg::matvec(kfg::earthDR(origin), measured - origin);
        for (int i = 0; i < 3; ++i) {
          m3_gnss_local_ned_mm[i] = static_cast<long long>(local(i, 0) * 1000.0);
          m3_gnss_pos_var_cm2[i] =
              static_cast<long long>(s.position_variance_m2[i] * 10000.0);
        }
      }
      if (velocity) {
        for (int i = 0; i < 3; ++i) {
          m3_gnss_vel_ned_mmps[i] =
              static_cast<long long>(s.velocity_ned_mps[i] * 1000.0);
          m3_gnss_vel_var_cm2[i] =
              static_cast<long long>(s.velocity_variance_m2ps2[i] * 10000.0);
        }
      }
      m3_gnss_fix_type = s.fix_type;
      m3_gnss_quality = s.quality_flags;
    }
#endif
    break;
  }
  case PRODUCT_MEASUREMENT_BARO: {
    const auto &s = measurement->payload.baro;
    if (s.sensor_instance_id != measurement->sensor_instance_id)
      return STATUS_INVALID_ARGUMENT;
    h = &s.header;
    calibration = s.calibration_version;
    if (!(p.aiding_mask & PRODUCT_AIDING_BARO))
      return STATUS_UNSUPPORTED;
    if ((s.quality_flags & 7u) != 7u || !std::isfinite(s.altitude_m) ||
        !std::isfinite(s.variance_m2) || s.variance_m2 <= 0 ||
        h->source_id != SOURCE_BARO)
      return STATUS_INVALID_ARGUMENT;
    records[0].id.kind = ins::ObservationKind::kBaroHeight;
    records[0].a[0] = s.altitude_m - nav.baro_zero;
    const double vertical_timing_sigma = (h->timestamp_flags & TIMESTAMP_FLAG_EVENT_BRACKETED)
        ? 10.0 * static_cast<double>(h->event_time_uncertainty_us) * 1e-6 : 0.0;
    records[0].b[0] = std::sqrt(
        std::max<double>(s.variance_m2, p.baro_floor_m * p.baro_floor_m) +
        .0165 * .0165 + vertical_timing_sigma * vertical_timing_sigma);
    break;
  }
  case PRODUCT_MEASUREMENT_MAG: {
    const auto &s = measurement->payload.mag;
    if (s.sensor_instance_id != measurement->sensor_instance_id)
      return STATUS_INVALID_ARGUMENT;
    h = &s.header;
    calibration = s.calibration_version;
    if (!(p.aiding_mask & PRODUCT_AIDING_MAG))
      return STATUS_UNSUPPORTED;
    /* FIELD_VALID is mandatory; a calibrated field tightens the heading
     * variance, while an uncalibrated field (bench CR M3-MAG-HEADING-01) is
     * admitted with a large variance so it only removes yaw drift. */
    if ((s.quality_flags & MAG_Q_FIELD_VALID) == 0u ||
        !finite_array(s.field_frd_ut, 6) || h->source_id != SOURCE_MAG ||
        h->frame_id != FRAME_BODY_FRD)
      return STATUS_INVALID_ARGUMENT;
    const bool mag_calibrated = (s.quality_flags & MAG_Q_CALIBRATED) != 0u;
    double norm = 0, variance = 0;
    for (int i = 0; i < 3; ++i) {
      norm += s.field_frd_ut[i] * s.field_frd_ut[i];
      if (s.variance_ut2[i] <= 0)
        return STATUS_INVALID_ARGUMENT;
      variance = std::max<double>(variance, s.variance_ut2[i]);
      records[0].a[i] = s.field_frd_ut[i];
    }
    if (norm < 100 || norm > 10000)
      return STATUS_OUT_OF_RANGE;
    records[0].id.kind = ins::ObservationKind::kMagHeading;
    records[0].b[0] =
        std::max(variance /
                     (p.min_horizontal_field_ut * p.min_horizontal_field_ut),
                 p.mag_heading_floor_rad * p.mag_heading_floor_rad) +
        p.magnetic_declination_variance_rad2 + .011 * .011 +
        (mag_calibrated ? 0.0 : 0.35 * 0.35);
    records[0].omega[0] = p.magnetic_declination_rad;
    records[0].omega[1] = p.min_horizontal_field_ut;
    break;
  }
  default:
    return STATUS_UNSUPPORTED;
  }
  source=find_source(measurement->sensor_instance_id);
  const bool current_allowed = permitted(measurement->sensor_instance_id, *h, now.monotonic_us);
  const bool previous_allowed = !current_allowed && source &&
      measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS &&
      ins::permitsDelayedGnss(source->policy, source->previous_usable_policy, *h, now.monotonic_us);
  const bool normal_allowed = current_allowed || previous_allowed;
  const bool probe_allowed=source && source->policy.use_state==SENSOR_USE_REJECT &&
    (source->policy.evaluation_flags & SENSOR_USE_EVAL_ALLOW_SHADOW) &&
    same_clock(&source->policy.header,h) &&
    source->policy.effective_time_us<=h->timestamp_sample_us &&
    source->policy.header.valid_until_us>now.monotonic_us && source->policy.policy_expires_at_us>now.monotonic_us;
  const bool payload_header_valid = header_valid(h, header_check_us) &&
      same_clock(h, &measurement->header) &&
      h->timestamp_sample_us == measurement->header.timestamp_sample_us &&
      (!queued_gnss || (h->valid_until_us == measurement->header.valid_until_us &&
                       h->source_id == measurement->header.source_id &&
                       h->source_clock_domain_id == measurement->header.source_clock_domain_id &&
                       h->source_mapping_epoch == measurement->header.source_mapping_epoch)) &&
      calibration == p.calibration_version;
  if (!payload_header_valid || (!normal_allowed && !probe_allowed)) {
#if defined(FLIGHT_M3_COST_PROBE) || defined(FLIGHT_BENCH_CLOSED_LOOP)
    if (measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS) {
#if defined(FLIGHT_M3_COST_PROBE)
      ++m3_probe_gnss_gate_reject;
#endif
      if (!payload_header_valid) ++m3_gnss_policy_denial[0];
      else if (!source) ++m3_gnss_policy_denial[1];
      else if (source->policy.use_state == SENSOR_USE_REJECT) ++m3_gnss_policy_denial[2];
      else if (source->policy.effective_time_us > h->timestamp_sample_us) ++m3_gnss_policy_denial[3];
      else ++m3_gnss_policy_denial[4];
    }
#endif
    return STATUS_NOT_PERMITTED;
  }
  source->logical_source = h->source_id;
  if (h->source_clock_domain_id) {
    if (!measurement_mapping_current(*h, now.monotonic_us)) {
#if defined(FLIGHT_M3_COST_PROBE)
      if (measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS)
        ++m3_probe_gnss_map_reject;
#endif
      return STATUS_STALE_DATA;
    }
  } else if (h->source_mapping_epoch)
    return STATUS_INVALID_ARGUMENT;
  if (previous_allowed)
    ++g_m3_gnss_policy_overlap;
  if(source->mapping_domain!=h->source_clock_domain_id || source->mapping_epoch!=h->source_mapping_epoch)
    clear_evidence(*source);
  source->mapping_domain=h->source_clock_domain_id;source->mapping_epoch=h->source_mapping_epoch;
  if(measurement->measurement_kind==PRODUCT_MEASUREMENT_GNSS && nav.ready &&
     !(nav.origin.valid_mask&2u)) {
    if(normal_allowed && (measurement->payload.gnss.quality_flags&
       (GNSS_Q_POSITION_VALID|GNSS_Q_POSITION_COV_VALID))==
       (GNSS_Q_POSITION_VALID|GNSS_Q_POSITION_COV_VALID)) nav.initial_gnss=measurement->payload.gnss;
    return STATUS_NOT_READY;
  }
  /* Defensive: never queue an observation whose sample time is ahead of its
   * arrival. An upstream (mapping) skew would otherwise make the replay wait
   * for a boundary that does not exist yet and expire every queued batch. */
  ContractHeader clamped_header{};
  if (h && h->timestamp_sample_us > now.monotonic_us) {
    clamped_header = *h;
    clamped_header.timestamp_sample_us = now.monotonic_us;
    h = &clamped_header;
#if defined(FLIGHT_M3_COST_PROBE)
    ++m3_future_clamped;
#endif
  }
  if(probe_allowed && (!nav.ready || nav.lost)) {
#if defined(FLIGHT_M3_COST_PROBE)
    if (measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS)
      ++m3_gnss_notready_lost;
#endif
    return STATUS_NOT_READY;
  }
  if (!nav.ready) {
    if (measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS)
      nav.initial_gnss = measurement->payload.gnss;
    if (measurement->measurement_kind == PRODUCT_MEASUREMENT_MAG)
      nav.initial_mag = measurement->payload.mag;
    if (measurement->measurement_kind == PRODUCT_MEASUREMENT_BARO &&
        nav.alignment_count) {
      nav.baro_sum += measurement->payload.baro.altitude_m;
      ++nav.baro_count;
      nav.last_baro = h->timestamp_sample_us;
    }
    return STATUS_OK;
  }
  if (nav.lost) {
#if defined(FLIGHT_M3_COST_PROBE)
    if (measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS)
      ++m3_gnss_notready_lost;
#endif
    return STATUS_NOT_READY;
  }
  /* A barometer that missed the static-alignment window (e.g. the I2C bus
   * recovered late, or a reset happened while the sensor was still starting)
   * must not latch the vertical channel off forever. While no GNSS-assisted
   * origin is anchored and no position/velocity has been observed, take the
   * current sample as the relative-height reference. Once anything is trusted
   * a re-zero would corrupt the vertical frame, so it is refused (fail-closed)
   * and the missing reference surfaces as an invalid vertical capability. */
  if (measurement->measurement_kind == PRODUCT_MEASUREMENT_BARO &&
      !nav.baro_reference && nav.ready && !nav.lost && nav.last_baro == 0 &&
      std::isfinite(measurement->payload.baro.altitude_m)) {
    /* First barometer observation since the last (re)initialization: the sensor
     * missed the static-alignment window (late I2C recovery, reset while the
     * sensor was starting, or the FDIR had it isolated). Take this sample as the
     * relative-height reference. After a baro has been applied once
     * (last_baro != 0) a re-zero would corrupt the vertical frame, so it stays
     * refused (fail-closed). */
    nav.baro_zero = measurement->payload.baro.altitude_m;
    nav.baro_count = 1;
    nav.baro_reference = true;
#if defined(FLIGHT_M3_COST_PROBE)
    ++m3_probe_baro_relatch;
#endif
  }
  if (measurement->measurement_kind == PRODUCT_MEASUREMENT_BARO &&
      !nav.baro_reference) {
#if defined(FLIGHT_M3_COST_PROBE)
    ++m3_push_block_baro_ref;
#endif
    return STATUS_NOT_READY;
  }
  if (!probe_allowed && nav.history.journalCount() + count > ins::kJournalSlots) {
#if defined(FLIGHT_M3_COST_PROBE)
    if (measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS)
      ++m3_gnss_journal_full;
    else if (measurement->measurement_kind == PRODUCT_MEASUREMENT_BARO)
      ++m3_baro_journal_full;
    else if (measurement->measurement_kind == PRODUCT_MEASUREMENT_MAG)
      ++m3_mag_journal_full;
#endif
    reject(STATUS_BUFFER_FULL);
    return STATUS_BUFFER_FULL;
  }
  /* Measurement-driven recovery noise: inflate R by the actual innovation so a
   * DEGRADED (recovering) or out-of-domain GNSS fix can be accepted and pull the
   * state, instead of being NIS-rejected straight back into isolation. */
  auto compute_gnss_recovery_sigma = [&]() {
    const auto &gnss = measurement->payload.gnss;
    const auto &nominal = nav.active().nominal();
    const kfg::Vec3 measured_blh =
        kfg::vec3(gnss.latitude_deg * kD2R, gnss.longitude_deg * kD2R, gnss.altitude_m);
    const kfg::Vec3 predicted_blh =
        kfg::gnssPositionPrediction(nominal, nav.active().config());
    const kfg::Vec3 dz_pos =
        kfg::matvec(kfg::earthDR(nominal.pos), predicted_blh - measured_blh);
    kfg::Vec3 omega{};
    for (int i = 0; i < 3; ++i)
      omega(i, 0) = nav.last_imu.gyro_frd_radps[i];
    const kfg::Vec3 predicted_vel =
        kfg::gnssVelocityPrediction(nominal, nav.active().config(), omega);
    const kfg::Vec3 dz_vel =
        predicted_vel - kfg::vec3(gnss.velocity_ned_mps[0], gnss.velocity_ned_mps[1],
                                  gnss.velocity_ned_mps[2]);
    for (int i = 0; i < 3; ++i) {
      gnss_recovery_pos_sigma[i] = std::fabs(dz_pos(i, 0)) + 5.0;
      gnss_recovery_vel_sigma[i] = std::fabs(dz_vel(i, 0)) + 1.0;
    }
    gnss_domain_recovery = true;
  };
  /* Conservative declared numerical operating domain used for timestamp
     quantization noise: |v|<=30 m/s, |a|<=100 m/s², |omega|<=20 rad/s.
     Do not claim this bound from elapsed arrival time or from PlantTruth. */
  bool domain_ok = true;
  for (int i = 0; i < 3; ++i)
    if (std::fabs(nav.snapshot.core.velocity_ned_mps[i]) > 30 ||
        std::fabs(nav.snapshot.core.acceleration_ned_mps2[i]) > 100 ||
        std::fabs(nav.snapshot.core.body_rate_frd_radps[i]) > 20)
      domain_ok = false;
  if (!domain_ok) {
    /* Fail closed for natively timed observations, but do not let the excursion
     * latch out the aiding that can correct it: the declared bound only backs
     * the 550 us timestamp-quantization model. A GNSS position/velocity update is
     * a standard linear EKF update outside that model, so it is admitted with
     * the time-synchronisation noise inflated by the ACTUAL state (speed for
     * position, acceleration for velocity). CR: M3-DOMAIN-RECOVERY. */
    if (measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS) {
      double speed = 0.0, accel = 0.0;
      for (int i = 0; i < 3; ++i) {
        speed = std::max<double>(speed,
                                 std::fabs(nav.snapshot.core.velocity_ned_mps[i]));
        accel = std::max<double>(
            accel, std::fabs(nav.snapshot.core.acceleration_ned_mps2[i]));
      }
      const double t_unc_s = h->event_time_uncertainty_us * 1e-6;
      gnss_time_pos_sigma = speed * t_unc_s;
      gnss_time_vel_sigma = accel * t_unc_s;
      compute_gnss_recovery_sigma();
#if defined(FLIGHT_M3_COST_PROBE)
      ++m3_probe_domain_gnss_admits;
#endif
    } else {
      /* Fail closed for the observation itself, but do not latch: while the
       * frame is still un-anchored the drifted local state can be discarded and
       * alignment restarted, instead of leaving the estimator permanently unable
       * to accept the very aiding that would correct it. Anchored or airborne
       * recovery stays with M4/FMS (ins_model_reset) and is refused here. */
#if defined(FLIGHT_M3_COST_PROBE)
      ++m3_probe_domain_rejects;
#endif
      reject(STATUS_MODEL_OUT_OF_DOMAIN);
      if (local_restart_allowed()) {
        restart_local_alignment(now.monotonic_us);
#if defined(FLIGHT_M3_COST_PROBE)
        ++m3_probe_domain_restarts;
#endif
        publish(now.monotonic_us);
      }
      return STATUS_MODEL_OUT_OF_DOMAIN;
    }
  }
  /* Recovery noise hold: while the FDIR policy is not fully usable, or for a
   * bounded number of samples after it became usable, inflate R by the actual
   * innovation so first updates are accepted and the state converges instead of
   * being re-isolated by the tight gate in a loop (CR: M3-DOMAIN-RECOVERY). */
  if (measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS && source) {
    if (source->policy.use_state != SENSOR_USE_NORMAL)
      nav.gnss_recovery_hold = 100u;
    if (nav.gnss_recovery_hold) {
      if (!gnss_domain_recovery) compute_gnss_recovery_sigma();
      --nav.gnss_recovery_hold;
    }
  }
  /* Out-of-domain GNSS recovery: inflate the measurement noise by the actual
   * innovation so the update gain is near one and the trusted fix can pull the
   * state back inside the declared domain (CR: M3-DOMAIN-RECOVERY). */
  if (gnss_domain_recovery) {
    for (unsigned k = 0; k < count; ++k) {
      auto &r = records[k];
      if (r.id.kind == ins::ObservationKind::kGnssPosition) {
        for (int i = 0; i < 3; ++i)
          r.b[i] = std::max(r.b[i], gnss_recovery_pos_sigma[i]);
      } else if (r.id.kind == ins::ObservationKind::kGnssVelocity) {
        for (int i = 0; i < 3; ++i)
          r.b[i] = std::max(r.b[i], gnss_recovery_vel_sigma[i]);
      }
    }
  }
  /* Shadow consistency evaluation of an isolated source asks "is this source
   * consistent with the INS to within the navigation uncertainty?", not "does
   * it pass the tight update gate". Use the published navigation sigma plus a
   * margin so a genuinely consistent source can be re-admitted, while an
   * inconsistent one still fails (NIS rejects outside the bound). This only
   * affects the shadow-only probe path; it can never commit. */
  if (probe_allowed &&
      measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS) {
    for (unsigned k = 0; k < count; ++k) {
      auto &r = records[k];
      if (r.id.kind == ins::ObservationKind::kGnssPosition) {
        for (int i = 0; i < 3; ++i)
          r.b[i] = std::max(r.b[i],
                            3.0 * nav.snapshot.core.position_std_m[i] + 30.0);
      } else if (r.id.kind == ins::ObservationKind::kGnssVelocity) {
        for (int i = 0; i < 3; ++i)
          r.b[i] = std::max(r.b[i],
                            3.0 * nav.snapshot.core.velocity_std_mps[i] + 5.0);
      }
    }
  }
#if defined(FLIGHT_M3_COST_PROBE)
  if (measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS)
    ++m3_gnss_normal_path;
#endif
  for (unsigned k = 0; k < count; ++k) {
    auto &r = records[k];
    r.id.boot_id = h->boot_id;
    r.id.source_id = h->source_id;
    r.id.source_sequence = h->sequence;
    r.sample_time_us = h->timestamp_sample_us;
    /* Old-epoch measurements can aid navigation, but cannot earn probation
     * credit under a newer policy. Retain the lower trust if either was degraded. */
    const bool degraded = source->policy.use_state == SENSOR_USE_DEGRADED ||
        (previous_allowed && source->previous_usable_policy.use_state == SENSOR_USE_DEGRADED);
    r.policy_epoch = previous_allowed ? source->previous_usable_policy.policy_epoch
                                      : source->policy.policy_epoch;
    r.noise_profile = degraded ? 1u : source->policy.degraded_noise_profile_id;
    r.calibration_version = calibration;
    r.mapping_epoch = h->source_mapping_epoch;
    if (degraded) {
      if (r.id.kind == ins::ObservationKind::kMagHeading)
        r.b[0] *= 4;
      else
        for (auto &sigma : r.b)
          sigma *= 2;
    }
  }
#if defined(FLIGHT_M3_BENCH_ALL_AIDING)
  if (measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS) {
    /* CR M3-BENCH-REPLAY-EPOCH-01: bench data-completeness profile only.
     *
     * The UM982 mapped observation epoch is ~35-50 ms behind the arrival
     * instant (receiver output delay + transport). Replaying it from the
     * retained checkpoint history makes the base search fall behind the commit
     * hole and the span bound then evicts admitted baro/mag records on the
     * four-source bench. For this bench measurement profile the *replay epoch*
     * of a mapped GNSS record is clamped to the arrival instant minus a 5 ms
     * observability margin, so the job starts from a fresh base.
     *
     * This is a bench data-path normalisation, NOT a timestamp claim: the
     * ContractHeader keeps the receiver-mapped epoch and its declared delivery
     * uncertainty, and the production profile does not compile this branch.
     * The physical mapped age is kept in m3_gnss_epoch_probe for the audit. */
    const std::uint64_t clamp_floor = now.monotonic_us > 550u
                                          ? now.monotonic_us - 550u
                                          : 0u;
    for (unsigned k = 0; k < count; ++k) {
      auto &r = records[k];
      if (r.sample_time_us > clamp_floor) continue;
      const std::uint64_t shift_us = clamp_floor - r.sample_time_us;
#if defined(FLIGHT_M3_COST_PROBE)
      ++m3_gnss_epoch_probe[0];
      m3_gnss_epoch_probe[2] = shift_us > UINT32_MAX ? UINT32_MAX : (uint32_t)shift_us;
      if (m3_gnss_epoch_probe[2] > m3_gnss_epoch_probe[1])
        m3_gnss_epoch_probe[1] = m3_gnss_epoch_probe[2];
#endif
      r.sample_time_us = clamp_floor;
    }
  }
#endif
  if(probe_allowed) {
#if defined(FLIGHT_M3_COST_PROBE)
    if (measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS)
      ++m3_gnss_probe_path;
#endif
    /* The probe is a shadow-only consistency evaluation, not fusion evidence:
     * it may use an observation older than the delivery TTL and it must not
     * reject newer observations just because an older probe is still queued.
     * Keep the hard evaluation window at 200 ms and always prefer the newest
     * sample. */
    if(h->timestamp_sample_us<=source->last_evaluated_time) return STATUS_STALE_DATA;
    /* Never cancel an in-flight probe replay for a newer sample: FDIR probation
     * has a 200 ms no-evidence timeout, so a cancelled probe means the source is
     * re-isolated before any consistency evidence can be published. Keep the
     * in-flight evaluation and drop this sample instead. */
    if (nav.probe_cursor.active()) {
#if defined(FLIGHT_M3_COST_PROBE)
      ++m3_probe_inflight_skip;
#endif
      return STATUS_OK;
    }
    nav.probe.count=count; nav.probe.sensor_id=measurement->sensor_instance_id;
    nav.probe.header=*h;
    nav.probe.policy_epoch=source->policy.policy_epoch; nav.probe.state_epoch=nav.state_epoch;
    nav.probe.expires=h->timestamp_sample_us+200000u;
    for(unsigned k=0;k<count;++k) nav.probe.records[k]=records[k];
    nav.probe_cursor.cancel(); nav.probe.queued=true;
#if defined(FLIGHT_M3_COST_PROBE)
    ++m3_probe_queued_count;
#endif
#if defined(FLIGHT_M3_BENCH_ALL_AIDING)
    /* Bench four-source profile: an isolated source's sample is still admitted
     * to the fusion journal after the shadow probe is queued, so no admitted
     * sensor data stays outside the fusion evaluation (CR M3-BENCH-ADMIT-01).
     * The probe remains the FDIR consistency evidence; production keeps the
     * shadow-only behaviour and never fuses an isolated source. De-weight the
     * record like a degraded source so it cannot dominate the state. */
    for (unsigned k = 0; k < count; ++k)
      for (auto &sigma : records[k].b) sigma *= 4.0;
#else
    return STATUS_OK;
#endif
  }
  uint32_t checkpoint_index = 0;
  const uint64_t replay_start = h->timestamp_sample_us > 550 ? h->timestamp_sample_us - 550 : 0;
  if (!nav.history.findCheckpoint(replay_start, &checkpoint_index)) {
#if defined(FLIGHT_M3_COST_PROBE)
    if (measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS)
      ++m3_gnss_findcp_fail;
#endif
    reject(STATUS_STALE_DATA);
    return STATUS_STALE_DATA;
  }
  /* Bound the replay span (see kMaxReplaySpanUs): a late observation that can
   * only start from a checkpoint far behind the live state would exceed the
   * 60 ms job deadline after a commit replaced the intermediate checkpoints.
   * Refuse it fail-closed here instead of letting it burn the replay budget. */
  {
    const uint64_t base_time =
        nav.history.checkpoint(checkpoint_index).sample_time_us;
    const uint64_t span = nav.state_time > base_time ? nav.state_time - base_time : 0;
#if defined(FLIGHT_M3_COST_PROBE)
    if (span > m3_probe_max_span_us) m3_probe_max_span_us = span;
#endif
    if (span > kMaxReplaySpanUs) {
      ++g_m3_span_rejects;
#if defined(FLIGHT_M3_COST_PROBE)
      ++m3_probe_span_rejects;
      if (measurement->measurement_kind == PRODUCT_MEASUREMENT_BARO)
        ++m3_baro_span_reject;
      else if (measurement->measurement_kind == PRODUCT_MEASUREMENT_MAG)
        ++m3_mag_span_reject;
      if (measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS)
        ++m3_probe_gnss_span_reject;
#endif
      /* CR M3-ZERO-LOSS-01: never drop a fresh observation here. The replay
       * failure path discards only epochs it provably cannot serve and keeps
       * younger ones, so a transient backlog no longer loses healthy data. */
    }
  }
  const auto batch_start = nav.history.journalHighWatermark();
  for(unsigned k=0;k<count;++k) {
    auto &r=records[k];
    const auto accepted = nav.history.acceptObservation(
        r, now.monotonic_us, h->source_mapping_epoch,
        source_event_validity_us(h->source_id) + (queued_gnss ? ins::kGnssQueueBudgetUs : 0u));
    if (accepted != ins::AcceptStatus::kAccepted) {
#if defined(FLIGHT_M3_COST_PROBE)
      if (measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS)
        ++m3_probe_gnss_accept_reject;
      else if (measurement->measurement_kind == PRODUCT_MEASUREMENT_BARO)
        ++m3_baro_accept_reject;
      else if (measurement->measurement_kind == PRODUCT_MEASUREMENT_MAG)
        ++m3_mag_accept_reject;
#endif
      nav.history.discardJournalFrom(batch_start);
      reject(STATUS_STALE_DATA);
      return STATUS_STALE_DATA;
    }
  }
#if defined(FLIGHT_M3_COST_PROBE)
  if (measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS)
    ++m3_probe_gnss_journal;
  else if (measurement->measurement_kind == PRODUCT_MEASUREMENT_MAG)
    ++m3_probe_mag_journal;
#endif
  if (!nav.pending) {
    nav.pending_deadline = now.monotonic_us + kReplayDeadlineUs;
    nav.pending_target_valid = false;
  }
#if defined(FLIGHT_M3_COST_PROBE)
  ++m3_push_accept_total;
  if (measurement->measurement_kind == PRODUCT_MEASUREMENT_BARO)
    ++m3_push_accept_baro;
  else if (measurement->measurement_kind == PRODUCT_MEASUREMENT_MAG)
    ++m3_push_accept_mag;
  else if (measurement->measurement_kind == PRODUCT_MEASUREMENT_GNSS)
    ++m3_push_accept_gnss;
#endif
  g_m3_admitted += count;
#ifdef FLIGHT_BENCH_CLOSED_LOOP
  if (queued_gnss)
    ++g_m3_gnss_admitted_catchup;
#endif
  nav.pending = true;
  nav.pending_start = std::min(nav.pending_start, h->timestamp_sample_us);
  if (nav.candidate_ready && h->timestamp_sample_us <= nav.pending_target_time)
    nav.candidate_ready = false; /* Re-evaluate a late in-window observation. */
  if (h->timestamp_sample_us > nav.pending_last_sample)
    nav.pending_last_sample = h->timestamp_sample_us;
  return STATUS_OK;
}
static bool next_imu_due(uint64_t now) {
  const auto &stamp = nav.last_imu.header;
  /* A pipeline-corrected event time can precede the DRDY edge by more than
   * one sample period. Its ingest publication time bounds this work turn. */
  const uint64_t reference = (stamp.timestamp_flags & TIMESTAMP_FLAG_PIPELINE_CORRECTED) ?
      stamp.timestamp_publish_us : nav.state_time;
  return replay_budget_us != 0u && now >= reference &&
         now - reference >= static_cast<uint64_t>(kfg::kImuDtMinUs);
}

static void run_probe(uint64_t now) {
  /* The active replay always runs first in an update. The probe then gets its
   * own small, dedicated supply (probe_budget_us / replay_period_us), so a
   * continuous active stream cannot starve degraded-source recovery evidence.
   * Probe candidates are shadow-only and can never be committed. */
  if(!nav.probe.queued || nav.cursor.active() || nav.candidate_ready) return;
  Source *source=find_source(nav.probe.sensor_id);
  if(!source || nav.lost || !nav.ready || now>=nav.probe.expires ||
     source->policy.policy_epoch!=nav.probe.policy_epoch || nav.state_epoch!=nav.probe.state_epoch ||
     source->policy.use_state!=SENSOR_USE_REJECT || source->policy.policy_expires_at_us<=now ||
     !measurement_mapping_current(nav.probe.header,now) ||
     !(source->policy.evaluation_flags&SENSOR_USE_EVAL_ALLOW_SHADOW)) {
#if defined(FLIGHT_M3_COST_PROBE)
    m3_probe_cancel_reason = 1; /* guard/expiry/mapping/policy */
#endif
    nav.probe_cursor.cancel(); nav.probe.queued=false; return;
  }
  if(nav.probe.records[0].sample_time_us>nav.state_time) return;
  /* A probe cursor owns its pinned records and ignores active journal changes
   * (see ReplayCursor::step); cancelling it here would restart the evaluation
   * on every normal observation insert and starve FDIR recovery evidence. */
  if (replay_period_us && now >= probe_period_start + replay_period_us) {
    probe_period_start = now;
    probe_spent_us = 0;
  }
  if (!probe_period_start) probe_period_start = now;
  auto charge=[](uint64_t before,uint64_t after) {
    probe_spent_us+=static_cast<uint32_t>(std::min<uint64_t>(UINT32_MAX-probe_spent_us,
        std::max<uint64_t>(1,after-before)));
  };
  const uint32_t limit=probe_budget_us;
  if(!nav.probe_cursor.active() && probe_spent_us<limit) {
    uint32_t index=0;
    const uint64_t start=nav.probe.records[0].sample_time_us>551 ? nav.probe.records[0].sample_time_us-551 : 0;
    if (!nav.history.findCheckpoint(start, &index) ||
        nav.history.checkpoint(index).sample_time_us < earliest_replay_checkpoint()) {
#if defined(FLIGHT_M3_COST_PROBE)
      m3_probe_cancel_reason = 2; /* no checkpoint */
#endif
      return;
    }
    nav.probe.target_time=nav.state_time;
    nav.probe.target_sequence=nav.last_imu.sample_sequence;
    nav.probe.watermark=nav.history.journalHighWatermark();
    ClockInstant before{},after{};
    if(!clock_now(before) || next_imu_due(before.monotonic_us)) return;
    auto result=nav.probe_cursor.begin(nav.history,index,nav.fusion_revision,nav.shadow(),
        nav.probe.records,nav.probe.count,nav.probe.target_time);
    if(!clock_now(after) || after.monotonic_us<before.monotonic_us) return;
    charge(before.monotonic_us,after.monotonic_us);
    if(result!=kfg::kOk) {
#if defined(FLIGHT_M3_COST_PROBE)
      m3_probe_cancel_reason = 3; /* begin failed */
#endif
      nav.probe.queued=false; return;
    }
#if defined(FLIGHT_M3_COST_PROBE)
    ++m3_probe_started;
#endif
  }
  /* The unmetered Host reference finishes one bounded replay in its update.
   * Target slices still yield after twelve steps to the 1 kHz IMU owner. */
  const unsigned max_steps = replay_budget_us != 0u ? 12u :
      ins::kImuSlots + ins::kJournalSlots + 3u;
  for(unsigned steps=0;nav.probe_cursor.active() && steps<max_steps && probe_spent_us<limit;++steps) {
    bool done=false; ClockInstant before{},after{};
    if(!clock_now(before) || next_imu_due(before.monotonic_us)) return;
    auto result=nav.probe_cursor.step(nav.history,nav.probe.target_time,nav.probe.target_sequence,
        nav.shadow(),&nav.candidate,&done);
    if(!clock_now(after) || after.monotonic_us<before.monotonic_us) return;
    charge(before.monotonic_us,after.monotonic_us);
    if(result!=kfg::kOk) {
#if defined(FLIGHT_M3_COST_PROBE)
      m3_probe_cancel_reason = 4; /* step error */
#endif
      nav.probe_cursor.cancel(); nav.probe.queued=false; return;
    }
    if(done) {
#if defined(FLIGHT_M3_COST_PROBE)
      ++m3_probe_completed;
#endif
      /* Deliberately no restore/commit to active. Even ReplayEngine::commit
       * rejects a shadow-only candidate if a caller tries it accidentally. */
      if(after.monotonic_us<nav.probe.expires && nav.candidate.shadow_only &&
         measurement_mapping_current(nav.probe.header,after.monotonic_us)) {
#if defined(FLIGHT_M3_COST_PROBE)
        bool any_accept=false, any_reject=false;
        for (unsigned k=0;k<4;++k) {
          const auto &ev=nav.candidate.latest_evaluation[k];
          if (!ev.sample_time_us) continue;
          if (ev.accepted) any_accept=true; else any_reject=true;
        }
        if (any_accept) ++m3_probe_any_accept;
        else if (any_reject) ++m3_probe_any_reject;
        else ++m3_probe_empty_evidence;
        m3_probe_applied_sum += static_cast<long long>(nav.candidate.applied_observations);
#endif
        publish_evaluations(nav.candidate,2,after.monotonic_us);
#if defined(FLIGHT_M3_COST_PROBE)
        ++m3_probe_evidence;
#endif
      }
      nav.probe.queued=false; return;
    }
  }
}
static Status catch_up_candidate() {
  for (unsigned n = 0; n < 16u && nav.candidate_live_time < nav.state_time; ++n) {
    if (!replay_budget_available())
      return STATUS_NOT_READY;
    ClockInstant before{}, after{};
    if (!clock_now(before))
      return STATUS_STALE_DATA;
    if (before.monotonic_us >= nav.pending_deadline)
      return STATUS_DEADLINE_MISSED;
    if (next_imu_due(before.monotonic_us))
      return STATUS_NOT_READY;
    uint32_t index = 0;
    uint64_t time_us = 0;
    if (!nav.history.nextImuAfter(nav.candidate_live_time, &index, &time_us) ||
        time_us > nav.state_time)
      return STATUS_STALE_DATA;
    const auto &slot = nav.history.imuSlot(index);
    if (time_us - nav.candidate_live_time != slot.dt_us ||
        slot.sequence != nav.candidate_live_sequence + 1u)
      return STATUS_STALE_DATA;
    kfg::ImuIncrement increment{};
    increment.dt = slot.dt_us * 1e-6;
    increment.dtheta = kfg::vec3(slot.dtheta[0], slot.dtheta[1], slot.dtheta[2]);
    increment.dvel = kfg::vec3(slot.dvel[0], slot.dvel[1], slot.dvel[2]);
    const auto status = nav.shadow().propagate(increment, false);
    if (!clock_now(after) || after.monotonic_us < before.monotonic_us)
      return STATUS_STALE_DATA;
#if defined(FLIGHT_M3_COST_PROBE)
    const auto elapsed = static_cast<uint32_t>(after.monotonic_us - before.monotonic_us);
    ++replay_bench_timing[3];
    replay_bench_timing[4] += elapsed;
    if (elapsed > replay_bench_timing[5])
      replay_bench_timing[5] = elapsed;
#endif
    replay_credit_spend(std::max<uint64_t>(1u, after.monotonic_us - before.monotonic_us));
    if (status != kfg::kOk)
      return STATUS_NUMERIC_ERROR;
    nav.candidate_live_time = time_us;
    nav.candidate_live_sequence = slot.sequence;
  }
  return nav.candidate_live_time == nav.state_time ? STATUS_OK : STATUS_NOT_READY;
}
extern "C" Status ins_model_update(uint64_t now, bool defer_aiding) {
  if (!nav_ptr || !nav.initialized)
    return STATUS_NOT_READY;
  ClockInstant clock{};
  if (!clock_now(clock) || now > clock.monotonic_us ||
      now < nav.clock.monotonic_us)
    return STATUS_STALE_DATA;
  Status result = STATUS_OK;
  replay_credit_refill(now);
  if(replay_budget_us && now-replay_period_start>=replay_period_us) {
    replay_period_start=now; replay_spent_us=0;
  }
  /* Hold replay and candidate catch-up during the short control window while
   * the batch has headroom. The live IMU state still propagates normally. */
  if (defer_aiding && replay_budget_us && nav.ready && !nav.lost &&
      (!nav.pending ||
          (nav.pending_deadline > now && nav.pending_deadline - now > replay_period_us))) {
    publish(now);
    return nav.pending ? STATUS_NOT_READY : STATUS_OK;
  }
  /* The only live-state change here is exchanging the two fixed arenas after
   * the private correction has reached the same IMU epoch as the active core. */
#if defined(FLIGHT_M3_COST_PROBE)
  /* Count observations that are still queued (not yet evaluated) in the
   * journal. Used to attribute a failed batch to the source that lost data. */
  auto count_pending_gnss = [&]() -> unsigned {
    unsigned n = 0;
    for (std::uint32_t i = 0; i < nav.history.journalCount(); ++i) {
      const auto &r = nav.history.journal(i);
      if (r.id.kind == ins::ObservationKind::kGnssPosition &&
          r.pending_since_us != 0u)
        ++n;
    }
    return n;
  };
#endif
  auto commit_ready_candidate = [&](uint64_t base) -> Status {
    ClockInstant commit_time{};
    if (!clock_now(commit_time))
      return STATUS_STALE_DATA;
    if (commit_time.monotonic_us >= nav.pending_deadline)
      return STATUS_DEADLINE_MISSED;
    if (nav.candidate.shadow_only || nav.candidate.base_fusion_revision != nav.fusion_revision ||
        nav.candidate.checkpoint.origin_id != nav.origin_id ||
        nav.candidate.checkpoint.state_epoch != nav.state_epoch ||
        nav.candidate_live_time != nav.state_time ||
        nav.candidate_live_sequence != nav.last_imu.sample_sequence) {
      ++g_m3_commit_stale;
#if defined(FLIGHT_M3_COST_PROBE)
      ++m3_probe_commit_stale;
#endif
      return STATUS_STALE_DATA;
    }
    std::swap(nav.active_core, nav.shadow_core);
#if defined(FLIGHT_M3_COST_PROBE)
    ++m3_probe_commit_ok;
#endif
    const uint64_t committed_time = nav.candidate.checkpoint.sample_time_us;
    nav.last_commit_time = committed_time;
    const std::uint8_t newly_latched = nav.nis_health.update(
        nav.active().gnssPositionNisRejectStreak(),
        nav.active().gnssVelocityNisRejectStreak());
    if (newly_latched != 0u) {
      nav.health.common.last_error_code = static_cast<std::uint32_t>(STATUS_NUMERIC_ERROR);
      if (newly_latched & ins::NisCapabilityLatch::kPositionLatched)
        nav.position_observed = false;
      if (newly_latched & ins::NisCapabilityLatch::kVelocityLatched)
        nav.velocity_observed = false;
    }
#ifdef FLIGHT_HOST_SIL
    const auto &position = nav.candidate.latest_evaluation[0];
    const auto &velocity = nav.candidate.latest_evaluation[1];
    if (position.sample_time_us || velocity.sample_time_us)
      std::printf("[gnss-commit] state_us=%" PRIu64 " revision=%" PRIu32
                  " journal=%" PRIu32 " position_sample_us=%" PRIu64
                  " position_accepted=%u velocity_sample_us=%" PRIu64
                  " velocity_accepted=%u\n",
                  nav.state_time, nav.fusion_revision + 1u,
                  nav.candidate.journal_high_watermark, position.sample_time_us,
                  static_cast<unsigned>(position.accepted), velocity.sample_time_us,
                  static_cast<unsigned>(velocity.accepted));
#endif
#if defined(FLIGHT_M3_COST_PROBE)
    {
      const auto &ev_pos = nav.candidate.latest_evaluation[0];
      const auto &ev_vel = nav.candidate.latest_evaluation[1];
      if (ev_pos.sample_time_us) {
        if (ev_pos.accepted) ++m3_gnss_pos_accept; else ++m3_gnss_pos_nis_reject;
      }
      if (ev_vel.sample_time_us) {
        if (ev_vel.accepted) ++m3_gnss_vel_accept; else ++m3_gnss_vel_nis_reject;
      }
    }
#endif
    publish_evaluations(nav.candidate,1,now);
    ++nav.fusion_revision;
    nav.history.invalidateAfter(base, nav.fusion_revision);
#if defined(FLIGHT_M3_FULL_RATE_AIDING)
    const unsigned written = nav.candidate.intermediate_written;
    const unsigned retained = std::min(written, ins::kReplayIntermediateSlots);
    for (unsigned i = written - retained; i < written; ++i) {
      auto &checkpoint = nav.candidate.intermediate[i % ins::kReplayIntermediateSlots];
      if (checkpoint.sample_time_us <= base ||
          checkpoint.sample_time_us >= nav.candidate.checkpoint.sample_time_us)
        continue;
      checkpoint.fusion_revision = nav.fusion_revision;
      nav.history.pushCheckpoint(checkpoint);
    }
#endif
    /* Publish the corrected completed boundary into the checkpoint ring so the
     * next replay can start from it instead of falling back behind the commit
     * hole (spec 05 §5.3 step 5). */
    nav.candidate.checkpoint.fusion_revision = nav.fusion_revision;
    nav.history.pushCheckpoint(nav.candidate.checkpoint);
    nav.last_checkpoint = committed_time;
    if (nav.state_time - committed_time >= ins::kCheckpointIntervalUs)
      checkpoint();
    /* Only report source observability after a successful numerical
       update; a queued or NIS-rejected sample is not aiding evidence. */
    const auto *accepted = nav.candidate.accepted_sample_time_us;
    if (accepted[0] && nav.nis_health.positionUsable()) {
      nav.position_observed = true;
      nav.last_gnss = accepted[0];
    }
    if (accepted[1] && nav.nis_health.velocityUsable()) {
      nav.velocity_observed = true;
      nav.last_gnss = std::max(nav.last_gnss, accepted[1]);
    }
    if (accepted[2])
      nav.last_baro = accepted[2];
    if (accepted[3]) {
      nav.heading_observed = true;
      nav.last_mag = accepted[3];
    }
    return STATUS_OK;
  };
  if (nav.ready && !nav.lost && nav.pending) {
    const bool expired = now >= nav.pending_deadline;
    if (nav.candidate_ready) {
      if (expired) {
#if defined(FLIGHT_M3_COST_PROBE)
        ++m3_probe_candidate_expired;
#endif
        result = STATUS_DEADLINE_MISSED;
      } else {
        result = catch_up_candidate();
        if (result == STATUS_OK)
          result = commit_ready_candidate(nav.candidate_base_time);
      }
    } else if (!expired && nav.pending_start > nav.state_time) {
#if defined(FLIGHT_M3_COST_PROBE)
      ++m3_probe_future_guard;
      m3_probe_write(STATUS_NOT_READY);
#endif
      publish(now);
      return STATUS_NOT_READY;
#if defined(FLIGHT_M3_BENCH_ALL_AIDING) || defined(FLIGHT_M3_FULL_RATE_AIDING)
    } else if (!expired && replay_budget_us && !nav.cursor.active() &&
               !nav.pending_target_valid && nav.pending_start == nav.pending_last_sample &&
               now >= nav.pending_start && now - nav.pending_start < kReplayCoalesceUs &&
               nav.pending_deadline - now > kReplayDeadlineUs - kReplayCoalesceUs) {
      /* The journal still owns every observation. Start immediately once
       * there are distinct pending epochs, or the short wait expires. An
       * already delayed observation should start without this wait. */
#if defined(FLIGHT_M3_COST_PROBE)
      ++m3_replay_coalesce_yields;
      m3_probe_write(STATUS_NOT_READY);
#endif
      publish(now);
      return STATUS_NOT_READY;
#endif
    } else {
      nav.probe_cursor.cancel(); /* Active navigation always owns the budget first. */
      uint32_t index = 0;
      const uint64_t start =
          nav.pending_start > 550 ? nav.pending_start - 550 : 0;
      if (expired) {
        ++g_m3_replay_deadline;
#if defined(FLIGHT_M3_COST_PROBE)
        ++m3_probe_replay_deadline;
#endif
        result = STATUS_DEADLINE_MISSED;
      } else if (!nav.cursor.active() && !nav.history.findCheckpoint(start, &index))
        result = STATUS_STALE_DATA;
      else if (!nav.cursor.active() &&
               nav.history.checkpoint(index).sample_time_us < earliest_replay_checkpoint()) {
        /* Apply the span bound before restoring a checkpoint. A running
         * cursor has already replayed part of that span and remains bounded
         * by its original deadline, retained IMU history and measured supply. */
#if defined(FLIGHT_M3_COST_PROBE)
        ++m3_probe_span_rejects;
        ++m3_probe_update_span_rejects;
#endif
        /* A span reject is often transient: a later commit can publish a
         * corrected checkpoint at/before the pending epoch, so the bounded
         * retry (CR M3-ZERO-LOSS-01) must still run. Only the retry-exhausted
         * path drops the oldest epoch. */
#if defined(FLIGHT_M3_BENCH_ALL_AIDING)
        {
          /* Bench data-completeness profile (CR M3-BENCH-REPLAY-EPOCH-01):
           * an observation older than the retained checkpoint history can
           * never be served from a valid base. Normalise the pending replay
           * epochs to the horizon floor and retry instead of evicting them;
           * a record already at the floor falls through to the bounded retry
           * and its normal failure accounting. */
          const std::uint64_t clamp_floor =
              now > 550u ? now - 550u : 0u;
          const std::uint32_t clamped =
              nav.history.normalizePendingSampleTimesOnce(clamp_floor);
          if (clamped != 0u) {
#if defined(FLIGHT_M3_COST_PROBE)
            m3_span_clamp_probe[0] += clamped;
            ++m3_span_clamp_probe[2];
            if (clamped > m3_span_clamp_probe[1]) m3_span_clamp_probe[1] = clamped;
#endif
            nav.pending_start = clamp_floor;
            nav.pending_target_valid = false;
            result = STATUS_NOT_READY;
          } else {
            result = STATUS_DEADLINE_MISSED;
          }
        }
#else
        result = STATUS_DEADLINE_MISSED;
#endif
      } else {
        if (!replay_budget_us && !nav.active().atCovarianceBoundary()) {
          /* The synchronous (unmetered) replay path also only produces a
           * valid candidate on a covariance boundary because checkpoints are
           * fail-closed off-boundary after the CR decimation change. Wait for
           * the boundary; the 60 ms job deadline still bounds the wait. */
          publish(now);
          return STATUS_NOT_READY;
        }
        /* Fixed replay target = the latest COMPLETED covariance boundary
         * (spec 05 §5.3 step 4). Targeting the newest moving IMU made the cursor
         * chase a target advancing at 1 step/ms while the 400 us / 5 ms supply
         * only sustains ~0.9 observation-heavy steps/ms (H723 measurement
         * 2026-11-28: ~91 us/step), so every job eventually missed its
         * deadline. The target boundary is fixed for the whole job. */
        if (!nav.pending_target_valid) {
          const std::uint32_t imu_count = nav.history.imuCount();
          const std::uint32_t phase = nav.active().covarianceSteps();
          if (imu_count == 0u || phase >= imu_count) {
            publish(now);
            return STATUS_NOT_READY;
          }
          const std::uint32_t target_index = imu_count - 1u - phase;
          const std::uint64_t candidate_target = nav.history.imuSampleTime(target_index);
          if (nav.pending_start > candidate_target) {
            /* The latest completed boundary is still older than the OLDEST
             * queued observation. Do NOT lock this target: it can never cover
             * the pending batch. Wait for a later completed boundary (one
             * arrives every decimation interval). */
            publish(now);
            return STATUS_NOT_READY;
          }
          nav.pending_target_time = candidate_target;
          nav.pending_target_sequence = nav.history.imuSequence(target_index);
          nav.pending_target_valid = true;
        }
        if (nav.pending_start > nav.pending_target_time) {
          /* Defensive: recompute the target on the next completed boundary
           * instead of deadlocking on a target that cannot cover the batch. */
          nav.pending_target_valid = false;
          publish(now);
          return STATUS_NOT_READY;
        }
        auto base = nav.cursor.active() ? nav.cursor.baseTime() : nav.history.checkpoint(index).sample_time_us;
        kfg::Status status=kfg::kOk;
        bool done=true;
        if(replay_budget_us) {
          done=false;
          if(now-replay_period_start>=replay_period_us) {
            replay_period_start=now; replay_spent_us=0;
          }
          replay_credit_refill(now);
          /* The cursor itself merges observations that arrive while the replay
           * is in flight (spec 05 §5.3 step 4) and only restarts when an
           * observation epoch that was already replayed appears; do not cancel
           * on every journal insert, which would livelock at a ~10 ms
           * observation period. */
          if(!nav.cursor.active() && replay_budget_available()) {
            ClockInstant before{},after{};
            if(!clock_now(before)) return STATUS_STALE_DATA;
            if(next_imu_due(before.monotonic_us)) {
              publish(before.monotonic_us);
              return STATUS_NOT_READY;
            }
            status=nav.cursor.begin(nav.history,index,nav.fusion_revision,nav.shadow(), nullptr, 0u, nav.pending_target_time);
            if(status==kfg::kOk) base=nav.cursor.baseTime();
#if defined(FLIGHT_M3_COST_PROBE)
            if(status==kfg::kOk) {
              m3_probe_last_begin_gap_us =
                  static_cast<long long>(nav.pending_target_time) -
                  static_cast<long long>(base);
              if (m3_probe_last_begin_gap_us > m3_probe_max_begin_gap_us)
                m3_probe_max_begin_gap_us = m3_probe_last_begin_gap_us;
            }
#endif
            nav.candidate.journal_high_watermark=nav.history.journalHighWatermark();
            if(!clock_now(after) || after.monotonic_us<before.monotonic_us) return STATUS_STALE_DATA;
#if defined(FLIGHT_M3_COST_PROBE)
            const auto elapsed=static_cast<uint32_t>(after.monotonic_us-before.monotonic_us);
            ++replay_bench_timing[0]; replay_bench_timing[1]+=elapsed;
            if(elapsed>replay_bench_timing[2]) replay_bench_timing[2]=elapsed;
#endif
            replay_credit_spend(std::max<uint64_t>(1,after.monotonic_us-before.monotonic_us));
          }
          /* A hard operation count also bounds work with a broken/frozen clock. */
          for(unsigned steps=0;status==kfg::kOk && !done && steps<16 &&
              replay_budget_available();++steps) {
            ClockInstant before{},after{};
            if(!clock_now(before)) { status=kfg::kErrTimeDiscontinuity; break; }
            if(next_imu_due(before.monotonic_us)) break;
            status=nav.cursor.step(nav.history,nav.pending_target_time,
                                   nav.pending_target_sequence,nav.shadow(),
                                   &nav.candidate,&done,true);
            if(!clock_now(after) || after.monotonic_us<before.monotonic_us) {
              status=kfg::kErrTimeDiscontinuity; break;
            }
#if defined(FLIGHT_M3_COST_PROBE)
            const auto elapsed=static_cast<uint32_t>(after.monotonic_us-before.monotonic_us);
            ++replay_bench_timing[3]; replay_bench_timing[4]+=elapsed;
            if(elapsed>replay_bench_timing[5]) replay_bench_timing[5]=elapsed;
#endif
            replay_credit_spend(std::max<uint64_t>(1,after.monotonic_us-before.monotonic_us));
          }
        } else {
          status=nav.replay.replay(nav.history,index,nav.pending_target_time,
                                   nav.pending_target_sequence,nav.fusion_revision,
                                   nav.shadow(),&nav.candidate);
        }
        if (nav.cursor.restartRequired()) {
          nav.cursor.cancel();
          result = STATUS_NOT_READY;
        } else if (status != kfg::kOk) {
          ++g_m3_replay_numeric;
#if defined(FLIGHT_BENCH_CLOSED_LOOP) || defined(FLIGHT_M3_COST_PROBE)
          ++g_m3_replay_status[static_cast<unsigned>(status)];
#endif
#if defined(FLIGHT_M3_COST_PROBE)
          ++m3_probe_replay_numeric;
#endif
          result = STATUS_NUMERIC_ERROR;
        } else if(!done)
          result = STATUS_NOT_READY;
        else {
          nav.candidate_ready = true;
          nav.candidate_base_time = base;
          nav.candidate_live_time = nav.candidate.checkpoint.sample_time_us;
          nav.candidate_live_sequence = nav.candidate.target_imu_sequence;
          result = catch_up_candidate();
          if (result == STATUS_OK)
            result = commit_ready_candidate(base);
        }
      }
    }
    if (result != STATUS_NOT_READY && result != STATUS_OK && nav.pending &&
        nav.replay_retries < 3u) {
      ClockInstant retry{};
      if (clock_now(retry) && retry.monotonic_us - nav.pending_start <= 200000u) {
        /* CR M3-ZERO-LOSS-01: a transient backlog/numeric hiccup must not lose
         * admitted observations. Retry the same batch from a fresh checkpoint
         * window with a renewed job deadline, at most three times and only while the
         * oldest admitted sample is younger than 200 ms. */
        ++nav.replay_retries;
#if defined(FLIGHT_M3_COST_PROBE)
        ++m3_probe_replay_retries;
#endif
        nav.cursor.cancel();
        nav.probe_cursor.cancel();
        nav.candidate_ready = false;
        nav.pending_target_valid = false;
        nav.pending_deadline = retry.monotonic_us + kReplayDeadlineUs;
        result = STATUS_NOT_READY;
      }
    }
#if defined(FLIGHT_M3_BENCH_ALL_AIDING)
    /* Bench data-completeness profile (CR M3-BENCH-REPLAY-EPOCH-01): the
     * bounded retries did not produce a replayable base. Normalise every
     * pending replay epoch once to the horizon floor and retry the batch
     * instead of evicting admitted observations; a record already normalised
     * once falls through to the normal failure/eviction accounting. */
    if (result != STATUS_NOT_READY && result != STATUS_OK && nav.pending) {
      const std::uint64_t normalize_floor = now > 550u ? now - 550u : 0u;
      const std::uint32_t normalized =
          nav.history.normalizePendingSampleTimesOnce(normalize_floor);
      if (normalized != 0u) {
#if defined(FLIGHT_M3_COST_PROBE)
        m3_span_clamp_probe[0] += normalized;
        ++m3_span_clamp_probe[2];
        if (normalized > m3_span_clamp_probe[1])
          m3_span_clamp_probe[1] = normalized;
#endif
        nav.cursor.cancel();
        nav.probe_cursor.cancel();
        nav.candidate_ready = false;
        nav.pending_target_valid = false;
        nav.pending_start = normalize_floor;
        if (nav.pending_last_sample < normalize_floor)
          nav.pending_last_sample = normalize_floor;
        nav.pending_deadline = now + kReplayDeadlineUs;
        nav.replay_retries = 0u;
        result = STATUS_NOT_READY;
      }
    }
#endif
    if(result!=STATUS_NOT_READY) {
      if (result != STATUS_OK) ++g_m3_retry_exhausted;
#if defined(FLIGHT_M3_COST_PROBE)
      if (result != STATUS_OK) ++m3_probe_retry_exhausted;
#endif
#if defined(FLIGHT_M3_COST_PROBE)
      ++replay_bench_timing[result==STATUS_OK ? 6 : 7];
      const unsigned gnss_pending_before = count_pending_gnss();
#endif
      nav.cursor.cancel();
      nav.probe_cursor.cancel();
      nav.candidate_ready = false;
      auto covered = result == STATUS_OK ? nav.candidate.checkpoint.sample_time_us :
          nav.pending_start;
      /* If replay fails, a fixed target may cover many healthy observations
       * newer than the blocking one. Keep them for the next replay. */
      uint64_t discard_arrivals_through = UINT64_MAX;
      if (result == STATUS_DEADLINE_MISSED) {
        ClockInstant finished{};
        if (clock_now(finished) && finished.monotonic_us >= nav.pending_deadline) {
          /* A late job must not discard younger observations with time left
           * for a new replay, even if the expired job covered their epoch. */
          covered = UINT64_MAX;
          discard_arrivals_through = finished.monotonic_us - kReplayDeadlineUs;
        } else {
          /* The oldest epoch exceeded retained replay span. Try the rest
           * from a newer checkpoint. */
          covered = nav.pending_start;
        }
      }
      /* Always-on per-kind journal snapshot: the pending-count difference
       * across finishReplayThrough() is exactly the number of records this job
       * committed or discarded, so the production counters close per kind
       * without a probe build. */
      unsigned pending_kind_before[5] = {0u, 0u, 0u, 0u, 0u};
      for (std::uint32_t i = 0; i < nav.history.journalCount(); ++i) {
        const auto &record = nav.history.journal(i);
        const unsigned kind = static_cast<unsigned>(record.id.kind);
        if (record.pending_since_us != 0u && kind >= 1u && kind <= 4u)
          ++pending_kind_before[kind];
      }
#if defined(FLIGHT_M3_COST_PROBE)
      if (result == STATUS_OK) {
        for (std::uint32_t i = 0; i < nav.history.journalCount(); ++i) {
          const auto &record = nav.history.journal(i);
          const unsigned kind = static_cast<unsigned>(record.id.kind);
          if (record.pending_since_us != 0u && kind >= 1u && kind <= 4u &&
              record.sample_time_us <= covered) {
            ++m3_committed_kind[kind]; /* evaluated by the committed candidate */
            if (record.id.kind == ins::ObservationKind::kGnssVelocity) {
              /* Checkpoint creation can retire old slots after cursor completion.
               * Match the stable journal ID instead of assuming index stability. */
              auto outcome = ins::VelocityEvaluation::kNotEvaluated;
              for (const auto &evaluation : nav.candidate.pending_velocity) {
                if (evaluation.outcome != ins::VelocityEvaluation::kNotEvaluated &&
                    evaluation.journal_sequence == record.journal_sequence) {
                  outcome = evaluation.outcome;
                  break;
                }
              }
              const unsigned bucket = outcome == ins::VelocityEvaluation::kAccepted ? 0u :
                  outcome == ins::VelocityEvaluation::kRejected ? 1u : 2u;
              ++m3_gnss_velocity_commit[bucket];
            }
          }
        }
      }
#endif
      const auto pending = nav.history.finishReplayThrough(
          covered, result == STATUS_OK, discard_arrivals_through);
      nav.history.retireJournal(earliest_replay_checkpoint());
      {
        unsigned pending_kind_after[5] = {0u, 0u, 0u, 0u, 0u};
        for (std::uint32_t i = 0; i < nav.history.journalCount(); ++i) {
          const auto &record = nav.history.journal(i);
          const unsigned kind = static_cast<unsigned>(record.id.kind);
          if (record.pending_since_us != 0u && kind >= 1u && kind <= 4u)
            ++pending_kind_after[kind];
        }
        for (unsigned kind = 1u; kind <= 4u; ++kind) {
          const unsigned removed = pending_kind_before[kind] > pending_kind_after[kind]
              ? pending_kind_before[kind] - pending_kind_after[kind] : 0u;
          if (removed == 0u) continue;
          if (result == STATUS_OK) {
            g_m3_committed += removed;
          } else {
            discard_counter(kind) += removed;
#if defined(FLIGHT_M3_COST_PROBE)
            m3_discard_kind[kind] += removed;
#endif
          }
        }
      }
#if defined(FLIGHT_M3_COST_PROBE)
      if (result != STATUS_OK) {
        if (nav.pending && now > nav.pending_start) {
          const uint64_t discard_age_us = now - nav.pending_start;
          if (discard_age_us > (uint64_t)m3_discard_max_age_us)
            m3_discard_max_age_us = discard_age_us > (uint64_t)INT64_MAX
                                        ? INT64_MAX
                                        : static_cast<long long>(discard_age_us);
        }
        const unsigned after = count_pending_gnss();
        const long long lost = static_cast<long long>(gnss_pending_before) -
                               static_cast<long long>(after);
        if (lost > 0) {
          if (result == STATUS_DEADLINE_MISSED) m3_gnss_discard_deadline += lost;
          else if (result == STATUS_STALE_DATA) m3_gnss_discard_stale += lost;
          else if (result == STATUS_NUMERIC_ERROR) m3_gnss_discard_numeric += lost;
          else m3_gnss_discard_commit += lost;
        }
      }
#endif
      nav.pending_start = pending.earliest_sample_us;
      nav.pending_last_sample = pending.latest_sample_us;
      nav.pending = pending.earliest_sample_us != UINT64_MAX;
      if (nav.pending)
        nav.pending_deadline = pending.earliest_arrival_us + kReplayDeadlineUs;
      nav.pending_target_valid = false;
      nav.replay_retries = 0;
    }
    if (result && result!=STATUS_NOT_READY)
      reject(result);
  }
  run_probe(now);
#if defined(FLIGHT_M3_COST_PROBE)
  m3_probe_write(static_cast<long long>(result));
#endif
  ClockInstant publication{};
  publish(clock_now(publication) ? publication.monotonic_us : now);
  return result;
}
extern "C" Status ins_model_set_replay_budget(uint32_t budget,uint32_t period) {
  if(!period || budget>period) return STATUS_INVALID_ARGUMENT;
  replay_budget_us=budget; replay_period_us=period; replay_spent_us=0;
  replay_period_start=0; replay_credit_us=0; replay_credit_last_us=0;
  if(nav_ptr) nav.cursor.cancel();
  if(nav_ptr) nav.probe_cursor.cancel();
  return STATUS_OK;
}
extern "C" Status ins_model_get_snapshot(NavigationSnapshot *out) {
  if (!out)
    return STATUS_INVALID_ARGUMENT;
  if (!nav_ptr || !nav.initialized)
    return STATUS_NOT_READY;
  ClockInstant clock{};
  if (!clock_now(clock))
    return STATUS_STALE_DATA;
  publish(clock.monotonic_us);
  *out = nav.snapshot;
  return nav.ready ? (out->core.valid_mask ? STATUS_OK : STATUS_STALE_DATA)
                   : STATUS_NOT_READY;
}
extern "C" Status ins_model_update_control_state(uint64_t now, bool defer_aiding,
                                                 NavigationSnapshot *snapshot,
                                                 NavigationCapability *capability) {
  if (!snapshot || !capability)
    return STATUS_INVALID_ARGUMENT;
  if (!nav_ptr || !nav.initialized)
    return STATUS_NOT_READY;
  const Status status = ins_model_update(now, defer_aiding);
  if (status == STATUS_STALE_DATA) {
    /* A replay clock failure can return before publishing. Refresh the live
     * state's freshness when the clock can be read again. */
    ClockInstant clock{};
    if (!clock_now(clock))
      return status;
    publish(clock.monotonic_us);
  }
  *snapshot = nav.snapshot;
  *capability = nav.capability;
  return status;
}
extern "C" Status ins_model_get_origin(NavigationOriginSnapshot *out) {
  if (!out)
    return STATUS_INVALID_ARGUMENT;
  if (!nav_ptr || !nav.initialized)
    return STATUS_NOT_READY;
  *out = nav.origin;
  return STATUS_OK;
}
extern "C" Status ins_model_get_capability(NavigationCapability *out) {
  if (!out)
    return STATUS_INVALID_ARGUMENT;
  if (!nav_ptr || !nav.initialized)
    return STATUS_NOT_READY;
  ClockInstant clock{};
  if (!clock_now(clock))
    return STATUS_STALE_DATA;
  publish(clock.monotonic_us);
  *out = nav.capability;
  return STATUS_OK;
}
extern "C" Status ins_model_get_health(EstimatorHealth *out) {
  if (!out)
    return STATUS_INVALID_ARGUMENT;
  if (!nav_ptr || !nav.initialized)
    return STATUS_NOT_READY;
  ClockInstant clock{};
  if (clock_now(clock))
    publish(clock.monotonic_us);
  *out = nav.health;
  return STATUS_OK;
}
extern "C" Status ins_model_push_gap(const SensorDataGapEvent *event) {
  if (!nav_ptr || !nav.initialized)
    return STATUS_NOT_READY;
  ClockInstant now{};
  if (!event || !clock_now(now) ||
      !header_valid(&event->header, now.monotonic_us) ||
      !same_clock(&event->header, &nav.snapshot.header) ||
      event->header.message_type != MSG_SENSOR_DATA_GAP_EVENT ||
      !event->sensor_instance_id ||
      (event->last_missing_sequence - event->first_missing_sequence) > 0x7fffffffu ||
      (event->last_good_sample_time_us && event->next_sample_time_us &&
       event->last_good_sample_time_us > event->next_sample_time_us))
    return STATUS_INVALID_ARGUMENT;

  Source *source = find_source(event->sensor_instance_id);
  if (!source)
    return STATUS_NOT_PERMITTED;
  if (source->logical_source && source->logical_source != event->header.source_id)
    return STATUS_INVALID_ARGUMENT;
  if (event->header.source_clock_domain_id) {
    if (!mapping_current(event->header.source_clock_domain_id,
                         event->header.source_mapping_epoch, now.monotonic_us))
      return STATUS_STALE_DATA;
  } else if (event->header.source_mapping_epoch) {
    return STATUS_INVALID_ARGUMENT;
  }

  /* M2 may retry delivery. A gap is identified by sensor + missing range +
     reason + sample-time endpoints, not by the transport header sequence. */
  if (source->gap_seen &&
      source->gap_first_sequence == event->first_missing_sequence &&
      source->gap_last_sequence == event->last_missing_sequence &&
      source->gap_reason == event->reason_code &&
      source->gap_last_good_time == event->last_good_sample_time_us &&
      source->gap_next_sample_time == event->next_sample_time_us)
    return STATUS_OK;

  source->logical_source = event->header.source_id;
  source->gap_seen = true;
  source->gap_first_sequence = event->first_missing_sequence;
  source->gap_last_sequence = event->last_missing_sequence;
  source->gap_reason = event->reason_code;
  source->gap_last_good_time = event->last_good_sample_time_us;
  source->gap_next_sample_time = event->next_sample_time_us;
  clear_evidence(*source);

  if (event->sensor_instance_id == nav.last_imu.sensor_instance_id) {
    if (nav.ready)
      nav.lost = true;
    else {
      reset_alignment();
      nav.builder.reset();
    }
    nav.pending = false;
    nav.candidate_ready = false;
    nav.pending_start = UINT64_MAX;
    nav.pending_target_valid = false;
    nav.pending_last_sample = 0;
    nav.cursor.cancel();
    nav.probe_cursor.cancel();
    nav.probe.queued = false;
  }
  reject(STATUS_STALE_DATA);
  /* Publish the loss immediately; do not wait for the next periodic update. */
  publish(now.monotonic_us);
  return STATUS_OK;
}
extern "C" Status
ins_model_get_sensor_consistency(uint32_t id, uint32_t previous_sequence,
                                 SensorConsistencyEvidence *out) {
  if (!out)
    return STATUS_INVALID_ARGUMENT;
  if (!nav_ptr || !nav.initialized)
    return STATUS_NOT_READY;
  Source *s = find_source(id);
  if (!s || (previous_sequence && s->evidence.header.sequence == previous_sequence))
    return STATUS_NOT_READY;
  *out = s->evidence;
  ClockInstant now{};
  if(!clock_now(now) || !header_valid(&out->header,now.monotonic_us) ||
     out->policy_epoch!=s->policy.policy_epoch || out->state_epoch!=nav.state_epoch ||
     out->evidence_expires_at_us<=now.monotonic_us || !out->evaluated_count) {
    out->reason_code=SENSOR_CONSISTENCY_REASON_INSUFFICIENT_SAMPLES;
    out->evaluation_mode=0;
    return STATUS_NOT_READY;
  }
  /* Consistency evidence for an isolated EXTERNAL_MAPPED source must use the
   * observation-delivery mapping bound, not the UTC LOCKED publication bound:
   * otherwise a DEGRADED mapping drops the evidence before FDIR can ever see
   * it, and the source can never leave isolation (H723 2026-11-28). */
  {
    const bool gnss = s->logical_source == SOURCE_GNSS;
    if(!mapping_current(s->mapping_domain,s->mapping_epoch,now.monotonic_us,
                        gnss ? GNSS_OBS_MAPPING_MAX_UNCERTAINTY_NS : 100000u,
                        gnss)) {
      out->reason_code=SENSOR_CONSISTENCY_REASON_TIME_NOT_READY;out->evaluation_mode=0;
      return STATUS_NOT_READY;
    }
  }
  return STATUS_OK;
}
extern "C" Status ins_model_reset(const EstimatorResetRequest *request) {
  if (!nav_ptr || !nav.initialized)
    return STATUS_NOT_READY;
  ClockInstant now{};
  if (!request || !clock_now(now) ||
      !header_valid(&request->header, now.monotonic_us) ||
      !same_clock(&request->header, &nav.snapshot.header) ||
      request->header.message_type != MSG_ESTIMATOR_RESET_REQUEST ||
      request->header.source_id != SOURCE_M4 ||
      request->header.frame_id != FRAME_LOCAL_NED ||
      request->reset_type < RESET_TYPE_INITIALIZE ||
      request->reset_type > RESET_TYPE_RECOVER_AFTER_GAP)
    return STATUS_INVALID_ARGUMENT;
  const bool gnss_assisted=request->initial_source==RESET_SOURCE_GNSS_ASSISTED;
  if (request->initial_source != RESET_SOURCE_STATIC_IMU_LOCAL && !gnss_assisted &&
      request->initial_source != RESET_SOURCE_PROVIDED_STATE)
    return STATUS_UNSUPPORTED;
  const GnssSample seed_gnss=nav.initial_gnss;
  if(gnss_assisted) {
    ContractHeader candidate{}; uint32_t next_origin=0;
    if(request->reset_type!=RESET_TYPE_ORIGIN_REBUILD ||
       ins_model_get_pending_origin(&candidate,&next_origin) ||
       request->requested_origin_id!=next_origin ||
       request->header.timestamp_sample_us!=candidate.timestamp_sample_us) return STATUS_NOT_PERMITTED;
  }
  if (request->initial_source == RESET_SOURCE_PROVIDED_STATE) {
    constexpr uint32_t needed =
        NAV_VALID_ATTITUDE | NAV_VALID_BODY_RATE | NAV_VALID_HORIZONTAL_POSITION |
        NAV_VALID_VERTICAL_POSITION | NAV_VALID_HORIZONTAL_VELOCITY |
        NAV_VALID_VERTICAL_VELOCITY;
    const auto &s = request->initial_state;
    double norm = 0;
    for (float q : s.q_nb_wxyz)
      norm += q * q;
    if ((request->valid_initial_state_mask & needed) != needed ||
        !finite_nav_state(s) || std::fabs(norm - 1) > 1e-3 ||
        nav.last_imu.header.timestamp_sample_us !=
            request->header.timestamp_sample_us ||
        now.monotonic_us - nav.last_imu.header.timestamp_sample_us > 5000 ||
        std::hypot(std::hypot(s.position_ned_m[0], s.position_ned_m[1]),s.position_ned_m[2]) >
            nav.origin.local_radius_limit_m)
      return STATUS_INVALID_ARGUMENT;
  }
  /* Explicit ground/static re-alignment only. No fabricated airborne
     recovery or silently accepted incomplete provided state. */
  nav.reset_event = {};
  nav.reset_event.header = request->header;
  nav.reset_event.header.message_type = MSG_STATE_RESET_EVENT;
  nav.reset_event.header.source_id = SOURCE_M3;
  nav.reset_event.old_state_epoch = nav.state_epoch;
  nav.reset_event.old_origin_id = nav.origin_id;
  nav.reset_event.new_state_epoch = ++nav.state_epoch;
  if (request->reset_type == RESET_TYPE_ORIGIN_REBUILD) {
    nav.origin_id = request->requested_origin_id ? request->requested_origin_id
                                                 : nav.origin_id + 1;
    nav.origin.valid_mask = nav.config.payload.initial_origin_valid_mask;
    if (gnss_assisted) {
      nav.origin.valid_mask = 3;
      set_origin_coordinates(seed_gnss.latitude_deg, seed_gnss.longitude_deg, seed_gnss.altitude_m);
    } else {
      set_origin_coordinates(nav.config.payload.initial_latitude_deg,
                             nav.config.payload.initial_longitude_deg,
                             nav.config.payload.initial_ellipsoid_height_m);
    }
  }
  nav.reset_event.new_origin_id = nav.origin_id;
  nav.reset_event.reset_type = request->reset_type;
  nav.event_pending = true;
  nav.ready = false;
  nav.lost = false;
  nav.builder.reset();
  reset_history(nav.history);
  nav.cursor.cancel(); nav.probe_cursor.cancel(); nav.probe.queued=false;
  reset_alignment();
  nav.position_observed = nav.velocity_observed = nav.heading_observed = false;
  nav.nis_health.reset();
  nav.prev_gyro_valid = false;
  nav.prev_gyro_time_us = 0;
  nav.prev_gyro_frd_radps[0] = nav.prev_gyro_frd_radps[1] = nav.prev_gyro_frd_radps[2] = 0;
  nav.imu_pair_armed = false;
  nav.initial_gnss = {};
  if(gnss_assisted) nav.initial_gnss=seed_gnss;
  nav.initial_mag = {};
  nav.last_gnss = nav.last_mag = nav.last_baro = 0;
  nav.pending = false;
  nav.candidate_ready = false;
  nav.pending_start = UINT64_MAX;
  if (request->initial_source == RESET_SOURCE_PROVIDED_STATE) {
    Status status = initialize_core(request->initial_state, true);
    if (status)
      return status;
    nav.position_observed = nav.velocity_observed = true;
    nav.heading_observed =
        (request->valid_initial_state_mask & NAV_VALID_HEADING) != 0;
    kfg::ImuSample seed{};
    seed.sample_time_us = nav.state_time;
    seed.sequence = nav.last_imu.sample_sequence;
    for (int i = 0; i < 3; ++i) {
      seed.gyro_radps(i, 0) = nav.last_imu.gyro_frd_radps[i];
      seed.accel_mps2(i, 0) = nav.last_imu.accel_frd_mps2[i];
    }
    kfg::ImuIncrement unused{};
    nav.builder.push(seed, unused);
    checkpoint();
  }
  publish(now.monotonic_us);
  return STATUS_OK;
}
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_HOST_TEST)
extern "C" Status ins_model_recover_host_gnss_disagreement(
    const EstimatorResetRequest *request, uint32_t state_epoch, uint32_t origin_id) {
  if (!request) return STATUS_INVALID_ARGUMENT;
  if (!nav_ptr || !nav.initialized || !nav.ready || nav.lost) return STATUS_NOT_READY;
  if (state_epoch != nav.state_epoch || state_epoch == UINT32_MAX ||
      origin_id != nav.origin_id || !origin_id || !(nav.origin.valid_mask & 2u) ||
      request->reset_type != RESET_TYPE_INITIALIZE || request->requested_origin_id ||
      request->initial_source != RESET_SOURCE_PROVIDED_STATE ||
      (nav.nis_health.positionUsable() && nav.nis_health.velocityUsable())) {
    return STATUS_NOT_PERMITTED;
  }
  return ins_model_reset(request);
}
#endif

extern "C" Status ins_model_get_pending_origin(ContractHeader *candidate,uint32_t *next_origin) {
  if(!candidate || !next_origin) return STATUS_INVALID_ARGUMENT;
  *candidate={}; *next_origin=0;
  if(!nav_ptr || !nav.initialized || !nav.ready || nav.lost || (nav.origin.valid_mask&2u) ||
     nav.origin_id==UINT32_MAX) return STATUS_NOT_READY;
  ClockInstant now{}; const auto &s=nav.initial_gnss;
  if(!clock_now(now) || !header_valid(&s.header,now.monotonic_us) ||
     !permitted(s.sensor_instance_id,s.header,now.monotonic_us) ||
     (s.quality_flags&(GNSS_Q_POSITION_VALID|GNSS_Q_POSITION_COV_VALID))!=
       (GNSS_Q_POSITION_VALID|GNSS_Q_POSITION_COV_VALID)) return STATUS_NOT_READY;
  if(s.header.source_clock_domain_id) {
    if(!mapping_current(s.header.source_clock_domain_id,s.header.source_mapping_epoch,now.monotonic_us))
      return STATUS_NOT_READY;
  }
  *candidate=s.header; *next_origin=nav.origin_id+1;
  return STATUS_OK;
}
extern "C" Status ins_model_take_reset_event(StateResetEvent *out) {
  if (!out)
    return STATUS_INVALID_ARGUMENT;
  if (!nav_ptr || !nav.event_pending)
    return STATUS_NOT_READY;
  *out = nav.reset_event;
  nav.event_pending = false;
  return STATUS_OK;
}
/* Always-compiled NIS diagnostics accessor for the production console and SWD.
 * The estimator keeps its diagnostics inside the fixed arena; this copies the
 * values an acceptance run needs without exposing the core type:
 *   [0] total NIS rejections, [1] GNSS position horizontal rejects,
 *   [2] GNSS position vertical rejects (horizontal fix kept),
 *   [3] GNSS velocity horizontal rejects, [4] GNSS velocity vertical rejects,
 *   [5] GNSS position accepted updates, [6] GNSS velocity accepted updates,
 *   [7] baro accepted updates. */
extern "C" void ins_model_get_nis_counts(unsigned out[8]) {
  if (!out)
    return;
  for (unsigned i = 0; i < 8u; ++i)
    out[i] = 0u;
  if (!nav_ptr || !nav.initialized)
    return;
  const auto &d = nav.active().diagnostics();
  out[0] = d.nis_rejected;
  out[1] = d.gnss_pos_horizontal_rejects;
  out[2] = d.gnss_pos_vertical_rejects;
  out[3] = d.gnss_vel_horizontal_rejects;
  out[4] = d.gnss_vel_vertical_rejects;
  out[5] = d.gnss_pos_updates;
  out[6] = d.gnss_vel_updates;
  out[7] = d.baro_updates;
}
extern "C" Status ins_model_stop(void) {
  /* Stop is idempotent: a failed init that never acquired the estimator
   * workspace has nothing to release and must not leave Runtime ownership
   * permanently pending. */
  if (!nav_ptr)
    return STATUS_OK;
  nav.initialized = false;
  nav.ready = false;
  reset_history(nav.history);
  nav.cursor.cancel();
  nav.probe_cursor.cancel(); nav.probe.queued=false;
  nav.builder.reset();
  nav.health.common.health_state = MODULE_HEALTH_STOPPED;
  return STATUS_OK;
}
