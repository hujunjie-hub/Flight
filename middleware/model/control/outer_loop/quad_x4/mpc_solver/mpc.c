#include "attitude_rate_control/controller_internal.h"
#include "mpc_diagnostics.h"
#include "nmpc.h"

/* Solver storage belongs exclusively to the 50 Hz worker. Exchange only
 * complete snapshots/seed commands under a bounded try-lock. The fast loop
 * never waits and retains its last local copy on contention. */
static uint32_t exchange_lock, write_index;
static MpcSnapshot snapshots[2];
static float seed_accel[3];
static uint32_t seed_sequence;
static uint32_t solve_sequence;
static uint64_t next_solve_release_us;
/* Acceptance accounting for the real solver: a job is counted only when the
 * outer loop actually reaches mpc_solve(), so a scenario that never enters the
 * trajectory path reports zero jobs instead of a fake success rate. */
static MpcRunStats mpc_run_stats;
static NmpcFeedback last_feedback;
/* Per-job evidence.  The buffer exists only in Host builds; the firmware keeps
 * the aggregate counters and reports zero records.  Recording happens after the
 * decision it documents, so no control path depends on it.
 *
 * The 34 s FMT-SIM acceptance scenario produces ~1.4 k jobs (50 Hz worker), so a
 * 1024-entry buffer silently dropped the tail and the MATLAB evidence gate
 * refused to reconcile the aggregates.  2048 keeps a full accounting for the
 * whole scenario with headroom; the target build allocates nothing here. */
#if defined(FLIGHT_HOST_TEST)
#define MPC_DIAG_CAPACITY 2048u
static MpcJobRecord mpc_job_records[MPC_DIAG_CAPACITY];
static uint32_t mpc_job_record_written;
#else
#define MPC_DIAG_CAPACITY 0u
#endif
static uint32_t mpc_job_total;

uint32_t mpc_job_record_count(void) { return mpc_job_total; }

uint32_t mpc_copy_job_records(uint32_t first, MpcJobRecord *out,
                              uint32_t capacity, uint32_t *total)
{
#if defined(FLIGHT_HOST_TEST)
  uint32_t available = mpc_job_record_written;
  uint32_t count = 0;
  if (total) *total = mpc_job_total;
  if (first < available) {
    count = available - first;
    if (count > capacity) count = capacity;
    if (out && count)
      memcpy(out, &mpc_job_records[first], count * sizeof(mpc_job_records[0]));
  }
  return count;
#else
  (void)first;
  (void)out;
  (void)capacity;
  if (total) *total = mpc_job_total;
  return 0u;
#endif
}

static int lock_exchange(void) {
  return !__atomic_exchange_n(&exchange_lock, 1u, __ATOMIC_ACQUIRE);
}
static void unlock_exchange(void) {
  __atomic_store_n(&exchange_lock, 0u, __ATOMIC_RELEASE);
}
void mpc_seed(const float a[3], uint32_t sequence) {
  if (lock_exchange()) {
    memcpy(seed_accel, a, sizeof(seed_accel));
    seed_sequence = sequence;
    unlock_exchange();
  }
}
void mpc_note_worker(uint64_t now_us, int ready) {
  if (ready == 2) {   /* entry marker: the task was scheduled this tick */
    mpc_run_stats.entry_calls++;
    return;
  }
  mpc_run_stats.worker_ticks++;
  mpc_run_stats.last_worker_us = now_us;
  if (!ready) mpc_run_stats.worker_skips++;
}
void mpc_get_run_stats(MpcRunStats *out) {
  if (out) *out = mpc_run_stats;
}
Status mpc_reset(void) {
  /* Lifecycle only; both update tasks must have stopped. */
  memset(snapshots, 0, sizeof(snapshots));
  memset(seed_accel, 0, sizeof(seed_accel));
  memset(&mpc_run_stats, 0, sizeof(mpc_run_stats));
  memset(&last_feedback, 0, sizeof(last_feedback));
  seed_sequence = 0;
  solve_sequence = 0;
  next_solve_release_us = 0;
  exchange_lock = 0;
  write_index = 0;
#if defined(FLIGHT_HOST_TEST)
  memset(mpc_job_records, 0, sizeof(mpc_job_records));
  mpc_job_record_written = 0;
#endif
  mpc_job_total = 0;
  return STATUS_OK;
}
int mpc_read(MpcSnapshot *out) {
  if (!lock_exchange())
    return 0;
  *out = snapshots[write_index];
  unlock_exchange();
  return out->header.boot_id != 0;
}
/* Close one job record.  Every early return of mpc_solve() goes through here so
 * the rejecting check is named rather than inferred from the shared Status. */
static Status mpc_stop(MpcJobRecord *record, const MpcSnapshot *out,
                       uint32_t outcome, Status status) {
  record->outcome = outcome;
  record->status = (uint32_t)status;
  if (out) record->solver_status = out->solver_status;
  ++mpc_job_total;
#if defined(FLIGHT_HOST_TEST)
  if (mpc_job_record_written < MPC_DIAG_CAPACITY)
    mpc_job_records[mpc_job_record_written++] = *record;
#else
  (void)record;
  (void)out;
#endif
  return status;
}

static void mpc_record_begin(MpcJobRecord *record, const ControllerInput *in,
                             const float prev[3]) {
  memset(record, 0, sizeof(*record));
  record->job = mpc_run_stats.jobs + 1u;
  record->solver_status = CONTROL_SOLVER_NOT_RUN;
  memcpy(record->seed, prev, sizeof(record->seed));
  if (in->navigation) {
    record->sample_us = in->navigation->header.timestamp_sample_us;
    record->control_us = in->control_time_us;
  }
  record->eval_us = in->evaluation_time_us;
}

#if defined(FLIGHT_HOST_TEST)
/* outcomes are patched after mpc_solve(): the deadline and the expiry are
 * decided by the caller, not by the solver. */
static void mpc_record_last_expiry(uint64_t expires_us) {
  if (mpc_job_record_written)
    mpc_job_records[mpc_job_record_written - 1u].expires_us = expires_us;
}
static void mpc_record_last_deadline(uint32_t solver_status) {
  if (!mpc_job_record_written) return;
  {
    MpcJobRecord *last = &mpc_job_records[mpc_job_record_written - 1u];
    /* A job that already failed earlier keeps its first failing stage. */
    if (last->outcome == MPC_OUTCOME_OK) last->outcome = MPC_OUTCOME_DEADLINE;
    last->solver_status = solver_status;
  }
}
#else
static void mpc_record_last_expiry(uint64_t expires_us) { (void)expires_us; }
static void mpc_record_last_deadline(uint32_t solver_status) {
  (void)solver_status;
}
#endif

Status mpc_solve(const ControllerInput *in,
                 const ProductControllerConfigPayload *cfg,
                 const float prev[3], uint64_t deadline_us, MpcSnapshot *out)
{
  MpcJobRecord record;
  NmpcResult plan = {0};
  mpc_record_begin(&record, in, prev);
  const Status status = nmpc_plan(in, cfg, prev, deadline_us, &plan);
  record.primal_violation = plan.constraint_violation;
  record.prim_res = plan.constraint_violation;
  record.dual_res = plan.step_norm;
  if (status == STATUS_OK) {
    out->solver_status = CONTROL_SOLVER_SOLVED_INACCURATE;
    memcpy(out->acceleration, plan.acceleration, sizeof(out->acceleration));
    memcpy(record.accel, plan.acceleration, sizeof(record.accel));
    return mpc_stop(&record, out, MPC_OUTCOME_OK, STATUS_OK);
  }
  if (status == STATUS_OUT_OF_RANGE) {
    out->solver_status = CONTROL_SOLVER_PRIMAL_INFEASIBLE;
    return mpc_stop(&record, out, MPC_OUTCOME_PRIMAL, status);
  }
  if (status == STATUS_MODEL_OUT_OF_DOMAIN || status == STATUS_INVALID_ARGUMENT)
    return mpc_stop(&record, out, MPC_OUTCOME_DOMAIN, status);
  if (status == STATUS_NUMERIC_ERROR)
    return mpc_stop(&record, out, MPC_OUTCOME_NON_FINITE, status);
  if (status == STATUS_DEADLINE_MISSED) {
    out->solver_status = CONTROL_SOLVER_DEADLINE_EXCEEDED;
    return mpc_stop(&record, out, MPC_OUTCOME_DEADLINE, status);
  }
  return mpc_stop(&record, out, MPC_OUTCOME_REFERENCE, status);
}
static void publish_feedback(const MpcSnapshot *result, const ClockInstant *start,
                             const ClockInstant *end, Status status, NmpcFeedback *out)
{
  NmpcFeedback feedback = {0};
  feedback.boot_id = result->header.boot_id;
  feedback.time_epoch = result->header.time_epoch;
  feedback.state_epoch = result->state_epoch;
  feedback.origin_id = result->origin_id;
  feedback.authority_epoch = result->authority_epoch;
  feedback.directive_epoch = result->directive_epoch;
  feedback.reference_epoch = result->reference_epoch;
  feedback.envelope_epoch = result->envelope_epoch;
  feedback.job_sequence = result->header.sequence;
  feedback.solver_status = result->solver_status;
  feedback.status = status;
  feedback.completed_us = end->boot_id == start->boot_id && end->time_epoch == start->time_epoch &&
      end->monotonic_us >= start->monotonic_us ? end->monotonic_us : start->monotonic_us;
  feedback.valid_until_us = feedback.completed_us + 100000u;
  const int same = last_feedback.boot_id == feedback.boot_id &&
      last_feedback.time_epoch == feedback.time_epoch &&
      last_feedback.state_epoch == feedback.state_epoch &&
      last_feedback.origin_id == feedback.origin_id &&
      last_feedback.authority_epoch == feedback.authority_epoch &&
      last_feedback.directive_epoch == feedback.directive_epoch &&
      last_feedback.reference_epoch == feedback.reference_epoch &&
      last_feedback.envelope_epoch == feedback.envelope_epoch &&
      feedback.completed_us >= last_feedback.completed_us &&
      feedback.completed_us - last_feedback.completed_us <= 60000u;
  if (status == STATUS_OK) {
    feedback.feasible_streak = same && last_feedback.feasible_streak
        ? (last_feedback.feasible_streak < UINT16_MAX
            ? last_feedback.feasible_streak + 1u : UINT16_MAX) : 1u;
  } else if (result->solver_status == CONTROL_SOLVER_PRIMAL_INFEASIBLE) {
    feedback.infeasible_streak = same && last_feedback.infeasible_streak
        ? (last_feedback.infeasible_streak < UINT16_MAX
            ? last_feedback.infeasible_streak + 1u : UINT16_MAX) : 1u;
  }
  last_feedback = feedback;
  if (out)
    *out = feedback;
}

Status control_backend_outer_update(const ControllerInput *in, NmpcFeedback *feedback) {
  MpcSnapshot result;
  ClockInstant start, end = {0};
  uint16_t mode;
  uint32_t epoch;
  float previous[3];
  Status s;
  if (feedback)
    memset(feedback, 0, sizeof(*feedback));
  if (!in)
    return STATUS_INVALID_ARGUMENT;
  if (!m6.initialized) {
    mpc_run_stats.blocked_uninitialized++;
    return STATUS_NOT_READY;
  }
  {
    uint32_t age = in->evaluation_time_us > in->control_time_us
                       ? (uint32_t)(in->evaluation_time_us - in->control_time_us)
                       : 0u;
    mpc_run_stats.last_eval_age_us = age;
    mpc_run_stats.last_now_us = in->evaluation_time_us;
    mpc_run_stats.last_control_time_us = in->control_time_us;
    if (age > mpc_run_stats.max_eval_age_us) mpc_run_stats.max_eval_age_us = age;
  }
  s = controller_validate_input(in, &epoch, &mode);
  if (s) {
    mpc_run_stats.blocked_validation++;
    mpc_run_stats.last_validation_status = (int32_t)s;
    return s;
  }
  if (mode != GUIDANCE_REFERENCE_TRAJECTORY) {
    mpc_run_stats.blocked_mode++;
    return STATUS_UNSUPPORTED;
  }
  if (clock_read(&start) || start.monotonic_us < in->evaluation_time_us ||
      start.boot_id != in->navigation->header.boot_id ||
      start.time_epoch != in->navigation->header.time_epoch) {
    mpc_run_stats.blocked_clock++;
    return STATUS_STALE_DATA;
  }
  if (start.monotonic_us - in->control_time_us +
          in->navigation->header.event_time_uncertainty_us >
      5000) {
    mpc_run_stats.blocked_stale++;
    return STATUS_STALE_DATA;
  }
  /* Keep a fixed release phase. Re-basing on every delayed dispatch
   * can skip the next 20 ms job even when the OS woke it on time. */
  const uint64_t dispatch_us = start.monotonic_us + 3000u;
  if (next_solve_release_us && dispatch_us < next_solve_release_us) {
    mpc_run_stats.blocked_throttle++;
    return STATUS_NOT_READY;
  }
  if (!next_solve_release_us)
    next_solve_release_us = start.monotonic_us + NMPC_PERIOD_US;
  else
    next_solve_release_us += ((dispatch_us - next_solve_release_us) /
                              NMPC_PERIOD_US + 1u) * NMPC_PERIOD_US;
  if (!lock_exchange()) {
    mpc_run_stats.blocked_lock++;
    return STATUS_NOT_READY;
  }
  memcpy(previous, seed_accel, sizeof(previous));
  memset(&result, 0, sizeof(result));
  result.seed_control_sequence = seed_sequence;
  unlock_exchange();
  result.header = in->navigation->header;
  result.header.sequence = ++solve_sequence;
  result.state_epoch = in->navigation->state_epoch;
  result.origin_id = in->navigation->origin_id;
  result.reference_epoch = epoch;
  result.authority_epoch = in->authority_status->authority_epoch;
  result.directive_epoch = in->directive->directive_epoch;
  result.envelope_epoch = in->safety_envelope->envelope_epoch;
  result.model_epoch = in->control_model_view->model_epoch;
  result.safety_envelope_id = in->safety_envelope->safety_envelope_id;
  s = mpc_solve(in, &m6.config.payload, previous, start.monotonic_us + NMPC_DEADLINE_US, &result);
  /* The deadline is part of the acceptance result. Classify the job only after
   * checking it, otherwise an overrun is counted as solved/covered for 20 ms. */
  if (clock_read(&end) || end.boot_id != start.boot_id ||
      end.time_epoch != start.time_epoch ||
      end.monotonic_us < start.monotonic_us ||
      end.monotonic_us - start.monotonic_us >= NMPC_DEADLINE_US) {
    s = STATUS_DEADLINE_MISSED;
    result.solver_status = CONTROL_SOLVER_DEADLINE_EXCEEDED;
    mpc_record_last_deadline(result.solver_status);
  }
  mpc_run_stats.jobs++;
  mpc_run_stats.last_solver_status = (int32_t)result.solver_status;
  if (s == STATUS_OK) {
    mpc_run_stats.solved++;
    mpc_run_stats.covered_us += NMPC_PERIOD_US;
  } else {
    mpc_run_stats.rejected++;
    switch (s) {
    case STATUS_NUMERIC_ERROR: mpc_run_stats.rejected_numeric++; break;
    case STATUS_OUT_OF_RANGE: mpc_run_stats.rejected_range++; break;
    case STATUS_STALE_DATA: mpc_run_stats.rejected_stale++; break;
    case STATUS_MODEL_OUT_OF_DOMAIN: mpc_run_stats.rejected_domain++; break;
    default: break;
    }
  }
  switch (result.solver_status) {
  case CONTROL_SOLVER_SOLVED_INACCURATE: mpc_run_stats.solver_inaccurate++; break;
  case CONTROL_SOLVER_MAX_ITER: mpc_run_stats.solver_max_iter++; break;
  case CONTROL_SOLVER_PRIMAL_INFEASIBLE:
  case CONTROL_SOLVER_DUAL_INFEASIBLE: mpc_run_stats.solver_infeasible++; break;
  case CONTROL_SOLVER_DEADLINE_EXCEEDED: mpc_run_stats.solver_deadline++; break;
  default: break;
  }
  result.expires_at_us =
      min_time(start.monotonic_us + NMPC_PERIOD_US, in->control_time_us + 25000u);
  result.expires_at_us =
      min_time(result.expires_at_us, in->reference->header.valid_until_us);
  result.expires_at_us = min_time(
      result.expires_at_us, in->guidance_status->reference_expires_at_us);
  result.expires_at_us = min_time(
      result.expires_at_us, in->actuation_permit->permit_expires_at_us);
  result.expires_at_us = min_time(
      result.expires_at_us, in->actuation_permit->header.valid_until_us);
  result.expires_at_us =
      min_time(result.expires_at_us, in->directive->directive_expires_at_us);
  result.expires_at_us =
      min_time(result.expires_at_us, in->directive->header.valid_until_us);
  result.expires_at_us = min_time(
      result.expires_at_us, in->safety_envelope->header.valid_until_us);
  result.expires_at_us = min_time(
      result.expires_at_us, in->control_model_view->header.valid_until_us);
  result.expires_at_us = min_time(
      result.expires_at_us, in->guidance_status->header.valid_until_us);
  result.expires_at_us = min_time(
      result.expires_at_us, in->authority_status->header.valid_until_us);
  /* The plan expires with the inputs it was built from plus its own horizon.
   * Actuator capability/status used to be in this chain through their 5 ms
   * header TTL, but neither message enters the predictive model: the allocation limits are
   * enforced downstream by the controller and the guard, and the plan is not a
   * function of actuator telemetry.  A 5 ms telemetry TTL therefore capped every
   * plan at one quarter of the 20 ms period in which the worker can refresh it,
   * so a solved plan expired before the next solve and the 1 kHz consumer fell
   * back to PD for 19 of every 20 ms (FMAT-0012). */
  if (s && result.solver_status == CONTROL_SOLVER_NOT_RUN)
    result.solver_status = CONTROL_SOLVER_NUMERICAL_FAILURE;
  if (s)
    result.expires_at_us = 0;
  mpc_record_last_expiry(result.expires_at_us);
  memcpy(result.position, in->navigation->core.position_ned_m,
         sizeof(result.position));
  memcpy(result.velocity, in->navigation->core.velocity_ned_mps,
         sizeof(result.velocity));
  if (lock_exchange()) {
    write_index ^= 1;
    snapshots[write_index] = result;
    unlock_exchange();
  }
  publish_feedback(&result, &start, &end, s, feedback);
  return s;
}
