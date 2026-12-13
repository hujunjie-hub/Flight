/* Planning task: FMS/guidance owner.
 * Wakes on the planning event (validated origin, GNSS fix) or after 20 ms. */
#include <rtthread.h>
#include "task_config.h"
#include "runtime_internal.h"
#include "fms_interface.h"
#include "output_guard/actuator_guard.h"
#include <math.h>
#include <string.h>

/* Budget one scheduler tick plus the FMS and M7 permit handoff. */
#define PERMIT_HANDOFF_MARGIN_US 3000u

static NavigationSnapshot planning_nav;
static ActuatorStatus planning_actuator;
static ActuatorCapability planning_actuator_cap;
static GuidanceOutput guidance_output;
static ControlModelView control_model;
static GroundStopCertificate ground_stop_certificate;
static FmsOutputView fms_output;
static uint32_t requested_reference_epoch;
static bool reference_follow_up_used;
static volatile rt_tick_t planning_release_tick;
static volatile bool planning_reservation_enabled;
#ifdef FLIGHT_HOST_SIL
extern uint8_t flight_sil_ground_contact(void);
#endif
#ifdef FLIGHT_BENCH_CLOSED_LOOP
/* Bench acceptance fixture (tests/control/target_closed_loop.c): injects the
 * synthetic operator input and enables the M4 disarmed test path. */
extern void flight_bench_closed_loop_tick(void);
/* Acceptance probe: last FMS/guidance output state, read over SWD. */
volatile int32_t flight_bench_fms_probe[12];
/* Steps, FMS peak wall time, planning peak wall time, early renewals. */
volatile uint32_t flight_bench_plan_timing[4];
/* Refreshes, stale results, other errors, maximum input/stale age and
 * follow-ups for a new reference or an early permit renewal. */
volatile uint32_t flight_bench_guidance_timing[7];
#endif

bool runtime_planning_replay_window_active(void)
{
  if (!planning_reservation_enabled)
    return false;
  const rt_int32_t phase = (rt_int32_t)(rt_tick_get() - planning_release_tick);
  /* The fixed-release FMS reached 6 ms wall time on the full-rate bench.
   * Leave that budget for the handoff. Publishing advances the release and
   * ends the reservation early. M3 continues propagation and admission. */
  return phase >= -1 && phase <= 6;
}

static void publish_permit_before_guidance(const ActuationPermit *permit,
                                          bool guard_accepted)
{
  if (!runtime_data_lock(RT_WAITING_FOREVER))
    return;
  if (runtime_data.bundle_ready) {
    ActuationPermit *current = &runtime_data.control_plan.permit;
    if (!guard_accepted || permit->permit_flags != PERMIT_SCOPE_CONTROL_ACTIVE) {
      /* Withdraw the prior demand authority as soon as M4 or M7 does. */
      memset(current, 0, sizeof(*current));
      ++runtime_data.bundle_revision;
    } else if (current->permit_flags == PERMIT_SCOPE_CONTROL_ACTIVE &&
               permit->header.boot_id == current->header.boot_id &&
               permit->header.time_epoch == current->header.time_epoch &&
               permit->permit_epoch == current->permit_epoch &&
               permit->state_epoch == current->state_epoch &&
               permit->directive_epoch == current->directive_epoch &&
               permit->authority_epoch == current->authority_epoch &&
               permit->reference_epoch == current->reference_epoch &&
               permit->output_policy_id == current->output_policy_id &&
               permit->header.sequence > current->header.sequence) {
      /* M4 signed a renewal for exactly the reference already in the bundle.
       * A new binding waits for its matching directive and M5 reference. */
      *current = *permit;
      ++runtime_data.bundle_revision;
#ifdef FLIGHT_BENCH_CLOSED_LOOP
      ++flight_bench_plan_timing[3];
#endif
    }
  }
  runtime_data_unlock();
}

static void refresh_guidance_navigation(NavigationCapability *capability)
{
  if (!runtime_data_lock(0))
    return;
  const NavigationSnapshot *latest = &runtime_data.nav;
  /* M4 already bound its decision to this navigation frame. A newer sample
   * in the same frame can replace the copy taken before the FMS work. */
  if (latest->state_epoch == planning_nav.state_epoch &&
      latest->origin_id == planning_nav.origin_id &&
      latest->header.boot_id == planning_nav.header.boot_id &&
      latest->header.time_epoch == planning_nav.header.time_epoch &&
      latest->header.timestamp_sample_us > planning_nav.header.timestamp_sample_us) {
    planning_nav = *latest;
    *capability = runtime_data.nav_cap;
#ifdef FLIGHT_BENCH_CLOSED_LOOP
    ++flight_bench_guidance_timing[0];
#endif
  }
  runtime_data_unlock();
}

#ifndef FLIGHT_BENCH_CLOSED_LOOP
static void update_ground_stop_certificate(const FmsOutputView *output, uint64_t now,
                                           bool output_current)
{
  GroundStopCertificate certificate;

  if (output_current) {
    if (fms_build_ground_stop_certificate(output, now, &certificate) == STATUS_OK) {
      ground_stop_certificate = certificate;
    } else {
      /* A current FMS decision that is not ground-disarm eligible supersedes
       * the cached decision immediately. Never let an old LANDED certificate
       * survive a newer IN_AIR/ARMED/otherwise-ineligible output. */
      memset(&ground_stop_certificate, 0,
             sizeof(ground_stop_certificate));
    }
  } else if (ground_stop_certificate.certificate_expires_at_us <= now) {
    /* If the FMS owner has no current output, retain only within the original
     * certificate lease; the M7 guard still validates the certificate header. */
    memset(&ground_stop_certificate, 0,
           sizeof(ground_stop_certificate));
  }
}
#endif

/* Returns whether the current FMS decision reserved the next planning slice. */
static bool task_mission_step(rt_tick_t next_release) {
  /* Large port aggregates live in static storage (spec 07 arena rule), not on
   * the 4 KiB mission stack: the bench closed-loop output had reached 92.5%
   * of the product stack before this change. */
  static FmsInputView input;
  static FaultSummary fault_summary;
  static GuidanceInput gin;
  OperationRequest requests[PRODUCT_MAX_PENDING_OPERATION_REQUESTS];
  OperatorInput op;
  static NavigationCapability nav_cap;
  static ControlCapability control;
#ifdef FLIGHT_GCS_SIGNING_ENABLED
  static ProductGeofenceSnapshot gcs_fences[PRODUCT_MAX_GEOFENCE_POLYGONS];
  ContractHeader gcs_fence_header = {0};
  uint16_t gcs_fence_count = 0;
#endif
  NmpcFeedback nmpc_feedback;
  uint32_t count;
  uint8_t have_op;
  ContractHeader origin;
  uint32_t next_origin;
  uint64_t now;
#ifdef FLIGHT_NATIVE_RC_INPUT
  CommunicationLinkStatus native_rc;
#endif
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_BENCH_CLOSED_LOOP)
  CommunicationLinkStatus virtual_rc = {0};
#endif
  /* Wake promptly for the first validated GNSS fix: a 20 ms periodic
   * phase can otherwise consistently miss its 20 ms measurement TTL. */

#ifdef FLIGHT_BENCH_CLOSED_LOOP
  /* Runs before the operator input is copied below so FMS sees this cycle's
   * frame. It submits only through the public runtime mailbox. */
  flight_bench_closed_loop_tick();
#endif
  now=runtime_now_us();
  runtime_data_mark_heartbeat(RUNTIME_OWNER_MISSION,now);
  memset(&input,0,sizeof(input));
  if (!runtime_data_lock(RT_WAITING_FOREVER)) return planning_reservation_enabled;
  planning_nav = runtime_data.nav;
#ifdef FLIGHT_GCS_SIGNING_ENABLED
  if (runtime_data.gcs_fence.pending) {
    gcs_fence_header = runtime_data.gcs_fence.header;
    gcs_fence_count = runtime_data.gcs_fence.count;
    memcpy(gcs_fences, runtime_data.gcs_fence.fences, gcs_fence_count * sizeof(gcs_fences[0]));
  }
#endif
  nav_cap = runtime_data.nav_cap;
  planning_actuator=runtime_data.actuator; planning_actuator_cap=runtime_data.actuator_cap;
  control = runtime_data.control_cap;
  nmpc_feedback = runtime_data.nmpc_feedback;
  origin=runtime_data.origin_candidate; next_origin=runtime_data.next_origin_id;
  count=runtime_data_take_requests(requests);
  op=runtime_data.operator_input; have_op=runtime_data.have_operator;
  const bool have_fms_safety = runtime_data_fms_safety_observation(&input.product_extension, now);
#ifdef FLIGHT_NATIVE_RC_INPUT
  native_rc = runtime_data.rc_link;
#endif
  input.mission_candidate = runtime_data_claim_mission();
  runtime_data_unlock();
#ifdef FLIGHT_GCS_SIGNING_ENABLED
  if (gcs_fence_header.sequence) {
    const uint64_t validation_now = runtime_now_us();
    const bool fresh = runtime_data_header_is_current(&gcs_fence_header, validation_now) &&
        (!gcs_fence_count || runtime_data_header_is_current(&planning_nav.header, validation_now));
    const Status result = fresh ? fms_replace_operational_fences(gcs_fences, gcs_fence_count, &planning_nav) :
                                  STATUS_STALE_DATA;
    if (runtime_data_lock(RT_WAITING_FOREVER)) {
      runtime_data.gcs_fence.result = result;
      runtime_data.gcs_fence.pending = false;
      runtime_data_unlock();
    }
  }
#endif
  input.navigation = &planning_nav;
  input.navigation_capability = &nav_cap;
  input.actuator_status=&planning_actuator; input.actuator_capability=&planning_actuator_cap;
  /* FMS consumes the previous guidance result before M5 refreshes it. */
  input.control_capability = &control;
  input.guidance_status = &guidance_output.guidance_status;
  input.guidance_feasibility = &guidance_output.feasibility;
  input.pending_requests=requests; input.pending_request_count=(uint16_t)count;
  input.operator_input=have_op ? &op : 0;
  input.presence_mask=FMS_INPUT_HAS_NAV|FMS_INPUT_HAS_NAV_CAPABILITY|FMS_INPUT_HAS_ACTUATOR|
    FMS_INPUT_HAS_CONTROL|FMS_INPUT_HAS_GUIDANCE|FMS_INPUT_HAS_GUIDANCE_STATUS;
  if (have_fms_safety) input.presence_mask |= FMS_INPUT_HAS_PRODUCT_EXTENSION;
  if (nmpc_feedback.job_sequence) {
    input.nmpc_feedback = &nmpc_feedback;
    input.presence_mask |= FMS_INPUT_HAS_NMPC_FEEDBACK;
  }
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_BENCH_CLOSED_LOOP)
  /* The virtual RC link follows the age of the fixture's operator frame. */
  if (have_op) {
    virtual_rc.header = op.header;
    virtual_rc.header.message_type = MSG_COMMUNICATION_LINK_STATUS;
    virtual_rc.link_kind = LINK_KIND_RC;
    virtual_rc.link_state = LINK_STATE_HEALTHY;
    virtual_rc.last_valid_frame_us = op.header.timestamp_sample_us;
    virtual_rc.last_rx_us = op.header.timestamp_publish_us;
    input.link_statuses = &virtual_rc;
    input.link_status_count = 1;
    input.presence_mask |= FMS_INPUT_HAS_LINKS;
  }
#endif
#ifdef FLIGHT_HOST_SIL
  if (runtime_data_header_is_current(&planning_nav.header, now)) {
    ProductFmsInputExtension *plant = &input.product_extension;
    *plant = (ProductFmsInputExtension){
      .header = planning_nav.header,
      .valid_mask = PRODUCT_FMS_EXT_ENERGY_STATE | PRODUCT_FMS_EXT_BATTERY_FRACTION | PRODUCT_FMS_EXT_GROUND_CONTACT,
      .energy_state = ENERGY_NORMAL,
      .battery_remaining_fraction = 0.90f,
      .ground_contact_state = flight_sil_ground_contact(),
    };
    plant->header.message_type = MSG_PRODUCT_FMS_INPUT_EXTENSION;
    plant->header.source_id = SOURCE_COMPANION;
    input.presence_mask |= FMS_INPUT_HAS_PRODUCT_EXTENSION;
  }
#endif
#ifdef FLIGHT_NATIVE_RC_INPUT
  if (native_rc.header.message_type == MSG_COMMUNICATION_LINK_STATUS) {
    input.link_statuses = &native_rc;
    input.link_status_count = 1u;
    input.presence_mask |= FMS_INPUT_HAS_LINKS;
  }
#endif
  if(count) input.presence_mask|=FMS_INPUT_HAS_REQUEST;
  if(have_op) input.presence_mask|=FMS_INPUT_HAS_OPERATOR;
  if(input.mission_candidate) input.presence_mask|=FMS_INPUT_HAS_MISSION_CANDIDATE;
  input.evaluation_time_us = now;
  if (runtime_build_fault_summary(&input, &fault_summary)) {
    input.fault_summary = &fault_summary;
    input.presence_mask |= FMS_INPUT_HAS_FAULT_SUMMARY;
  }

  /* FMS owns initialization of this output, including the not-ready case.
   * The task keeps the workspace off its stack. */
  const Status planning_status = fms_policy_update(&input, &fms_output);
  runtime_stats.planning_status = planning_status;
  runtime_stats.planning_updates++;
  bool guard_accepted = false;
  const bool revocation = fms_output.actuation_permit.permit_flags == PERMIT_FLAG_REVOKED;
  /* Revoke/renew directly before doing any more planning work. */
  if (planning_status == STATUS_OK || revocation)
  {
    const Status permit_status =
        actuator_update_permit(&fms_output.actuation_permit, runtime_now_us());
    guard_accepted = permit_status == STATUS_OK;
    if (revocation) {
      if (guard_accepted)
        fms_confirm_revocation(&fms_output.actuation_permit);
      else
        actuator_guard_hold_failed_revocation(fms_output.actuation_permit.permit_epoch);
    }
    if (permit_status != STATUS_OK)
    {
      runtime_stats.last_error = permit_status;
    }
  }
  publish_permit_before_guidance(&fms_output.actuation_permit, guard_accepted);
#ifdef FLIGHT_BENCH_CLOSED_LOOP
  const uint32_t fms_us = (uint32_t)(runtime_now_us() - now);
  if (fms_us > flight_bench_plan_timing[1])
    flight_bench_plan_timing[1] = fms_us;
#endif
  if (input.mission_candidate)
  {
    const Status release_status = runtime_data_release_mission();
    if (release_status != STATUS_OK)
    {
      runtime_stats.last_error = release_status;
    }
  }
  /* Translate only a validated M4 ground-disarm decision plus its matching
   * revoked permit. Keep the short-lived certificate in the bundle long enough
   * for the 1 ms actuator owner to consume it; never synthesize it while airborne.
   * The bench closed-loop image executes the dry-run actuator with no motor:
   * a ground-stop latch would only terminate the acceptance run, and no physical
   * output exists to stop. The executor path is otherwise identical. */
#ifndef FLIGHT_BENCH_CLOSED_LOOP
  update_ground_stop_certificate(&fms_output, runtime_now_us(), planning_status == STATUS_OK);
#endif
  if (planning_status == STATUS_OK && next_origin) {
    EstimatorResetRequest reset;
    if (!fms_authorize_origin_reset(&origin,next_origin,&reset)) {
      int reset_queued = 0;
      if (runtime_data_lock(RT_WAITING_FOREVER))
      {
        if (!runtime_data.have_origin_reset)
        {
          runtime_data.origin_reset = reset;
          runtime_data.have_origin_reset = 1u;
          reset_queued = 1;
        }
        runtime_data_unlock();
      }
      else
      {
        runtime_stats.last_error = STATUS_NOT_READY;
      }
      if (reset_queued)
      {
        (void)rt_sem_release(&runtime_data.imu_event);
      }
    }
  }
  if (planning_status == STATUS_OK)
    refresh_guidance_navigation(&nav_cap);
  memset(&gin,0,sizeof(gin));
  gin.navigation = &planning_nav;
  gin.navigation_capability = &nav_cap;
  gin.directive=&fms_output.directive; gin.safety_envelope=&fms_output.safety_envelope;
  gin.landed_state=&fms_output.landed_state; gin.authorized_operator_input=&fms_output.authorized_operator_input;
  gin.authority_status=&fms_output.authority_status; gin.authorized_mission=&fms_output.authorized_mission;
  gin.active_permit=&fms_output.actuation_permit; gin.geofences=fms_output.geofences;
  gin.geofence_count=fms_output.geofence_count; gin.control_time_us=planning_nav.header.timestamp_sample_us;
#ifdef FLIGHT_M5_HOST_PLANNER
  static ProductObstacleObservation observations[PRODUCT_MAX_GUIDANCE_OBSERVATIONS_PER_UPDATE];
  if (planning_status == STATUS_OK && runtime_data_lock(0)) {
    gin.observation_count = runtime_data.obstacle_count;
    if (gin.observation_count != 0u) {
      memcpy(observations, runtime_data.obstacle_observations,
             gin.observation_count * sizeof(observations[0]));
      gin.observations = observations;
      runtime_data.obstacle_count = 0u;
    }
    runtime_data_unlock();
  }
#endif
  gin.evaluation_time_us=runtime_now_us();
  if (planning_status == STATUS_OK) {
    const Status guidance_status = guidance_update(&gin, &guidance_output);
#ifdef FLIGHT_BENCH_CLOSED_LOOP
    if (gin.control_time_us && gin.evaluation_time_us >= gin.control_time_us) {
      const uint32_t age = (uint32_t)(gin.evaluation_time_us - gin.control_time_us);
      if (age > flight_bench_guidance_timing[3])
        flight_bench_guidance_timing[3] = age;
      if (guidance_status == STATUS_STALE_DATA && age > flight_bench_guidance_timing[4])
        flight_bench_guidance_timing[4] = age;
    }
    if (guidance_status == STATUS_STALE_DATA)
      ++flight_bench_guidance_timing[1];
    else if (guidance_status != STATUS_OK)
      ++flight_bench_guidance_timing[2];
#endif
    if (guidance_status != STATUS_OK) {
      runtime_stats.last_error = guidance_status;
      memset(&guidance_output, 0, sizeof(guidance_output));
    }
  } else {
    memset(&guidance_output, 0, sizeof(guidance_output));
  }
#ifdef FLIGHT_BENCH_CLOSED_LOOP
  flight_bench_fms_probe[0] = fms_output.state_snapshot.arm_state;
  flight_bench_fms_probe[1] = fms_output.state_snapshot.flight_mode;
  flight_bench_fms_probe[2] = fms_output.state_snapshot.failsafe_level;
  flight_bench_fms_probe[3] = (int32_t)fms_output.actuation_permit.permit_flags;
  flight_bench_fms_probe[4] = (int32_t)fms_output.actuation_permit.permit_epoch;
  flight_bench_fms_probe[5] = fms_output.directive.operation_code;
  flight_bench_fms_probe[6] = fms_output.directive.guidance_mode_code;
  flight_bench_fms_probe[7] = guidance_output.guidance_status.guidance_state;
  flight_bench_fms_probe[8] = (int32_t)guidance_output.feasibility.feasible;
  flight_bench_fms_probe[9] = fms_output.state_snapshot.authority;
  flight_bench_fms_probe[10] = (int32_t)planning_status;
  flight_bench_fms_probe[11] = (int32_t)runtime_stats.last_error;
#endif
  {
    OperatingPoint point; memset(&point,0,sizeof(point));
    memcpy(point.state.state,planning_nav.core.position_ned_m,3*sizeof(float));
    memcpy(point.state.state+3,planning_nav.core.velocity_ned_mps,3*sizeof(float));
    point.operating_speed_mps = hypotf(hypotf(point.state.state[3], point.state.state[4]),
                                       point.state.state[5]);
#ifdef FLIGHT_HOST_SIL
    point.operating_voltage_v = 16.0f;
#endif
    if (control_model_get_view(&point,.02f,&fms_output.safety_envelope,&control_model) != STATUS_OK)
      memset(&control_model,0,sizeof(control_model));
  }
  const ActuationPermit *permit = &fms_output.actuation_permit;
  const GuidanceStatus *guidance = &guidance_output.guidance_status;
  const bool control_active = guard_accepted && permit->permit_flags == PERMIT_SCOPE_CONTROL_ACTIVE;
  const bool candidate_ready = control_active && !reference_follow_up_used &&
      guidance_output.feasibility.feasible && guidance->reference_epoch &&
      (guidance->guidance_state == GUIDANCE_STATE_READY ||
       guidance->guidance_state == GUIDANCE_STATE_ACTIVE);
  const bool request_reference_permit = candidate_ready &&
      guidance->guidance_state == GUIDANCE_STATE_READY &&
      guidance->reference_epoch != permit->reference_epoch &&
      guidance->reference_epoch != requested_reference_epoch;
  bool request_lease_renewal = false;
  if (candidate_ready && guidance->reference_epoch == permit->reference_epoch) {
    const int32_t ticks_to_release = (int32_t)(next_release - rt_tick_get());
    const uint64_t now_us = runtime_now_us();
    if (ticks_to_release > 0) {
      const uint64_t handoff_deadline = now_us + PERMIT_HANDOFF_MARGIN_US +
          (uint64_t)ticks_to_release * 1000000u / RT_TICK_PER_SECOND;
      request_lease_renewal = permit->permit_expires_at_us < handoff_deadline &&
          guidance->reference_expires_at_us > handoff_deadline;
    }
  }
  if (!runtime_data_lock(RT_WAITING_FOREVER))
  {
    runtime_stats.last_error = STATUS_NOT_READY;
    return control_active;
  }
  ControlPlan *plan = &runtime_data.control_plan;
  plan->reference = guidance_output.reference;
  plan->pilot_control_reference = guidance_output.pilot_control_reference;
  plan->guidance_status = guidance_output.guidance_status;
  plan->directive = fms_output.directive;
  plan->envelope = fms_output.safety_envelope;
  plan->authority = fms_output.authority_status;
  if (guard_accepted)
    plan->permit = fms_output.actuation_permit;
  else
    memset(&plan->permit, 0, sizeof(plan->permit));
  plan->model = control_model;
  runtime_data.ground_stop_certificate = ground_stop_certificate;
  runtime_data.bundle_ready = 1u;
  ++runtime_data.bundle_revision;
  ++runtime_data.plan_revision;
  {
    const uint32_t evidence = fms_output.decision_event.evidence_mask;
    const bool failsafe_changed = planning_status == STATUS_OK &&
      (runtime_data.fms.failsafe_level != fms_output.state_snapshot.failsafe_level ||
       runtime_data.fms_failsafe_evidence != evidence);
    const bool fault_changed = input.fault_summary &&
      (runtime_data.fault_summary.fault_domain_mask != fault_summary.fault_domain_mask ||
       runtime_data.fault_summary.highest_severity_fault_id != fault_summary.highest_severity_fault_id ||
       runtime_data.fault_summary.active_fault_count != fault_summary.active_fault_count);
    int changed = runtime_data.fms.arm_state != fms_output.state_snapshot.arm_state ||
      runtime_data.fms.authority_epoch != fms_output.state_snapshot.authority_epoch ||
      runtime_data.fms.directive_epoch != fms_output.state_snapshot.directive_epoch ||
      runtime_data.fms.failsafe_level != fms_output.state_snapshot.failsafe_level;
    runtime_data.fms = fms_output.state_snapshot;
    runtime_data.landed = fms_output.landed_state;
    runtime_data.prearm = fms_output.prearm_result;
    if (planning_status == STATUS_OK)
      runtime_data.fms_failsafe_evidence = evidence;
    if (input.fault_summary)
      runtime_data.fault_summary = fault_summary;
#if defined(FLIGHT_M5_HOST_PLANNER) || defined(FLIGHT_GCS_SIGNING_ENABLED)
    runtime_data.mission_status = fms_output.mission_status;
#endif
#ifdef FLIGHT_GCS_SIGNING_ENABLED
    for (uint16_t i = 0; i < fms_output.command_result_count; ++i) {
      const CommandAck *result = &fms_output.command_results[i];
      if (result->request_source_id == SOURCE_GCS)
        runtime_data.gcs_ack = *result;
    }
#endif
    runtime_data_unlock();
    /* Trigger NMPC after the coherent FMS/M5 publication. The capped wakeup
     * coalesces notifications while the latest bundle remains in the mailbox. */
    (void)rt_sem_release(&runtime_data.mpc_event);
    if (request_reference_permit || request_lease_renewal) {
      /* Give M4 the fresh M5 result once per period. M4 signs independently
       * and M7 still verifies the resulting reference binding and expiry. */
      if (request_reference_permit)
        requested_reference_epoch = guidance->reference_epoch;
      reference_follow_up_used = true;
      (void)rt_sem_release(&runtime_data.plan_event);
#ifdef FLIGHT_BENCH_CLOSED_LOOP
      ++flight_bench_guidance_timing[request_reference_permit ? 5u : 6u];
#endif
    }
    runtime_data_set_event_epochs(&fms_output.state_snapshot);
    if (fault_changed)
      runtime_data_record_event(SOURCE_PLATFORM, RUNTIME_EVENT_FAULT_SUMMARY,
          fault_summary.highest_severity_fault_id, fault_summary.highest_severity, runtime_now_us());
    if (failsafe_changed)
      runtime_data_record_event(SOURCE_M4, RUNTIME_EVENT_FMS_FAILSAFE, evidence,
          fms_output.state_snapshot.failsafe_level, runtime_now_us());
    if (changed)
    {
      runtime_data_record_event(SOURCE_M4, 0, fms_output.decision_event.reason_code,
          fms_output.state_snapshot.failsafe_level, runtime_now_us());
    }
  }
#ifdef FLIGHT_BENCH_CLOSED_LOOP
  ++flight_bench_plan_timing[0];
  const uint32_t planning_us = (uint32_t)(runtime_now_us() - now);
  if (planning_us > flight_bench_plan_timing[2])
    flight_bench_plan_timing[2] = planning_us;
#endif
  return control_active;
}

#ifdef FLIGHT_M5_SOFTWARE_TEST
void flight_m5_test_mission_step(void)
{
  (void)task_mission_step(rt_tick_get() + rt_tick_from_millisecond(TASK_MISSION_PERIOD_MS));
}

void flight_sil_mission_step(rt_tick_t next_release, bool periodic)
{
  if (periodic)
    reference_follow_up_used = false;
  (void)task_mission_step(next_release);
}
#endif

/* The bench closed-loop image adds the operator/link fixture and the full FMS
 * output view to this task; its measured high-water mark reached 92.5% of the
 * product stack, so the acceptance image gets a larger stack. Product builds
 * keep the budgeted 4096 B. */
#if defined(FLIGHT_M5_HOST_PLANNER)
static uint8_t task_mission_stack[8192] __attribute__((aligned(8)));
#elif defined(FLIGHT_BENCH_CLOSED_LOOP)
static uint8_t task_mission_stack[6144] __attribute__((aligned(8)));
#else
static uint8_t task_mission_stack[4096] __attribute__((aligned(8)));
#endif


static void task_mission_entry(void *parameter)
{
    (void)parameter;
    const rt_tick_t period = rt_tick_from_millisecond(TASK_MISSION_PERIOD_MS);
    rt_tick_t release = rt_tick_get() + period;
    planning_reservation_enabled = false;
    requested_reference_epoch = 0u;
    reference_follow_up_used = false;
    memset(&guidance_output, 0, sizeof(guidance_output));
    memset(&ground_stop_certificate, 0, sizeof(ground_stop_certificate));
    while (runtime_running()) {
        rt_tick_t now = rt_tick_get();
        const rt_int32_t remaining = (rt_int32_t)(release - now);
        if (remaining > 0)
            (void)rt_sem_take(&runtime_data.plan_event, remaining);
        if (!runtime_running())
            break;
        now = rt_tick_get();
        /* Keep the periodic phase even when an origin event wakes the task.
         * A relative 20 ms wait after planning consumed the Permit margin. */
        if ((rt_int32_t)(now - release) >= 0) {
            release += ((now - release) / period + 1u) * period;
            reference_follow_up_used = false;
        }
        const bool control_active = task_mission_step(release);
        planning_release_tick = release;
        planning_reservation_enabled = control_active;
    }
    planning_reservation_enabled = false;
}

const TaskDescriptor task_mission = {
    "mission",
    task_mission_entry,
    task_mission_stack,
    sizeof(task_mission_stack),
    TASK_MISSION_PRIORITY,
};
