/* Navigation task: 1 kHz INS owner.
 * The IMU publish event or 1 ms timeout triggers one navigation and
 * fast-control step. */
#include <rtthread.h>
#include "task_config.h"
#include "runtime_internal.h"
#include "calibration/sensor_calibration_service.h"
#include "contract_checks/algorithm_checks.h"
#include "sample_acquisition/sensor_input.h"
#include "source_health/sensor_integrity.h"
#include "ins_interface.h"
#include "messages/message_ids.h"
#include "task_sensor_metrics.h"
#include <string.h>

static const sensor_imu_config_t *imu_config;
static const ProductEstimatorConfigPayload *estimator_config;
static ControlBundle fast_bundle;
static ActuatorCommitReceipt fast_receipt;
static uint32_t fast_bundle_revision;
static uint32_t fast_plan_revision;
static NavigationCapability fast_nav_cap;
static ControllerOutput controller_output;
static si_manager_t integrity;
static SensorUsePolicy policies[RUNTIME_SENSOR_COUNT];
static uint32_t consistency_sequence[RUNTIME_SENSOR_COUNT];
static uint16_t consistency_count[RUNTIME_SENSOR_COUNT];
static uint16_t consistency_rejected[RUNTIME_SENSOR_COUNT];
static uint16_t consistency_accepted[RUNTIME_SENSOR_COUNT];
static uint32_t consistency_state_epoch;
static uint32_t sensor_rejects[RUNTIME_SENSOR_COUNT];
static uint32_t sensor_gaps[RUNTIME_SENSOR_COUNT];
static sensor_context_t imu_context;
static uint64_t policy_refresh;
static uint64_t last_calibration_tick_us;
#if defined(FLIGHT_BENCH_CLOSED_LOOP)
/* Acceptance probe: IMU transport->estimator admission path.
 * [0] read status [1] decoded [2] withheld by mount alignment
 * [3] estimator push status [4] estimator health state (-1 = query failed)
 * [5] NOT_READY status before the static-alignment exemption. */
volatile int32_t flight_bench_sensor_probe[8];
volatile uint32_t flight_bench_control_status[12];
#endif
/* HIL and native full-rate builds preserve the source cadence. The compact
 * profile admits one barometer or magnetometer sample per source per 30 ms. */
#if defined(FLIGHT_SIM_LINK) || defined(FLIGHT_M3_BENCH_ALL_AIDING) || defined(FLIGHT_M3_FULL_RATE_AIDING)
#define AIDING_MIN_INTERVAL_US 0u
#else
#define AIDING_MIN_INTERVAL_US 30000u
#endif
/* Replay uses a 5 ms accounting period. Full-rate aiding has a larger
 * budget for the deeper history and mapped GNSS latency. */
#ifndef FLIGHT_M3_REPLAY_BUDGET_US
#if defined(FLIGHT_M3_BENCH_ALL_AIDING) || defined(FLIGHT_M3_FULL_RATE_AIDING)
#define FLIGHT_M3_REPLAY_BUDGET_US 3600u
#else
#define FLIGHT_M3_REPLAY_BUDGET_US 800u
#endif
#endif
#if !defined(FLIGHT_HOST_TEST) && (FLIGHT_M3_REPLAY_BUDGET_US == 0u)
#error "A production image must not disable the INS replay budget"
#endif
#if FLIGHT_M3_REPLAY_BUDGET_US > 5000u
#error "INS replay budget must not exceed its 5 ms accounting period"
#endif
#if AIDING_MIN_INTERVAL_US > 0u
static uint64_t last_aiding_us[2];
#endif
#if defined(FLIGHT_M3_COST_PROBE)
/* TEMPORARY bench diagnostic: sensor admission accounting.
 * [0] baro decimation skips [1] mag decimation skips
 * [2] push rejects baro [3] push rejects gnss [4] push rejects mag
 * [5] measurements taken [6] gnss measurements [7] baro measurements. */
volatile int32_t task_diag_probe[8];
#endif
#if defined(FLIGHT_M3_COST_PROBE) || defined(FLIGHT_BENCH_CLOSED_LOOP)
/* Bench diagnostic: why M3 rejected an M2-submitted observation.
 * Indexed [(sensor_instance_id-1)*16 + (-Status)] so the failure cause is a
 * board-visible fact instead of an inference. */
volatile uint32_t m3_push_reject_hist[64];
volatile uint32_t m3_push_expired[4];
#endif
#if defined(FLIGHT_M3_COST_PROBE)
/* TEMPORARY H723 bring-up FDIR recovery probe: why a consistent shadow
 * evaluation does not advance the source out of isolation.
 * [0] per-source consume iterations, [1] fetch/header/epoch/policy/expiry
 * rejections, [2] mode-2 shadow reports, [3] consistent, [4] inconsistent,
 * [5] si_report_shadow non-OK, [6] last rejection reason, [7] state-epoch
 * hand-backs. */
volatile int32_t si_diag_probe[8];
#endif

static void local_header(ContractHeader *h,unsigned source,unsigned type,uint64_t now) {
  ClockInstant c; memset(h,0,sizeof(*h));
  if(clock_read(&c)) return;
  h->schema_major=CONTRACT_SCHEMA_MAJOR; h->schema_minor=CONTRACT_SCHEMA_MINOR;
  h->profile_id=PRODUCT_PROFILE_ID; h->boot_id=c.boot_id; h->time_epoch=c.time_epoch;
  h->source_id=(uint16_t)source; h->message_type=(uint16_t)type;
  h->timestamp_sample_us=now; h->timestamp_publish_us=now; h->valid_until_us=now+200000;
  h->frame_id=FRAME_LOCAL_NED; h->validity_flags=3;
  h->timestamp_quality=TIMESTAMP_QUALITY_HARDWARE_CAPTURED;
  h->timestamp_flags=TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED;
}
static void refresh_policies(uint64_t now) {
  unsigned i; si_state_t previous[RUNTIME_SENSOR_COUNT];
  for(i=0;i<RUNTIME_SENSOR_COUNT;++i) previous[i]=si_state(&integrity,i+1);
  (void)si_tick(&integrity,now);
  for(i=0;i<RUNTIME_SENSOR_COUNT;++i) {
    SensorUsePolicy *p=&policies[i];
    si_policy_t state=si_policy(&integrity,i+1);
    if(previous[i]!=SI_SOURCE_ISOLATED && si_state(&integrity,i+1)==SI_SOURCE_ISOLATED)
      sensor_gaps[i]++;
    unsigned next=state==SI_POLICY_USABLE ? SENSOR_USE_NORMAL :
                  state==SI_POLICY_DEGRADED ? SENSOR_USE_DEGRADED : SENSOR_USE_REJECT;
    if(p->use_state!=next) {
      p->use_state=(uint16_t)next;p->policy_epoch++;p->effective_time_us=now;
      consistency_count[i]=consistency_rejected[i]=consistency_accepted[i]=0;
    }
    local_header(&p->header,SOURCE_HEALTH,MSG_SENSOR_USE_POLICY,now);
    p->degraded_noise_profile_id=next==SENSOR_USE_DEGRADED ? 1 : 0;
    p->evaluation_flags=(i!=0 && next==SENSOR_USE_REJECT) ? SENSOR_USE_EVAL_ALLOW_SHADOW : 0;
    p->policy_expires_at_us=p->header.valid_until_us;
    (void)estimator_set_sensor_policy(p,now);
  }
}
static void publish_sensor_health(uint64_t now) {
  static const unsigned logical_source[RUNTIME_SENSOR_COUNT]={SOURCE_IMU,SOURCE_MAG,SOURCE_BARO,SOURCE_GNSS};
  RuntimeSensorHealth snapshot[RUNTIME_SENSOR_COUNT];
  unsigned changed_status=0u, changed_fields=0u;
  for(unsigned i=0;i<RUNTIME_SENSOR_COUNT;++i) {
    const si_source_t *s=&integrity.sources[i]; RuntimeSensorHealth h={0};
    h.sensor_instance_id=i+1;h.policy_epoch=policies[i].policy_epoch;
    h.use_state=policies[i].use_state;h.reject_count=sensor_rejects[i];h.gap_count=sensor_gaps[i];
    h.health_state=s->state==SI_SOURCE_ISOLATED ? 5 : s->state==SI_SOURCE_PROBATION ? 7 :
      s->state==SI_SOURCE_SUSPECT ? (s->recovery_degraded ? 4 : 3) : s->last_valid_us ? 2 : 1;
    const uint64_t reception = s->last_received_us ? s->last_received_us : s->last_valid_us;
    h.reason_code=h.health_state==1 ? 2 : h.health_state==2 ? 0 :
      reception && now >= reception && now - reception > s->timeout_us ? 17 : 11;
    if(i==1 && !(estimator_config->aiding_mask&PRODUCT_AIDING_MAG)) {
      h.health_state=4;h.reason_code=19;h.use_state=SENSOR_USE_REJECT;
    }
    snapshot[i]=h;
    /* This task is the only writer. Readers still copy under the mutex. */
    const RuntimeSensorHealth *old=&runtime_data.sensors[i];
    const unsigned bit=1u<<i;
    if(old->health_state!=h.health_state || old->use_state!=h.use_state)
      changed_status|=bit;
    if((changed_status&bit) || old->sensor_instance_id!=h.sensor_instance_id ||
       old->policy_epoch!=h.policy_epoch || old->reason_code!=h.reason_code ||
       old->reject_count!=h.reject_count || old->gap_count!=h.gap_count)
      changed_fields|=bit;
  }
  if(!changed_fields || !runtime_data_lock(0)) return;
  for(unsigned i=0;i<RUNTIME_SENSOR_COUNT;++i)
    if(changed_fields&(1u<<i)) runtime_data.sensors[i]=snapshot[i];
  runtime_data_unlock();
  for(unsigned i=0;i<RUNTIME_SENSOR_COUNT;++i) {
    const RuntimeSensorHealth *h=&snapshot[i];
    if(changed_status&(1u<<i))
      runtime_data_record_event(logical_source[i],0,h->reason_code,h->health_state>=5 ? 2 : h->reason_code ? 1 : 0,now);
  }
}
static void consume_consistency(uint64_t now) {
  unsigned i;
  const uint32_t required_evidence = SENSOR_EVIDENCE_TIME_READY |
      SENSOR_EVIDENCE_CALIBRATION_READY | SENSOR_EVIDENCE_NUMERIC_READY |
      SENSOR_EVIDENCE_CONSISTENCY_READY;
  /* A new estimator state epoch voids every prior consistency conclusion: an
   * origin/state reset legitimately changes the navigation reference. Hand
   * isolated sources back to probation on that transition so the shadow path
   * can re-prove them; probation/promotion rules still gate re-admission, so
   * nothing is silently re-trusted. This also uses the designed
   * SI_EVIDENCE_RECOVERED path, which no caller exercised before. */
  if (fast_bundle.nav.state_epoch != consistency_state_epoch) {
    consistency_state_epoch = fast_bundle.nav.state_epoch;
    for (i = 1; i < 4; ++i) {
      (void)si_report(&integrity, i + 1, SI_EVIDENCE_RECOVERED, now);
#if defined(FLIGHT_M3_COST_PROBE)
      ++si_diag_probe[7];
#endif
      consistency_sequence[i] = 0;
      consistency_count[i] = 0;
      consistency_rejected[i] = consistency_accepted[i] = 0;
    }
  }
  for(i=1;i<RUNTIME_SENSOR_COUNT;++i) {
    SensorConsistencyEvidence e;
    uint16_t old_rejected=consistency_rejected[i],old_accepted=consistency_accepted[i];
#if defined(FLIGHT_M3_COST_PROBE)
    ++si_diag_probe[0];
#endif
    if(ins_get_new_sensor_consistency(i+1,consistency_sequence[i],&e) ||
       e.header.sequence==consistency_sequence[i] ||
       !runtime_data_header_is_current(&e.header,now) || e.policy_epoch!=policies[i].policy_epoch ||
       e.state_epoch!=fast_bundle.nav.state_epoch ||
       e.calibration_version!=estimator_config->calibration_version ||
       e.evidence_expires_at_us<=now || (e.evidence_flags & required_evidence) != required_evidence) {
#if defined(FLIGHT_M3_COST_PROBE)
      ++si_diag_probe[1];
      si_diag_probe[6] = 1;
#endif
      continue;
    }
    if(e.evaluated_count<consistency_count[i]) old_rejected=old_accepted=0;
    consistency_sequence[i]=e.header.sequence; consistency_count[i]=e.evaluated_count;
    consistency_rejected[i]=e.rejected_count; consistency_accepted[i]=e.accepted_count;
    if(e.rejected_count>=old_rejected) sensor_rejects[i]+=e.rejected_count-old_rejected;
    if(e.evaluation_mode==2 && policies[i].use_state==SENSOR_USE_REJECT) {
      const bool consistent = (e.rejected_count==old_rejected &&
          e.accepted_count>old_accepted);
#if defined(FLIGHT_M3_COST_PROBE)
      ++si_diag_probe[2];
      if (consistent) ++si_diag_probe[3]; else ++si_diag_probe[4];
#endif
      const si_status_t shadow_status = si_report_shadow(&integrity,i+1,consistent,
          e.header.sequence,now);
      /* While the source is in the degraded recovery state (SUSPECT) the state
       * machine promotes on consecutive accepted samples; a validated shadow
       * consistency result is stronger evidence than plain reception, so feed it
       * into the recovery streak. In PROBATION this is a no-op by design. */
      if (consistent) {
        (void)si_report(&integrity,i+1,SI_EVIDENCE_SAMPLE_ACCEPTED,now);
      }
#if defined(FLIGHT_M3_COST_PROBE)
      if (shadow_status != SI_OK) { ++si_diag_probe[5]; si_diag_probe[6] = 2; }
#endif
      (void)shadow_status;
    } else if(e.evaluation_mode==1 && policies[i].use_state!=SENSOR_USE_REJECT) {
      if(e.rejected_count>old_rejected) (void)si_report(&integrity,i+1,SI_EVIDENCE_SAMPLE_REJECTED,now);
      else if(e.accepted_count>old_accepted) (void)si_report(&integrity,i+1,SI_EVIDENCE_SAMPLE_ACCEPTED,now);
    }
  }
}

Status task_sensor_prepare(const sensor_imu_config_t *imu,
                           const ProductEstimatorConfigPayload *estimator,
                           const ClockInstant *clock)
{
    static const si_config_t integrity_config = {3, 10, 20, 2000000, 200000, 2000000};
    /* A missing 10 Hz epoch spans two periods. The next valid PVT can still
     * arrive within its 50 ms transport budget without a receiver outage. */
    const uint64_t gnss_timeout_us = 2u * 100000u + GNSS_EVENT_VALIDITY_US;

    if (!imu || !estimator || !clock) {
        return STATUS_INVALID_ARGUMENT;
    }

    imu_config = imu;
    estimator_config = estimator;
    memset(&fast_bundle, 0, sizeof(fast_bundle));
    memset(&fast_receipt, 0, sizeof(fast_receipt));
    fast_bundle_revision = 0u;
    fast_plan_revision = 0u;
    memset(&fast_nav_cap, 0, sizeof(fast_nav_cap));
    memset(&controller_output, 0, sizeof(controller_output));
    memset(policies, 0, sizeof(policies));
    memset(consistency_sequence, 0, sizeof(consistency_sequence));
    memset(consistency_count, 0, sizeof(consistency_count));
    memset(consistency_rejected, 0, sizeof(consistency_rejected));
    memset(consistency_accepted, 0, sizeof(consistency_accepted));
    memset(sensor_rejects, 0, sizeof(sensor_rejects));
    memset(sensor_gaps, 0, sizeof(sensor_gaps));
    memset(&imu_context, 0, sizeof(imu_context));
    consistency_state_epoch = 0u;
    task_sensor_metrics_reset();
#if AIDING_MIN_INTERVAL_US > 0u
    memset(last_aiding_us, 0, sizeof(last_aiding_us));
#endif
    if (si_init(&integrity, &integrity_config) != SI_OK) {
        return STATUS_INVALID_ARGUMENT;
    }
    for (unsigned i = 0; i < 4; ++i) {
        const uint32_t source_id = i + 1u;
        if (si_register(&integrity, source_id) != SI_OK) {
            return STATUS_BUFFER_FULL;
        }
        /* GNSS (instance 4) is the only horizontal aiding source: soft
         * consistency evidence must degrade it, not exclude it. Device faults
         * and real no-data timeouts retain their isolation behavior. */
        if (source_id == 4u &&
            (si_set_soft_isolation_allowed(&integrity, source_id, false) != SI_OK ||
             si_set_source_timeout(&integrity, source_id, gnss_timeout_us) != SI_OK)) {
            return STATUS_NOT_READY;
        }
        policies[i].sensor_instance_id = source_id;
        policies[i].policy_epoch = 1u;
        policies[i].effective_time_us = clock->monotonic_us;
    }
    imu_context.boot_id = clock->boot_id;
    imu_context.time_epoch = clock->time_epoch;
    imu_context.profile_id = PRODUCT_PROFILE_ID;
    imu_context.sensor_instance_id = 1u;
    imu_context.sequence = 1u;
    refresh_policies(clock->monotonic_us);
    policy_refresh = 0u;
    last_calibration_tick_us = 0u;
    Status budget_status = ins_set_replay_budget(FLIGHT_M3_REPLAY_BUDGET_US, 5000u);
    if (budget_status != STATUS_OK) {
        return budget_status;
    }
    return STATUS_OK;
}

static void apply_pending_origin_reset(uint64_t now)
{
  EstimatorResetRequest reset;
  if (!runtime_data_lock(0))
    return;
  const bool pending = runtime_data.have_origin_reset != 0u;
  if (pending) {
    reset = runtime_data.origin_reset;
    runtime_data.have_origin_reset = 0u;
  }
  runtime_data_unlock();

  if (pending) {
    const Status status = estimator_reset(&reset);
    runtime_stats.last_error = status;
    runtime_data_record_event(SOURCE_M3, 0u, status == STATUS_OK ? 13u : (unsigned)-status,
                              status == STATUS_OK ? 0u : 1u, now);
  }
}

static void process_aiding_measurements(uint64_t now)
{
  for (unsigned count = 0; count < RUNTIME_MEASUREMENT_CAPACITY; ++count) {
    SensorMeasurement m;
    uint64_t admitted_at_us;
    if(!runtime_data_take_measurement(&m, &admitted_at_us)) break;
    task_sensor_metrics_measurement(&m, &fast_bundle.nav, now);
    /* Reception evidence: a source that was isolated for missing data becomes
     * usable (probation) as soon as valid samples flow again. Without this, a
     * receiver that is merely late (e.g. GNSS warm-up) would stay excluded for
     * the rest of the run because shadow evidence is sparse. */
    {
      const uint32_t instance = m.sensor_instance_id;
      if (instance >= 2u && instance <= RUNTIME_SENSOR_COUNT &&
          si_state(&integrity, instance) == SI_SOURCE_ISOLATED) {
        (void)si_report(&integrity, instance, SI_EVIDENCE_RECEPTION_RESTORED, now);
      }
    }
#if AIDING_MIN_INTERVAL_US > 0u
    if(m.measurement_kind==PRODUCT_MEASUREMENT_BARO ||
       m.measurement_kind==PRODUCT_MEASUREMENT_MAG) {
      const unsigned k=m.measurement_kind==PRODUCT_MEASUREMENT_BARO ? 0u : 1u;
      const uint64_t sample_us=m.header.timestamp_sample_us;
      if(last_aiding_us[k] && sample_us>=last_aiding_us[k] &&
         sample_us-last_aiding_us[k]<AIDING_MIN_INTERVAL_US) {
#if defined(FLIGHT_M3_COST_PROBE)
        ++task_diag_probe[k];
#endif
        runtime_stats.measurement_rejected++; continue;
      }
      last_aiding_us[k]=sample_us;
    }
#endif
    const Status push_status = ins_push_queued_measurement(&m, admitted_at_us);
    if(push_status) {
#if defined(FLIGHT_M3_COST_PROBE) || defined(FLIGHT_BENCH_CLOSED_LOOP)
      {
        const unsigned instance = m.sensor_instance_id;
        const unsigned code = (unsigned)(-push_status);
        if (instance >= 1u && instance <= RUNTIME_SENSOR_COUNT && code >= 1u && code < 16u) {
          ++m3_push_reject_hist[(instance - 1u) * 16u + code];
          if (m.header.valid_until_us <= now)
            ++m3_push_expired[instance - 1u];
        }
      }
#endif
#if defined(FLIGHT_M3_COST_PROBE)
      if (m.measurement_kind == PRODUCT_MEASUREMENT_BARO) ++task_diag_probe[2];
      else if (m.measurement_kind == PRODUCT_MEASUREMENT_GNSS) ++task_diag_probe[3];
      else if (m.measurement_kind == PRODUCT_MEASUREMENT_MAG) ++task_diag_probe[4];
#endif
      runtime_stats.measurement_rejected++;
    } else if (m.measurement_kind == PRODUCT_MEASUREMENT_GNSS) {
      /* An admitted PVT proves the receiver is delivering data. Its later
       * innovation result still owns the consistency streak and weighting. */
      (void)si_report(&integrity, m.sensor_instance_id, SI_EVIDENCE_SAMPLE_RECEIVED, now);
    }
#if defined(FLIGHT_M3_COST_PROBE)
    ++task_diag_probe[5];
    if (m.measurement_kind == PRODUCT_MEASUREMENT_GNSS) ++task_diag_probe[6];
    else if (m.measurement_kind == PRODUCT_MEASUREMENT_BARO) ++task_diag_probe[7];
#endif
    /* Queue admission is not NIS/shadow recovery evidence. An isolated
     * source cannot be promoted by decoding a packet successfully. */
  }
}

static void process_imu_batch(uint64_t *now)
{
  for (unsigned count = 0; count < 4u; ++count) {
    ImuSample sample;
    Status r=sensor_imu_read(imu_config, &imu_context, &sample, now);
    int decoded=r==STATUS_OK;
    if(r==STATUS_NOT_READY) break;
    runtime_stats.imu_batches++;
#if defined(FLIGHT_BENCH_CLOSED_LOOP)
    /* Acceptance probe: the per-sample path from transport read to estimator
     * admission, so a frozen nav_updates counter is explainable over SWD. */
    flight_bench_sensor_probe[0] = (int32_t)r;
    flight_bench_sensor_probe[1] = (int32_t)decoded;
#endif
    if(decoded) {
      runtime_stats.last_imu_us=sample.header.timestamp_sample_us;
      task_sensor_metrics_imu(&sample);
#if defined(FLIGHT_BENCH_MOUNT_ALIGN)
      /* Bench-only measured mounting alignment: while the ~1 s stationary
       * gravity window is still being collected the estimator must not see the
       * un-aligned samples, otherwise its static alignment initialises with
       * the inverted attitude (roll ~ -175 deg) before the rotation exists.
       * The hook installs the measured base rotation and returns false forever
       * after the window is accepted or fail-closed rejected. */
      if(runtime_calibration_bench_align_feed(&sample)) {
#if defined(FLIGHT_BENCH_CLOSED_LOOP)
        flight_bench_sensor_probe[2] = 1; /* withheld by mount alignment */
#endif
        r=STATUS_NOT_READY;
      } else
#endif
      {
#if defined(FLIGHT_SIM_LINK)
        r=estimator_push_imu(&sample);
#else
        r=ins_push_imu_for_update(&sample);
#endif
#if defined(FLIGHT_BENCH_CLOSED_LOOP)
        flight_bench_sensor_probe[2] = 0;
        flight_bench_sensor_probe[3] = (int32_t)r;
#endif
      }
    }
    /* Physical transport evidence never promotes a quarantined source. */
    if(si_state(&integrity,1)==SI_SOURCE_OK || si_state(&integrity,1)==SI_SOURCE_SUSPECT)
      (void)si_report(&integrity,1,decoded ? SI_EVIDENCE_SAMPLE_ACCEPTED : SI_EVIDENCE_SAMPLE_REJECTED, *now);
    if(r==STATUS_NOT_READY) {
      EstimatorHealth health;
#if defined(FLIGHT_BENCH_CLOSED_LOOP)
      {
        const Status health_status = estimator_get_health(&health);
        flight_bench_sensor_probe[4] =
            health_status ? -1 : (int32_t)health.common.health_state;
        flight_bench_sensor_probe[5] = (int32_t)r;
        if (!health_status && health.common.health_state == MODULE_HEALTH_INITIALIZING)
          r = STATUS_OK;
      }
#else
      if(!estimator_get_health(&health) && health.common.health_state==MODULE_HEALTH_INITIALIZING)
        r=STATUS_OK; /* A valid sample in the static alignment window. */
#endif
    }
    if(r) { runtime_stats.imu_rejected++; sensor_rejects[0]++; runtime_stats.navigation_status=r; }
    else {
      /* ControllerInput is a large aggregate; keep it off the sensor stack
       * (spec 07 arena rule) so the closed-loop path cannot overflow it. */
      static ControllerInput in;
      const uint64_t update_us = runtime_now_us();
      const bool imu_backlog = decoded && update_us > sample.header.timestamp_sample_us &&
          update_us - sample.header.timestamp_sample_us > 1500u;
      runtime_stats.navigation_status =
          ins_update_control_state(update_us,
              imu_backlog || runtime_planning_replay_window_active() ||
              runtime_mpc_replay_window_active(update_us), &fast_bundle.nav, &fast_nav_cap);
      consume_consistency(runtime_now_us());
      runtime_stats.nav_updates++; runtime_stats.last_navigation_us=fast_bundle.nav.header.timestamp_sample_us;
      if(runtime_data_lock(0)) {
#ifdef FLIGHT_LOGGER_ENABLE
        runtime_data.log_imu = sample;
#endif
        runtime_data.nav = fast_bundle.nav;
        runtime_data.nav_cap = fast_nav_cap;
        if (estimator_get_origin(&runtime_data.gcs_origin) != STATUS_OK)
          memset(&runtime_data.gcs_origin, 0, sizeof(runtime_data.gcs_origin));
        if(runtime_data.bundle_ready && fast_bundle_revision != runtime_data.bundle_revision) {
          /* An early M4 renewal only changes the permit. M5 publication
           * advances both revisions and replaces the entire plan. */
          if (fast_plan_revision != runtime_data.plan_revision) {
            fast_bundle.plan = runtime_data.control_plan;
            fast_plan_revision = runtime_data.plan_revision;
          } else {
            fast_bundle.plan.permit = runtime_data.control_plan.permit;
          }
          fast_bundle_revision = runtime_data.bundle_revision;
        }
        fast_bundle.actuator = runtime_data.actuator;
        fast_bundle.actuator_cap = runtime_data.actuator_cap;
        fast_receipt = runtime_data.receipt;
        runtime_data_unlock();
      }
      runtime_data_controller_input(&fast_bundle, &fast_receipt, &in, runtime_now_us());
      const Status control_status = controller_update(&in, &controller_output);
      runtime_stats.control_status = control_status;
#if defined(FLIGHT_BENCH_CLOSED_LOOP)
      if (control_status <= STATUS_OK &&
          control_status >= STATUS_NOT_PERMITTED)
        ++flight_bench_control_status[-control_status];
      const int32_t control_us = (int32_t)(runtime_now_us() - in.evaluation_time_us);
      flight_bench_sensor_probe[6] = control_us;
      if (control_us > flight_bench_sensor_probe[7])
        flight_bench_sensor_probe[7] = control_us;
#endif
      if (control_status == STATUS_OK)
        ++runtime_stats.control_updates;
      else
        ++runtime_stats.control_rejected;
      if(runtime_data_lock(0)) {
        runtime_data.control_cap=controller_output.capability;
        runtime_data.control_health=controller_output.health;
        if (control_status == STATUS_OK) {
          runtime_data.demand=controller_output.actuator_demand;runtime_data.have_demand=1;
          runtime_data.control_reference_id=fast_bundle.plan.guidance_status.reference_id;
        }
        runtime_data_unlock();
      }
    }
  }
}

static void publish_origin_candidate(uint64_t now)
{
  ContractHeader candidate;
  uint32_t next_origin = 0u;
  bool changed = false;
  const Status status = ins_get_pending_origin(&candidate, &next_origin);

  if (!runtime_data_lock(0))
    return;
  if (status == STATUS_OK) {
    const ContractHeader *previous = &runtime_data.origin_candidate;
    changed = candidate.sequence != previous->sequence ||
              candidate.timestamp_sample_us != previous->timestamp_sample_us ||
              next_origin != runtime_data.next_origin_id;
    runtime_data.origin_candidate = candidate;
    runtime_data.next_origin_id = next_origin;
  } else if (runtime_data.next_origin_id &&
             now >= runtime_data.origin_candidate.valid_until_us) {
    /* Keep a pending candidate through transient estimator stalls, up to
     * the original lease. M4 validates the candidate before authorization. */
    memset(&runtime_data.origin_candidate, 0, sizeof(runtime_data.origin_candidate));
    runtime_data.next_origin_id = 0u;
  }
  runtime_data_unlock();
  if (changed)
    (void)rt_sem_release(&runtime_data.plan_event);
}

static void task_sensor_step(void)
{
  uint64_t now = runtime_now_us();
  runtime_data_mark_heartbeat(RUNTIME_OWNER_SENSOR, now);
  apply_pending_origin_reset(now);
  if (now - policy_refresh >= 10000u) {
    refresh_policies(now);
    policy_refresh = now;
  }
  process_imu_batch(&now);
  process_aiding_measurements(runtime_now_us());
  publish_origin_candidate(now);

  const uint64_t publish_us = runtime_now_us();
  if (publish_us - last_calibration_tick_us >= 20000u) {
    last_calibration_tick_us = publish_us;
    sensor_calibration_tick(publish_us);
  }
  publish_sensor_health(publish_us);
  task_sensor_metrics_publish(&fast_bundle.nav, publish_us);
}

static uint8_t task_sensor_stack[7168] __attribute__((aligned(8)));

static void task_sensor_entry(void *parameter)
{
    const rt_tick_t period = rt_tick_from_millisecond(TASK_SENSOR_PERIOD_MS);
    (void)parameter;
    while (runtime_running()) {
        (void)rt_sem_take(&runtime_data.imu_event, period);
        if (runtime_running())
            task_sensor_step();
    }
}

const TaskDescriptor task_sensor = {
    "sensor",
    task_sensor_entry,
    task_sensor_stack,
    sizeof(task_sensor_stack),
    TASK_SENSOR_PRIORITY,
};
