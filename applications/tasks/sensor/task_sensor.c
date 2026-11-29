/* Navigation task: 1 kHz INS owner.
 * The IMU publish event or 1 ms timeout triggers one navigation and
 * fast-control step. */
#include <rtthread.h>
#include "task_config.h"
#include "runtime_internal.h"
#include "calibration/sensor_calibration_service.h"
#include "sample_acquisition/sensor_input.h"
#include "source_health/sensor_integrity.h"
#include "ins_interface.h"
#include "messages/message_ids.h"
#include <math.h>
#include <string.h>

static const sensor_imu_config_t *imu_config;
static const ProductEstimatorConfigPayload *estimator_config;
static ControlBundle fast_bundle;
static uint32_t fast_bundle_revision;
static NavigationCapability fast_nav_cap;
static ControllerOutput controller_output;
static si_manager_t integrity;
static SensorUsePolicy policies[4];
static uint32_t consistency_sequence[4];
static uint16_t consistency_count[4], consistency_rejected[4], consistency_accepted[4];
static uint32_t consistency_state_epoch;
static uint32_t sensor_rejects[4], sensor_gaps[4];
static sensor_context_t imu_context;
static uint64_t policy_refresh;
/* Spec 05 §5.3 re-admission: the measured H723 double-precision repropagation
 * cost cannot sustain 100 Hz aiding inside the 8% replay server. Baro/Mag
 * sampling is unchanged; only the admitted aiding rate is decimated and the
 * skipped samples are counted as measurement_rejected admission evidence. */
/* CR direction A fusion-rate policy. The 2026-11-29 full-rate experiment
 * (all 100 Hz BARO samples fused) saturated the replay server: CPU 18.7%,
 * 4,154 deadline misses and 245 lost GNSS records in 600 s. Raw samples are
 * never lost (the driver, calibration service and health metrics consume every
 * sample); only the FUSION rate is bounded to what the replay server can serve.
 * Zero data loss is enforced for admitted observations by the M3 retry path. */
#if defined(FLIGHT_M3_BENCH_ALL_AIDING)
#define AIDING_MIN_INTERVAL_US 0u
#else
#define AIDING_MIN_INTERVAL_US 30000u
#endif
/* P9 replay supply. Spec 05 requires <=400 us per 5 ms; bench accuracy work can
 * request a larger measured supply via -DFLIGHT_M3_REPLAY_BUDGET_US without
 * changing the production default (CR: M3-REPLAY-SUPPLY-02). */
/* Baseline correction (2026-11-28): measured replay step cost is ~85 us against
 * the 30 us reference used when 400 us/5 ms was chosen; full-rate GNSS+BARO
 * admission needs ~85 ms/s, i.e. more than the 8% server. The budget is now a
 * token bucket: 800 us/5 ms average with bounded burst credit (see
 * replay_credit_refill). CR: M3-REPLAY-SUPPLY-02. */
#ifndef FLIGHT_M3_REPLAY_BUDGET_US
#if defined(FLIGHT_M3_BENCH_ALL_AIDING)
/* Bench four-source profile: full-rate BARO+MAG+GNSS admission plus mapped
 * GNSS observations whose replay base is ~130-200 ms behind the live state.
 * 3600 us / 5 ms (72% token-bucket ceiling, burst-capped) keeps every admitted
 * batch inside the extended bench job window; measured usage stays far below
 * the ceiling. Production remains 800 us / 5 ms. */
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
static uint64_t last_aiding_us[2];
#if defined(FLIGHT_M3_COST_PROBE)
/* TEMPORARY bench diagnostic: sensor admission accounting.
 * [0] baro decimation skips [1] mag decimation skips
 * [2] push rejects baro [3] push rejects gnss [4] push rejects mag
 * [5] measurements taken [6] gnss measurements [7] baro measurements. */
volatile int32_t task_diag_probe[8];
/* TEMPORARY bench diagnostic: why M3 rejected an M2-submitted observation.
 * Indexed [(sensor_instance_id-1)*16 + (-Status)] so the failure cause is a
 * board-visible fact instead of an inference. */
volatile uint32_t m3_push_reject_hist[64];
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
  unsigned i; si_state_t previous[4];
  for(i=0;i<4;++i) previous[i]=si_state(&integrity,i+1);
  (void)si_tick(&integrity,now);
  for(i=0;i<4;++i) {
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
/* ------------------------------------------------------------------------- */
/* Derived sensor metrics for FCU_SENSOR_METRICS                            */
/*                                                                          */
/* These are quality indicators computed from the samples the owners        */
/* already consume. A metric stays validity-clear until its evidence window */
/* exists; the GCS must treat a clear bit as "not provided", never as zero. */
/* ------------------------------------------------------------------------- */
typedef struct {
  float accel_lp_mps2[3];
  float vibration_ms2;
  uint32_t vibration_samples;
  float gyro_mean_radps[3];
  float gyro_var_radps2[3];
  uint32_t stationary_samples;
  float mag_reference_ut;
  float mag_interference_gauss;
  uint32_t mag_samples;
  int mag_reference_valid;
  float baro_reference_offset_m;
  float baro_drift_m_per_min;
  uint32_t baro_samples;
  int baro_reference_valid;
  uint64_t baro_first_us;
  uint64_t last_metrics_us;
  uint32_t attitude_samples;
} SensorMetricState;
static SensorMetricState metrics_state;

static int metric_finite3(const float v[3]) {
  return isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2]);
}

static void sensor_metrics_imu(const ImuSample *sample) {
  const float alpha_lp = 0.02f, alpha_rms = 0.001f, alpha_stat = 0.001f;
  unsigned axis;
  if (!sample || !(sample->quality_flags & IMU_Q_ACCEL_VALID) ||
      !metric_finite3(sample->accel_frd_mps2)) return;
  for (axis = 0; axis < 3; ++axis)
    metrics_state.accel_lp_mps2[axis] +=
        alpha_lp * (sample->accel_frd_mps2[axis] - metrics_state.accel_lp_mps2[axis]);
  float hp2 = 0.0f;
  for (axis = 0; axis < 3; ++axis) {
    const float hp = sample->accel_frd_mps2[axis] - metrics_state.accel_lp_mps2[axis];
    hp2 += hp * hp;
  }
  metrics_state.vibration_ms2 += alpha_rms * (hp2 - metrics_state.vibration_ms2);
  if (metrics_state.vibration_samples < UINT32_MAX) ++metrics_state.vibration_samples;

  if (!(sample->quality_flags & IMU_Q_GYRO_VALID) || !metric_finite3(sample->gyro_frd_radps))
    return;
  const float accel_norm = sqrtf(sample->accel_frd_mps2[0] * sample->accel_frd_mps2[0] +
                                 sample->accel_frd_mps2[1] * sample->accel_frd_mps2[1] +
                                 sample->accel_frd_mps2[2] * sample->accel_frd_mps2[2]);
  const float gyro_norm = sqrtf(sample->gyro_frd_radps[0] * sample->gyro_frd_radps[0] +
                                sample->gyro_frd_radps[1] * sample->gyro_frd_radps[1] +
                                sample->gyro_frd_radps[2] * sample->gyro_frd_radps[2]);
  /* Stationarity gate: near-gravity specific force and small body rate. */
  if (fabsf(accel_norm - 9.80665f) > 1.2f || gyro_norm > 0.08f) return;
  for (axis = 0; axis < 3; ++axis) {
    const float delta = sample->gyro_frd_radps[axis] - metrics_state.gyro_mean_radps[axis];
    metrics_state.gyro_mean_radps[axis] += alpha_stat * delta;
    metrics_state.gyro_var_radps2[axis] +=
        alpha_stat * (delta * delta - metrics_state.gyro_var_radps2[axis]);
  }
  if (metrics_state.stationary_samples < UINT32_MAX) ++metrics_state.stationary_samples;
}

static void sensor_metrics_measurement(const SensorMeasurement *m, uint64_t now) {
  if (!m) return;
  if (m->measurement_kind == PRODUCT_MEASUREMENT_MAG &&
      (m->payload.mag.quality_flags & MAG_Q_FIELD_VALID) &&
      metric_finite3(m->payload.mag.field_frd_ut)) {
    const float norm = sqrtf(m->payload.mag.field_frd_ut[0] * m->payload.mag.field_frd_ut[0] +
                             m->payload.mag.field_frd_ut[1] * m->payload.mag.field_frd_ut[1] +
                             m->payload.mag.field_frd_ut[2] * m->payload.mag.field_frd_ut[2]);
    if (!metrics_state.mag_reference_valid && norm > 1.0f) {
      metrics_state.mag_reference_ut = norm;
      metrics_state.mag_reference_valid = 1;
    } else if (metrics_state.mag_reference_valid) {
      /* |B| is rotation invariant, so only a field change (interference or a
       * calibration shift) moves it. 1 Gauss = 100 uT. */
      const float deviation = fabsf(norm - metrics_state.mag_reference_ut) / 100.0f;
      metrics_state.mag_interference_gauss +=
          0.05f * (deviation - metrics_state.mag_interference_gauss);
    }
    if (metrics_state.mag_samples < UINT32_MAX) ++metrics_state.mag_samples;
  } else if (m->measurement_kind == PRODUCT_MEASUREMENT_BARO &&
             (m->payload.baro.quality_flags & BARO_Q_ALTITUDE_VALID) &&
             isfinite(m->payload.baro.altitude_m)) {
    const float nav_up_m = -fast_bundle.nav.core.position_ned_m[2];
    const float offset_m = m->payload.baro.altitude_m - nav_up_m;
    if (!metrics_state.baro_reference_valid) {
      metrics_state.baro_reference_offset_m = offset_m;
      metrics_state.baro_first_us = now;
      metrics_state.baro_reference_valid = 1;
    } else {
      const uint64_t elapsed_us = now > metrics_state.baro_first_us ? now - metrics_state.baro_first_us : 0u;
      const float elapsed_min = (float)elapsed_us / 60000000.0f;
      if (elapsed_min >= 0.25f) {
        const float slope = (offset_m - metrics_state.baro_reference_offset_m) / elapsed_min;
        metrics_state.baro_drift_m_per_min +=
            0.05f * (slope - metrics_state.baro_drift_m_per_min);
      }
    }
    if (metrics_state.baro_samples < UINT32_MAX) ++metrics_state.baro_samples;
  }
}

static void publish_sensor_metrics(uint64_t now) {
  RuntimeSensorMetrics out;
  unsigned axis;
  if (metrics_state.last_metrics_us != 0u && now - metrics_state.last_metrics_us < 500000u)
    return;
  metrics_state.last_metrics_us = now;
  memset(&out, 0, sizeof(out));
  out.updated_us = now;
  const NavigationSnapshot *nav = &fast_bundle.nav;
  if ((nav->core.valid_mask & NAV_VALID_ATTITUDE) &&
      isfinite(nav->core.attitude_std_rad[0]) && isfinite(nav->core.attitude_std_rad[1]) &&
      isfinite(nav->core.attitude_std_rad[2])) {
    const float sx = nav->core.attitude_std_rad[0], sy = nav->core.attitude_std_rad[1],
                sz = nav->core.attitude_std_rad[2];
    float magnitude_deg = sqrtf(sx * sx + sy * sy + sz * sz) * 57.29578f;
    if (magnitude_deg > 180.0f) magnitude_deg = 180.0f;
    out.attitude_error_deg = magnitude_deg;
    out.validity_mask |= RUNTIME_METRIC_ATTITUDE_ERROR;
    ++metrics_state.attitude_samples;
  }
  if (metrics_state.stationary_samples >= 1000u) {
    float variance = 0.0f;
    for (axis = 0; axis < 3; ++axis) variance += metrics_state.gyro_var_radps2[axis];
    out.gyro_bias_stability_dps = sqrtf(variance) * 57.29578f;
    out.validity_mask |= RUNTIME_METRIC_GYRO_STABILITY;
  }
  if (metrics_state.mag_samples >= 20u && metrics_state.mag_reference_valid) {
    out.mag_interference_gauss = metrics_state.mag_interference_gauss;
    out.validity_mask |= RUNTIME_METRIC_MAG_INTERFERENCE;
  }
  if (metrics_state.baro_reference_valid && now - metrics_state.baro_first_us >= 20000000u) {
    out.baro_drift_m_per_min = metrics_state.baro_drift_m_per_min;
    out.validity_mask |= RUNTIME_METRIC_BARO_DRIFT;
  }
  if (metrics_state.vibration_samples >= 1000u) {
    out.vibration_rms_g = sqrtf(metrics_state.vibration_ms2) / 9.80665f;
    out.validity_mask |= RUNTIME_METRIC_VIBRATION;
  }
  runtime_merge_sensor_metrics(&out);
}

static void publish_sensor_health(uint64_t now) {
  static const unsigned logical_source[RUNTIME_SENSOR_COUNT]={SOURCE_IMU,SOURCE_MAG,SOURCE_BARO,SOURCE_GNSS};
  RuntimeSensorHealth snapshot[RUNTIME_SENSOR_COUNT];
  unsigned changed=0u;
  for(unsigned i=0;i<RUNTIME_SENSOR_COUNT;++i) {
    const si_source_t *s=&integrity.sources[i]; RuntimeSensorHealth h={0};
    h.sensor_instance_id=i+1;h.policy_epoch=policies[i].policy_epoch;
    h.use_state=policies[i].use_state;h.reject_count=sensor_rejects[i];h.gap_count=sensor_gaps[i];
    h.health_state=s->state==SI_SOURCE_ISOLATED ? 5 : s->state==SI_SOURCE_PROBATION ? 7 :
      s->state==SI_SOURCE_SUSPECT ? (s->recovery_degraded ? 4 : 3) : s->last_valid_us ? 2 : 1;
    h.reason_code=h.health_state==1 ? 2 : h.health_state==2 ? 0 :
      s->last_valid_us && now>=s->last_valid_us && now-s->last_valid_us>integrity.config.timeout_us ? 17 : 11;
    if(i==1 && !(estimator_config->aiding_mask&PRODUCT_AIDING_MAG)) {
      h.health_state=4;h.reason_code=19;h.use_state=SENSOR_USE_REJECT;
    }
    snapshot[i]=h;
  }
  if(!runtime_data_lock(0)) return;
  for(unsigned i=0;i<RUNTIME_SENSOR_COUNT;++i) {
    const RuntimeSensorHealth *old=&runtime_data.sensors[i];
    if(old->health_state!=snapshot[i].health_state || old->use_state!=snapshot[i].use_state)
      changed|=1u<<i;
    runtime_data.sensors[i]=snapshot[i];
  }
  runtime_data_unlock();
  for(unsigned i=0;i<RUNTIME_SENSOR_COUNT;++i) {
    const RuntimeSensorHealth *h=&snapshot[i];
    if(changed&(1u<<i))
      runtime_data_record_event(logical_source[i],0,h->reason_code,h->health_state>=5 ? 2 : h->reason_code ? 1 : 0,now);
  }
}
static void consume_consistency(uint64_t now) {
  unsigned i;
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
  for(i=1;i<4;++i) {
    SensorConsistencyEvidence e;
    uint16_t old_rejected=consistency_rejected[i],old_accepted=consistency_accepted[i];
#if defined(FLIGHT_M3_COST_PROBE)
    ++si_diag_probe[0];
#endif
    if(estimator_get_sensor_consistency(i+1,&e) || e.header.sequence==consistency_sequence[i] ||
       !runtime_data_header_is_current(&e.header,now) || e.policy_epoch!=policies[i].policy_epoch ||
       e.state_epoch!=fast_bundle.nav.state_epoch ||
       e.calibration_version!=estimator_config->calibration_version ||
       e.evidence_expires_at_us<=now || (e.evidence_flags&15u)!=15u) {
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

    if (!imu || !estimator || !clock) {
        return STATUS_INVALID_ARGUMENT;
    }

    imu_config = imu;
    estimator_config = estimator;
    memset(&fast_bundle, 0, sizeof(fast_bundle));
    fast_bundle_revision = 0u;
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
    last_aiding_us[0] = last_aiding_us[1] = 0u;
    if (si_init(&integrity, &integrity_config) != SI_OK) {
        return STATUS_INVALID_ARGUMENT;
    }
    for (unsigned i = 0; i < 4; ++i) {
        const uint32_t source_id = i + 1u;
        if (si_register(&integrity, source_id, i == 0u) != SI_OK) {
            return STATUS_BUFFER_FULL;
        }
        /* GNSS (instance 4) is the only horizontal aiding source: soft
         * consistency evidence must degrade it, not exclude it. Device faults
         * and real no-data timeouts retain their isolation behavior. */
        if (source_id == 4u &&
            si_set_soft_isolation_allowed(&integrity, source_id, false) != SI_OK) {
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
    Status budget_status = ins_set_replay_budget(FLIGHT_M3_REPLAY_BUDGET_US, 5000u);
    if (budget_status != STATUS_OK) {
        return budget_status;
    }
    return STATUS_OK;
}

static void task_sensor_step(void) {
  unsigned budget; uint64_t now;

  now=runtime_now_us();
  runtime_data_mark_heartbeat(RUNTIME_OWNER_SENSOR,now);
  {
    EstimatorResetRequest reset; int have=0;
    if(runtime_data_lock(0)) {
      if(runtime_data.have_origin_reset) { reset=runtime_data.origin_reset; runtime_data.have_origin_reset=0; have=1; }
      runtime_data_unlock();
    }
    if(have) {
      runtime_stats.last_error=estimator_reset(&reset);
      runtime_data_record_event(SOURCE_M3,0,runtime_stats.last_error ? (unsigned)-runtime_stats.last_error : 13,
          runtime_stats.last_error ? 1 : 0,now);
    }
  }
  if(now-policy_refresh>=10000) { refresh_policies(now); policy_refresh=now; }
  for(budget=0;budget<RUNTIME_MEASUREMENT_CAPACITY;++budget) {
    SensorMeasurement m;
    if(!runtime_data_take_measurement(&m)) break;
    sensor_metrics_measurement(&m,now);
    /* Reception evidence: a source that was isolated for missing data becomes
     * usable (probation) as soon as valid samples flow again. Without this, a
     * receiver that is merely late (e.g. GNSS warm-up) would stay excluded for
     * the rest of the run because shadow evidence is sparse. */
    {
      const uint32_t instance = m.sensor_instance_id;
      if (instance >= 2u && instance <= 4u &&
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
        ++task_diag_probe[m.measurement_kind==PRODUCT_MEASUREMENT_BARO ? 0 : 1];
#endif
        runtime_stats.measurement_rejected++; continue;
      }
      last_aiding_us[k]=sample_us;
    }
#else
    (void)last_aiding_us;
#endif
    const Status push_status = estimator_push_measurement(&m);
    if(push_status) {
#if defined(FLIGHT_M3_COST_PROBE)
      {
        const unsigned instance = m.sensor_instance_id;
        const unsigned code = (unsigned)(-push_status);
        if (instance >= 1u && instance <= 4u && code >= 1u && code < 16u)
          ++m3_push_reject_hist[(instance - 1u) * 16u + code];
      }
      if (m.measurement_kind == PRODUCT_MEASUREMENT_BARO) ++task_diag_probe[2];
      else if (m.measurement_kind == PRODUCT_MEASUREMENT_GNSS) ++task_diag_probe[3];
      else if (m.measurement_kind == PRODUCT_MEASUREMENT_MAG) ++task_diag_probe[4];
#endif
      runtime_stats.measurement_rejected++;
    }
#if defined(FLIGHT_M3_COST_PROBE)
    ++task_diag_probe[5];
    if (m.measurement_kind == PRODUCT_MEASUREMENT_GNSS) ++task_diag_probe[6];
    else if (m.measurement_kind == PRODUCT_MEASUREMENT_BARO) ++task_diag_probe[7];
#endif
    /* Queue admission is not NIS/shadow recovery evidence. An isolated
     * source cannot be promoted by decoding a packet successfully. */
  }
  for(budget=0;budget<4;++budget) {
    ImuSample sample;
    Status r=sensor_imu_read(imu_config,&imu_context,&sample,&now);
    int decoded=r==STATUS_OK;
    if(r==STATUS_NOT_READY) break;
    runtime_stats.imu_batches++;
    if(decoded) {
      runtime_stats.last_imu_us=sample.header.timestamp_sample_us;
      sensor_calibration_feed_imu(&sample,runtime_now_us());
      sensor_metrics_imu(&sample);
      r=estimator_push_imu(&sample);
    }
    /* Physical transport evidence never promotes a quarantined source. */
    if(si_state(&integrity,1)==SI_SOURCE_OK || si_state(&integrity,1)==SI_SOURCE_SUSPECT)
      (void)si_report(&integrity,1,decoded ? SI_EVIDENCE_SAMPLE_ACCEPTED : SI_EVIDENCE_SAMPLE_REJECTED,now);
    if(r==STATUS_NOT_READY) {
      EstimatorHealth health;
      if(!estimator_get_health(&health) && health.common.health_state==MODULE_HEALTH_INITIALIZING)
        r=STATUS_OK; /* A valid sample in the static alignment window. */
    }
    if(r) { runtime_stats.imu_rejected++; sensor_rejects[0]++; runtime_stats.navigation_status=r; }
    else {
      ControllerInput in;
      runtime_stats.navigation_status=estimator_update(runtime_now_us());
      (void)estimator_get_snapshot(&fast_bundle.nav);
      (void)estimator_get_capability(&fast_nav_cap);
      consume_consistency(runtime_now_us());
      runtime_stats.nav_updates++; runtime_stats.last_navigation_us=fast_bundle.nav.header.timestamp_sample_us;
      if(runtime_data_lock(0)) {
#ifdef FLIGHT_LOGGER_ENABLE
        runtime_data.log_imu = sample;
#endif
        runtime_data.nav = fast_bundle.nav;
        runtime_data.nav_cap = fast_nav_cap;
        if(runtime_data.bundle_ready && fast_bundle_revision != runtime_data.bundle_revision) {
          /* Preserve the just-propagated state when copying the slower
           * decision/reference bundle; never extrapolate M3 at M6. */
          fast_bundle.guidance=runtime_data.bundle.guidance;
          fast_bundle.directive=runtime_data.bundle.directive; fast_bundle.envelope=runtime_data.bundle.envelope;
          fast_bundle.authority=runtime_data.bundle.authority; fast_bundle.permit=runtime_data.bundle.permit;
          fast_bundle.model=runtime_data.bundle.model;
          fast_bundle_revision=runtime_data.bundle_revision;
        }
        fast_bundle.actuator=runtime_data.actuator; fast_bundle.actuator_cap=runtime_data.actuator_cap;
        fast_bundle.receipt=runtime_data.receipt; runtime_data_unlock();
      }
      runtime_data_controller_input(&fast_bundle,&in,runtime_now_us());
      runtime_stats.control_status=controller_update(&in,&controller_output);
      if(runtime_stats.control_status) runtime_stats.control_rejected++; else runtime_stats.control_updates++;
      if(runtime_data_lock(0)) {
        runtime_data.control_cap=controller_output.capability;
        runtime_data.control_health=controller_output.health;
        if(!runtime_stats.control_status) {
          runtime_data.demand=controller_output.actuator_demand;runtime_data.have_demand=1;
          runtime_data.control_reference_id=fast_bundle.guidance.guidance_status.reference_id;
        }
        runtime_data_unlock();
      }
    }
  }
  {
    ContractHeader candidate; uint32_t next=0; int signal=0;
    Status result=ins_get_pending_origin(&candidate,&next);
    if(runtime_data_lock(0)) {
      if(!result) {
        signal=!result && (candidate.sequence!=runtime_data.origin_candidate.sequence ||
          candidate.timestamp_sample_us!=runtime_data.origin_candidate.timestamp_sample_us);
        runtime_data.origin_candidate=candidate; runtime_data.next_origin_id=next;
      } else if(runtime_data.next_origin_id &&
                !(now<runtime_data.origin_candidate.valid_until_us)) {
        /* F4: drop the retained candidate once its own header TTL expires. A
         * transient M3 NOT_READY (mapping epoch, policy refresh) must not
         * erase a candidate before the lower-priority planning task consumes
         * it; M4 re-validates valid_until/epoch/quality/uncertainty on every
         * authorization, so a retained candidate can never bypass a gate. */
        memset(&runtime_data.origin_candidate,0,sizeof(runtime_data.origin_candidate));
        runtime_data.next_origin_id=0;
      }
      runtime_data_unlock();
    }
    if(signal) (void)rt_sem_release(&runtime_data.plan_event);
  }
  sensor_calibration_tick(runtime_now_us());
  publish_sensor_health(runtime_now_us());
  publish_sensor_metrics(runtime_now_us());
}

static uint8_t task_sensor_stack[8192] __attribute__((aligned(8)));

static void task_sensor_entry(void *parameter)
{
    (void)parameter;
    while (runtime_running()) {
        (void)rt_sem_take(&runtime_data.imu_event,
                          rt_tick_from_millisecond(TASK_SENSOR_PERIOD_MS));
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
