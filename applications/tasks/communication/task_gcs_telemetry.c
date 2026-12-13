/*
 * GCS telemetry publication.
 *
 * This module owns outbound FCU/MAVLink status serialization. Command parsing,
 * parameter transfer state and calibration command handling remain in
 * task_gcs.c; this file consumes runtime snapshots and publishes read-only
 * telemetry.
 */
#include "task_comm.h"
#include "task_gcs_internal.h"
#include "logger/task_logger.h"
#include "runtime_internal.h"
#include "systime.h"
#include "fms_contract/fms_contract.h"
#include "mavlink/mavlink_frame.h"
#include "mavlink/mavlink_position.h"
#include "sample_acquisition/sensor_input.h"
#include "telemetry_link/telemetry_link.h"

#include <math.h>
#include <string.h>

/* Enforce the released ABI unless a simulation build explicitly opts out. */
#ifdef FLIGHT_SKIP_ABI_LOCK
#if !defined(FLIGHT_SIM_LINK)
#error "FLIGHT_SKIP_ABI_LOCK is only supported in simulation builds"
#endif
#define FLIGHT_TELEMETRY_ABI_LOCK 0
#else
#define FLIGHT_TELEMETRY_ABI_LOCK 1
#include "product_contract/abi_lock.h"

CONTRACT_STATIC_ASSERT(ABI_LOCK_SCHEMA_MAJOR == CONTRACT_SCHEMA_MAJOR, "telemetry ABI schema major");
CONTRACT_STATIC_ASSERT(ABI_LOCK_SCHEMA_MINOR == CONTRACT_SCHEMA_MINOR, "telemetry ABI schema minor");
CONTRACT_STATIC_ASSERT(ABI_LOCK_PORT_API_REVISION == PORT_API_REVISION, "telemetry ABI Port revision");
CONTRACT_STATIC_ASSERT(ABI_LOCK_PRODUCT_CONTRACT_REVISION == PRODUCT_CONTRACT_REVISION,
                       "telemetry ABI Product revision");
#endif

static unsigned diagnostic_slot, next_prearm_check;
static uint32_t previously_blocked;

void comm_gcs_reset_telemetry(void)
{
  diagnostic_slot = 0u;
  next_prearm_check = 0u;
  previously_blocked = 0u;
}

static void fill_telemetry_header(uint8_t *p,uint64_t now,uint64_t boot) {
  memset(p,0,128); wire_u64(p,now); wire_u64(p+8,boot); wire_u32(p+16,PRODUCT_PROFILE_ID);
}
/* One extra diagnostic per status period bounds UART load and queue burst.
 * Unknown hardware metrics keep their validity bits clear. */
static void publish_rotating_diagnostic(uint64_t now, uint64_t boot, const RuntimeStats *stats) {
  const unsigned slot = diagnostic_slot;
  uint8_t p[128];
  fill_telemetry_header(p, now, boot);
  if(slot<4) {
    RuntimeSensorHealth h;
    if(!runtime_get_sensor_health(slot,&h)) {
      wire_u32(p+FCU_SENSOR_HEALTH_SENSOR_INSTANCE_ID,h.sensor_instance_id);
      wire_u32(p+FCU_SENSOR_HEALTH_POLICY_EPOCH,h.policy_epoch);
      wire_u32(p+FCU_SENSOR_HEALTH_REASON_CODE,h.reason_code);
      wire_u32(p+FCU_SENSOR_HEALTH_GAP_COUNT,h.gap_count);
      wire_u32(p+FCU_SENSOR_HEALTH_REJECT_COUNT,h.reject_count);
      wire_u16(p+FCU_SENSOR_HEALTH_HEALTH_STATE,h.health_state);
      /* action remains NONE: this message grants no command or authority. */
      telemetry_link_send(FCU_SENSOR_HEALTH_ID,FCU_SENSOR_HEALTH_CRC,p,FCU_SENSOR_HEALTH_LEN);
    }
  } else if (slot == 4) {
    ControlCapability cap = {0};
    ControlHealth health = {0};
    ActuatorDemand demand = {0};
    uint32_t reference = 0u;
    const bool have_control =
        runtime_get_control(&cap, &health, &demand, &reference) == STATUS_OK &&
        runtime_data_header_is_current(&cap.header, now);
    if (have_control) {
      wire_u32(p + FCU_CONTROL_STATUS_CONTROL_SEQUENCE, demand.control_sequence);
      wire_u32(p + FCU_CONTROL_STATUS_REFERENCE_ID, reference);
      wire_u32(p + FCU_CONTROL_STATUS_REFERENCE_EPOCH, demand.reference_epoch);
      if (now < cap.header.valid_until_us) {
        wire_u32(p + FCU_CONTROL_STATUS_CONTROLLABLE_DOF_MASK, cap.controllable_dof_mask);
        wire_u32(p + FCU_CONTROL_STATUS_DEGRADED_DOF_MASK, cap.degraded_dof_mask);
      }
      wire_u32(p + FCU_CONTROL_STATUS_REASON_CODE, cap.reason_code);
      wire_u16(p + FCU_CONTROL_STATUS_SOLVER_STATUS, (uint16_t)health.solver_status);
    } else {
      wire_u32(p + FCU_CONTROL_STATUS_REASON_CODE, (uint32_t)-stats->control_status);
    }
    telemetry_link_send(FCU_CONTROL_STATUS_ID, FCU_CONTROL_STATUS_CRC, p,
                        FCU_CONTROL_STATUS_LEN);
  } else if(slot==5) {
    comm_rc_publish_status(p);
  } else if(slot<8) {
    const bool rc_instance = slot==6;
    wire_u32(p+FCU_LINK_STATUS_LINK_INSTANCE_ID,rc_instance ? 1 : 2);
    wire_u16(p+FCU_LINK_STATUS_LINK_KIND,rc_instance ? LINK_KIND_RC : LINK_KIND_GCS);
    wire_u16(p+FCU_LINK_STATUS_LINK_STATE,LINK_STATE_UNKNOWN);
    wire_u32(p+FCU_LINK_STATUS_AGE_US,UINT32_MAX);
    wire_u32(p+FCU_LINK_STATUS_REASON_CODE,rc_instance ? 19 : 15);
    if(rc_instance) {
      /* Only the fields the RC owner actually measured are marked valid in
       * validity_mask (link quality, RSSI and packet loss from CRSF link
       * statistics). The native RC link snapshot only exists on hardware
       * builds; host test builds keep the UNKNOWN state instead of inventing
       * link evidence. */
      uint32_t validity = 0u;
#ifdef FLIGHT_NATIVE_RC_INPUT
      const CommunicationLinkStatus *link = &runtime_data.rc_link;
      if(runtime_data_header_is_current(&link->header,now)) {
        wire_u16(p+FCU_LINK_STATUS_LINK_STATE,link->link_state);
        if(link->last_valid_frame_us != 0u && now >= link->last_valid_frame_us)
          wire_u32(p+FCU_LINK_STATUS_AGE_US,
                   (uint32_t)fmin((double)UINT32_MAX,
                                  (double)(now - link->last_valid_frame_us)));
        if((link->header.validity_flags & VALIDITY_LQ_VALID) != 0u &&
           link->link_quality_permille <= 1000u) {
          wire_u16(p+FCU_LINK_STATUS_LINK_QUALITY_PERMILLE,link->link_quality_permille);
          validity |= VALIDITY_LQ_VALID;
        }
        if((link->header.validity_flags & VALIDITY_RSSI_VALID) != 0u) {
          wire_u16(p+FCU_LINK_STATUS_RSSI_DBM,(uint16_t)(int16_t)link->rssi_dbm);
          validity |= VALIDITY_RSSI_VALID;
        }
        if((link->header.validity_flags & VALIDITY_LOSS_VALID) != 0u) {
          wire_u32(p+FCU_LINK_STATUS_PACKET_LOSS_PPM,link->packet_loss_ppm);
          validity |= VALIDITY_LOSS_VALID;
        }
      }
#endif
      wire_u32(p+FCU_LINK_STATUS_VALIDITY_MASK,validity);
    }
    telemetry_link_send(FCU_LINK_STATUS_ID,FCU_LINK_STATUS_CRC,p,FCU_LINK_STATUS_LEN);
  } else if(slot==8) {
    /* Runtime resources measured where the data exists: the stack headroom of
     * this communication thread and the free system heap. WCET and CPU load
     * are not instrumented, so their validity bits stay clear instead of
     * publishing zeros as if they were measurements.
     * validity bits: 0 task id, 1 wcet, 2 stack free, 3 deadline misses,
     *                4 heap free. */
    uint32_t validity = 0u;
    wire_u32(p+FCU_RESOURCE_STATUS_DEADLINE_MISS_COUNT,stats->deadline_misses);
    validity |= 1u << 3;
#ifndef FLIGHT_HOST_SIL
    /* The host SIL runs on the PC scheduler: its thread stubs have no stack
     * accounting and the process heap is not the flight heap, so nothing is
     * published there. */
    {
      rt_thread_t self = rt_thread_self();
      uint8_t marker;
      const uintptr_t stack_top = (uintptr_t)&marker;
      const uintptr_t stack_base = self ? (uintptr_t)self->stack_addr : 0u;
      if(self && stack_top > stack_base && stack_top - stack_base <= self->stack_size) {
        wire_u32(p+FCU_RESOURCE_STATUS_STACK_FREE_BYTES,(uint32_t)(stack_top - stack_base));
        validity |= 1u << 2;
      }
    }
    {
      rt_size_t total = 0u, used = 0u, max_used = 0u;
      rt_memory_info(&total,&used,&max_used);
      if(total > used) {
        wire_u32(p+FCU_RESOURCE_STATUS_AXI_FREE_BYTES,(uint32_t)(total - used));
        validity |= 1u << 4;
      }
    }
#endif
    wire_u32(p+FCU_RESOURCE_STATUS_VALIDITY_MASK,validity);
    telemetry_link_send(FCU_RESOURCE_STATUS_ID,FCU_RESOURCE_STATUS_CRC,p,FCU_RESOURCE_STATUS_LEN);
  } else if(slot==9) {
    wire_u32(p+FCU_STORAGE_STATUS_CRITICAL_EVENT_DROPS,stats->critical_event_drops);
    wire_u32(p+FCU_STORAGE_STATUS_LOG_DROPS,stats->log_event_drops);
    wire_u32(p+FCU_STORAGE_STATUS_REASON_CODE,19);
#if defined(FLIGHT_NOR_LOG_ENABLE) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
    {
      /* Latest verified/queued local tuning revision, not an edit-state code. */
      uint32_t revision = 0u;
      (void)runtime_tuning_storage_status(&revision);
      wire_u32(p+FCU_STORAGE_STATUS_SETTINGS_GENERATION,revision);
    }
#endif
    /* Storage state is 1 ready / 2 degraded / 3 unavailable. The device state
     * comes from the logger's own recording and I/O-error counters. */
    wire_u16(p+FCU_STORAGE_STATUS_SD_STATE,
             (uint16_t)(stats->sd_recording ? (stats->sd_write_errors != 0u ? 2u : 1u) : 3u));
    wire_u16(p+FCU_STORAGE_STATUS_NOR_STATE,
             (uint16_t)(stats->nor_recording ? (stats->nor_io_errors != 0u ? 2u : 1u) : 3u));
    /* Bits 0/1 = SD/NOR state provided. Bit 2 = SD free space provided; the
     * logger measures it on the mounted card, absent cards stay unprovided.
     * The host tests have no SD filesystem, so bit 2 stays clear there. */
    uint32_t storage_validity = 3u;
#ifndef FLIGHT_HOST_SIL
    {
      const uint32_t free_kib = task_logger_free_kib();
      if(free_kib != UINT32_MAX) {
        wire_u32(p+FCU_STORAGE_STATUS_FREE_KIB,free_kib);
        storage_validity |= 4u;
      }
    }
#endif
    wire_u32(p+FCU_STORAGE_STATUS_VALIDITY_MASK,storage_validity);
    telemetry_link_send(FCU_STORAGE_STATUS_ID,FCU_STORAGE_STATUS_CRC,p,FCU_STORAGE_STATUS_LEN);
#if FLIGHT_TELEMETRY_ABI_LOCK
  } else {
    static const char hex[]=ABI_LOCK_ARM_HASH;
    unsigned i;
    wire_u32(p+FCU_BUILD_INFO_PRODUCT_REVISION,PRODUCT_CONTRACT_REVISION);
    wire_u32(p+FCU_BUILD_INFO_PORT_REVISION,PORT_API_REVISION);
    wire_u16(p+FCU_BUILD_INFO_SCHEMA_MAJOR,CONTRACT_SCHEMA_MAJOR);
    wire_u16(p+FCU_BUILD_INFO_SCHEMA_MINOR,CONTRACT_SCHEMA_MINOR);
    p[FCU_BUILD_INFO_DIGEST_KIND]=3; /* full canonical ARM ABI SHA256 */
    for(i=0;i<32;++i) {
      unsigned a=(unsigned)hex[2*i],b=(unsigned)hex[2*i+1];
      a=a>='a' ? a-'a'+10 : a-'0'; b=b>='a' ? b-'a'+10 : b-'0';
      p[FCU_BUILD_INFO_SHA256+i]=(uint8_t)((a<<4)|b);
    }
    telemetry_link_send(FCU_BUILD_INFO_ID,FCU_BUILD_INFO_CRC,p,FCU_BUILD_INFO_LEN);
#endif
  }
  diagnostic_slot=(slot+1)%(10u+FLIGHT_TELEMETRY_ABI_LOCK);
}
void comm_gcs_publish_event_telemetry(void) {
  RuntimeEvent e; uint8_t p[128];
  /* Leave capacity for the next status burst; retain RAM evidence while
   * UART DMA is busy instead of popping and silently losing it. */
  if(!telemetry_link_tx_idle() || runtime_take_event(&e)) return;
  fill_telemetry_header(p,e.time_us,e.boot_id);
  wire_u32(p+FCU_EVENT_EVENT_ID,e.event_id);
  wire_u32(p+FCU_EVENT_REASON_CODE,e.reason_code);
  wire_u32(p+FCU_EVENT_AUTHORITY_EPOCH,e.authority_epoch);
  wire_u32(p+FCU_EVENT_DIRECTIVE_EPOCH,e.directive_epoch);
  wire_u32(p+FCU_EVENT_PERMIT_EPOCH,e.permit_epoch);
  wire_u16(p+FCU_EVENT_SOURCE_ID,e.source_id);
  wire_u16(p+FCU_EVENT_REASON_NAMESPACE,e.reason_namespace);
  p[FCU_EVENT_SEVERITY]=e.severity;
  telemetry_link_send(FCU_EVENT_ID,FCU_EVENT_CRC,p,FCU_EVENT_LEN);
}
/* Derived sensor-quality metrics computed by the sensor owner. Publishing a
 * cleared validity bit is the truthful "not provided" state, never a zero. */
static void publish_fcu_sensor_metrics(uint64_t now, uint64_t boot) {
  RuntimeSensorMetrics metrics;
  uint8_t p[128];
  if (runtime_get_sensor_metrics(&metrics)) return;
  memset(p, 0, sizeof(p));
  fill_telemetry_header(p, now, boot);
  wire_u32(p + FCU_SENSOR_METRICS_VALIDITY_MASK, metrics.validity_mask);
  if (metrics.validity_mask & RUNTIME_METRIC_ATTITUDE_ERROR)
    wire_float(p + FCU_SENSOR_METRICS_IMU_ATTITUDE_ERROR_DEG, metrics.attitude_error_deg);
  if (metrics.validity_mask & RUNTIME_METRIC_GYRO_STABILITY)
    wire_float(p + FCU_SENSOR_METRICS_GYRO_BIAS_STABILITY_DPS, metrics.gyro_bias_stability_dps);
  if (metrics.validity_mask & RUNTIME_METRIC_MAG_INTERFERENCE)
    wire_float(p + FCU_SENSOR_METRICS_MAG_INTERFERENCE_GAUSS, metrics.mag_interference_gauss);
  if (metrics.validity_mask & RUNTIME_METRIC_BARO_DRIFT)
    wire_float(p + FCU_SENSOR_METRICS_BARO_DRIFT_M_PER_MIN, metrics.baro_drift_m_per_min);
  if (metrics.validity_mask & RUNTIME_METRIC_VIBRATION)
    wire_float(p + FCU_SENSOR_METRICS_VIBRATION_RMS_G, metrics.vibration_rms_g);
  /* The constellation fields remain zero with validity bit 4 clear. */
  telemetry_link_send(FCU_SENSOR_METRICS_ID, FCU_SENSOR_METRICS_CRC, p, FCU_SENSOR_METRICS_LEN);
}

/* Both publications run only in the communication owner. */
static PreArmCheckResult telemetry_prearm;

void comm_gcs_publish_flight_status(uint64_t now) {
  NavigationSnapshot nav = {0};
  NavigationCapability cap = {0};
  FmsStateSnapshot fms = {0};
  TimeServiceStatus time = {0};
  LocalTimebaseDisciplineStatus discipline = {0};
  RuntimeStats stats = {0};
  uint8_t p[128];
  ClockInstant clock;

  if (clock_read(&clock)) {
    return;
  }

  /* Never turn a failed snapshot read into a fresh-looking telemetry packet.
   * Each message is published only from a current snapshot owned by Runtime. */
  const bool have_nav =
      runtime_get_navigation(&nav, &cap) == STATUS_OK &&
      runtime_data_header_is_current(&nav.header, now);
  const bool have_fms =
      runtime_get_fms(&fms, &telemetry_prearm) == STATUS_OK &&
      runtime_data_header_is_current(&fms.header, now);
  runtime_get_stats(&stats);

  if (have_fms) {
    fill_telemetry_header(p, now, clock.boot_id);
    wire_u32(p + FCU_OPERATION_STATUS_AUTHORITY_EPOCH, fms.authority_epoch);
    wire_u32(p + FCU_OPERATION_STATUS_DIRECTIVE_EPOCH, fms.directive_epoch);
    wire_u32(p + FCU_OPERATION_STATUS_PERMIT_EPOCH, fms.permit_epoch);
    p[FCU_OPERATION_STATUS_ARM_STATE] = fms.arm_state;
    p[FCU_OPERATION_STATUS_FLIGHT_MODE] = fms.flight_mode;
    p[FCU_OPERATION_STATUS_AUTHORITY] = fms.authority;
    p[FCU_OPERATION_STATUS_FAILSAFE_LEVEL] = fms.failsafe_level;
    p[FCU_OPERATION_STATUS_MISSION_STATE] = fms.mission_state;
    telemetry_link_send(FCU_OPERATION_STATUS_ID, FCU_OPERATION_STATUS_CRC, p,
                        FCU_OPERATION_STATUS_LEN);

    if (runtime_data_header_is_current(&telemetry_prearm.header, now) &&
        (telemetry_prearm.state == PREARM_READY || telemetry_prearm.state == PREARM_REJECT)) {
      const uint32_t blocked = telemetry_prearm.failed_checks_mask;
      for (unsigned i = 0; i < PREARM_ID_COUNT; ++i) {
        const unsigned check = next_prearm_check;
        const uint32_t bit = UINT32_C(1) << check;
        next_prearm_check = (next_prearm_check + 1u) % PREARM_ID_COUNT;
        if (!((blocked | previously_blocked) & bit))
          continue;
        fill_telemetry_header(p, now, clock.boot_id);
        wire_u64(p + FCU_PREARM_STATUS_EVIDENCE_TIME_US, telemetry_prearm.checked_at_us);
        wire_u32(p + FCU_PREARM_STATUS_PROFILE_ID, PRODUCT_PROFILE_ID);
        wire_u32(p + FCU_PREARM_STATUS_CHECK_EPOCH, telemetry_prearm.check_epoch);
        wire_u16(p + FCU_PREARM_STATUS_CHECK_ID, (uint16_t)check);
        if (blocked & bit) {
          previously_blocked |= bit;
          if (!(blocked & (bit - 1u)))
            wire_u32(p + FCU_PREARM_STATUS_REASON_CODE, telemetry_prearm.primary_reason_code);
          p[FCU_PREARM_STATUS_CHECK_STATE] = PREARM_ITEM_FAIL;
        } else {
          previously_blocked &= ~bit;
          /* The summary only certifies that this check no longer blocks. */
          p[FCU_PREARM_STATUS_CHECK_STATE] = PREARM_ITEM_UNKNOWN;
        }
        telemetry_link_send(FCU_PREARM_STATUS_ID, FCU_PREARM_STATUS_CRC, p, FCU_PREARM_STATUS_LEN);
        break;
      }
    }
  }

  if (have_nav) {
    fill_telemetry_header(p, now, clock.boot_id);
    wire_u32(p + FCU_NAV_STATUS_STATE_EPOCH, nav.state_epoch);
    wire_u32(p + FCU_NAV_STATUS_ORIGIN_ID, nav.origin_id);
    wire_u32(p + FCU_NAV_STATUS_CAPABILITY_MASK,
             now < nav.header.valid_until_us ? cap.capability_mask : 0u);
    wire_float(p + FCU_NAV_STATUS_POSITION_STD_M, cap.horizontal_position_std_m);
    wire_float(p + FCU_NAV_STATUS_VELOCITY_STD_MPS, cap.velocity_std_mps);
    wire_float(p + FCU_NAV_STATUS_HEADING_STD_RAD, cap.heading_std_rad);
    wire_u32(p + FCU_NAV_STATUS_AGE_US,
             now >= nav.header.timestamp_sample_us
                 ? (uint32_t)fmin((double)UINT32_MAX,
                                  (double)(now - nav.header.timestamp_sample_us))
                 : UINT32_MAX);
    wire_u32(p + FCU_NAV_STATUS_REASON_CODE, (uint32_t)-stats.navigation_status);
    telemetry_link_send(FCU_NAV_STATUS_ID, FCU_NAV_STATUS_CRC, p,
                        FCU_NAV_STATUS_LEN);
  }

  if (runtime_data_lock(1)) {
    const ActuatorStatus actuator = runtime_data.actuator;
    const ActuatorCommitReceipt receipt = runtime_data.receipt;
    const ActuationPermit permit = runtime_data.control_plan.permit;
    const VehicleDirective *directive = &runtime_data.control_plan.directive;
    const uint16_t output_policy = directive->policy_id;
    const ContractHeader directive_header = directive->header;
    runtime_data_unlock();
    if (runtime_data_header_is_current(&actuator.header, now) &&
        runtime_data_header_is_current(&directive_header, now)) {
      fill_telemetry_header(p, now, clock.boot_id);
      wire_u32(p + FCU_ACTUATOR_STATUS_AVAILABLE_MASK, actuator.available_mask);
      wire_u16(p + FCU_ACTUATOR_STATUS_FEEDBACK_CAPABILITY, (uint16_t)actuator.feedback_valid_mask);
      wire_u16(p + FCU_ACTUATOR_STATUS_OUTPUT_POLICY_ID, output_policy);
      if (have_fms)
        wire_u32(p + FCU_ACTUATOR_STATUS_PERMIT_EPOCH, fms.permit_epoch);
      if (runtime_data_header_is_current(&receipt.header, now)) {
        wire_u32(p + FCU_ACTUATOR_STATUS_CONTROL_SEQUENCE, receipt.applied_control_sequence);
      }
      if (runtime_data_header_is_current(&permit.header, now))
        wire_u32(p + FCU_ACTUATOR_STATUS_REASON_CODE, permit.reason_code);
      telemetry_link_send(FCU_ACTUATOR_STATUS_ID, FCU_ACTUATOR_STATUS_CRC, p, FCU_ACTUATOR_STATUS_LEN);
    }
  }

  if (time_get_status(&time) == STATUS_OK &&
      time_get_local_discipline_status(&discipline) == STATUS_OK) {
    memset(p, 0, sizeof(p));
    wire_u64(p + FCU_TIME_STATUS_TIME_BOOT_US, now);
    wire_u64(p + FCU_TIME_STATUS_BOOT_ID, clock.boot_id);
    wire_u64(p + FCU_TIME_STATUS_UNIX_TIME_US,
             time.utc_valid ? time.utc_estimate_ns / 1000u : 0u);
    wire_u32(p + FCU_TIME_STATUS_PROFILE_ID, PRODUCT_PROFILE_ID);
    wire_u32(p + FCU_TIME_STATUS_TIME_EPOCH, time.time_epoch);
    wire_u32(p + FCU_TIME_STATUS_SOURCE_MAPPING_EPOCH, time.utc_mapping_epoch);
    wire_u32(p + FCU_TIME_STATUS_UTC_UNCERTAINTY_US,
             (uint32_t)fmin((double)UINT32_MAX, time.utc_uncertainty_ns / 1000.0));
    wire_u16(p + FCU_TIME_STATUS_TIME_QUALITY, time.state);
    wire_u16(p + FCU_TIME_STATUS_DISCIPLINE_STATE, discipline.discipline_state);
    p[FCU_TIME_STATUS_UTC_VALID] = time.utc_valid;
    telemetry_link_send(FCU_TIME_STATUS_ID, FCU_TIME_STATUS_CRC, p,
                        FCU_TIME_STATUS_LEN);
  }

  publish_rotating_diagnostic(now, clock.boot_id, &stats);
  publish_fcu_sensor_metrics(now, clock.boot_id);
}
void comm_gcs_publish_standard_navigation(uint64_t now)
{
  NavigationSnapshot nav = {0};
  ProductHomeTargetSnapshot home = {0};
  uint8_t p[32] = {0};
  const bool snapshot = runtime_running() && runtime_data_lock(1);
  if (snapshot) {
    nav = runtime_data.nav;
    home = runtime_data.control_plan.directive.payload.home;
    runtime_data_unlock();
  }
  const bool fresh = snapshot && runtime_data_header_is_current(&nav.header, now);
  uint8_t hud[20] = {0};
  wire_float(hud, NAN); /* no airspeed sensor */
  wire_float(hud + 4, fresh && (nav.core.valid_mask & NAV_VALID_HORIZONTAL_VELOCITY) ?
             hypotf(nav.core.velocity_ned_mps[0], nav.core.velocity_ned_mps[1]) : NAN);
  wire_float(hud + 8, NAN); /* no verified altitude above mean sea level from the estimator */
  wire_float(hud + 12, fresh && (nav.core.valid_mask & NAV_VALID_VERTICAL_VELOCITY) ?
             -nav.core.velocity_ned_mps[2] : NAN);
  telemetry_link_send(74, 20, hud, sizeof(hud)); /* VFR_HUD */

  const float local_altitude = fresh && (nav.core.valid_mask & NAV_VALID_VERTICAL_POSITION) ?
      -nav.core.position_ned_m[2] : NAN;
  const bool home_valid = home.validity == PRODUCT_HOME_VALID && now < home.home_expires_at_us &&
      home.origin_id == nav.origin_id && home.state_epoch == nav.state_epoch;
  uint8_t altitude[MAVLINK_ALTITUDE_LEN];
  wire_altitude(altitude, fresh ? nav.header.timestamp_sample_us : now, NAN, local_altitude,
                home_valid ? local_altitude + home.position_ned_m[2] : NAN);
  telemetry_link_send(MAVLINK_ALTITUDE_ID, MAVLINK_ALTITUDE_CRC, altitude, sizeof(altitude));
  if (!fresh)
    return;
  if (mavlink_attitude(p, &nav)) {
    telemetry_link_send(FLIGHT_MAV_ATTITUDE, FLIGHT_MAV_ATTITUDE_CRC, p, FLIGHT_MAV_ATTITUDE_LEN);
    for (unsigned i = 0; i < 4; ++i) wire_float(p + 4 + i * 4, nav.core.q_nb_wxyz[i]);
    for (unsigned i = 0; i < 3; ++i) {
      const float rate = nav.core.body_rate_frd_radps[i];
      wire_float(p + 20 + i * 4, (nav.core.valid_mask & NAV_VALID_BODY_RATE) &&
                 isfinite(rate) ? rate : NAN);
    }
    telemetry_link_send(31, 246, p, sizeof(p)); /* ATTITUDE_QUATERNION */
  }
  const uint32_t local_mask = NAV_VALID_HORIZONTAL_POSITION | NAV_VALID_VERTICAL_POSITION |
      NAV_VALID_HORIZONTAL_VELOCITY | NAV_VALID_VERTICAL_VELOCITY;
  if ((nav.core.valid_mask & local_mask) == local_mask) {
    wire_u32(p, (uint32_t)(nav.header.timestamp_sample_us / 1000u));
    for (unsigned i = 0; i < 3; ++i) {
      wire_float(p + 4 + i * 4, nav.core.position_ned_m[i]);
      wire_float(p + 16 + i * 4, nav.core.velocity_ned_mps[i]);
    }
    telemetry_link_send(32, 185, p, 28); /* LOCAL_POSITION_NED */
  }
}

bool comm_gcs_publish_magnetometer(void)
{
  enum {
    HIGHRES_IMU_ID = 105, HIGHRES_IMU_CRC = 93, HIGHRES_IMU_MIN_LEN = 62,
    HIGHRES_IMU_MAG_MASK = (1u << 6) | (1u << 7) | (1u << 8)
  };
  if (!runtime_running() || !runtime_data_lock(1))
    return false;
  const MagSample mag = runtime_data.latest_mag;
  runtime_data_unlock();

  const uint32_t required = MAG_Q_FIELD_VALID | MAG_Q_CALIBRATED;
  if (!runtime_data_header_is_current(&mag.header, runtime_now_us()) ||
      (mag.quality_flags & (required | MAG_Q_DISTURBANCE_SUSPECTED)) != required)
    return false;

  uint8_t payload[HIGHRES_IMU_MIN_LEN] = {0};
  wire_u64(payload, mag.header.timestamp_sample_us);
  for (unsigned axis = 0; axis < 3; ++axis) {
    if (!isfinite(mag.field_frd_ut[axis]))
      return false;
    wire_float(payload + 32 + axis * 4, mag.field_frd_ut[axis] * 0.01f);
  }
  /* Only body-frame magnetic axes are present (gauss). */
  wire_u16(payload + 60, HIGHRES_IMU_MAG_MASK);
  telemetry_link_send(HIGHRES_IMU_ID, HIGHRES_IMU_CRC, payload, sizeof(payload));
  return true;
}

bool comm_gcs_publish_geographic(bool home_message)
{
  NavigationSnapshot nav;
  NavigationOriginSnapshot origin;
  ProductHomeTargetSnapshot home;
  if (!runtime_running() || !runtime_data_lock(1))
    return false;
  nav = runtime_data.nav;
  origin = runtime_data.gcs_origin;
  home = runtime_data.control_plan.directive.payload.home;
  runtime_data_unlock();
  const uint64_t now = runtime_now_us();
  if (!runtime_data_header_is_current(&nav.header, now) ||
      !runtime_data_header_is_current(&origin.header, now))
    return false;

  double geoid = (origin.valid_mask & 4u) ? origin.geoid_separation_m : NAN;
#ifndef FLIGHT_SIM_LINK
  if (!(origin.valid_mask & 4u)) {
    GnssSample fix;
    double msl, north_scale, east_scale;
    if (sensor_gnss_latest(now, &fix, &msl) && fix.fix_type >= GNSS_FIX_SINGLE &&
        (fix.quality_flags & GNSS_Q_POSITION_VALID) &&
        mavlink_local_scale(&origin, &north_scale, &east_scale) &&
        hypot((fix.latitude_deg - origin.latitude_deg) * north_scale,
              remainder(fix.longitude_deg - origin.longitude_deg, 360.0) * east_scale)
                <= origin.local_radius_limit_m)
      geoid = fix.altitude_m - msl;
  }
#endif
  uint8_t payload[FLIGHT_MAV_HOME_POSITION_LEN];
  if (home_message) {
    if (!mavlink_home_position(payload, &nav, &origin, &home, now, geoid))
      return false;
    telemetry_link_send(FLIGHT_MAV_HOME_POSITION, FLIGHT_MAV_HOME_POSITION_CRC, payload,
                        FLIGHT_MAV_HOME_POSITION_LEN);
  } else {
    if (!mavlink_global_position(payload, &nav, &origin, &home, now, geoid))
      return false;
    telemetry_link_send(FLIGHT_MAV_GLOBAL_POSITION, FLIGHT_MAV_GLOBAL_POSITION_CRC, payload,
                        FLIGHT_MAV_GLOBAL_POSITION_LEN);
  }
  return true;
}

#ifndef FLIGHT_SIM_LINK
void comm_gcs_publish_raw_gps(uint64_t now)
{
  const uint8_t mav_fix[] = {1, 1, 3, 4, 5, 6};
  GnssSample fix;
  double msl;
  uint8_t p[34] = {0};
  wire_u64(p, now);
  memset(p + 20, 0xff, 8); /* DOP, ground speed and course unavailable. */
  p[28] = 0; /* receiver unavailable */
  p[29] = UINT8_MAX;
  const bool available = sensor_gnss_latest(now, &fix, &msl);
  if (available) {
    p[28] = 1; /* receiver reporting, no valid fix yet */
    p[29] = fix.satellite_count;
  }
  if (available && (fix.quality_flags & GNSS_Q_POSITION_VALID) &&
      isfinite(fix.latitude_deg) && fabs(fix.latitude_deg) <= 90.0 &&
      isfinite(fix.longitude_deg) && fabs(fix.longitude_deg) <= 180.0 &&
      fix.fix_type >= GNSS_FIX_SINGLE && fix.fix_type < sizeof(mav_fix) &&
      isfinite(msl) && fabs(msl) < 100000.0 && fabsf(fix.altitude_m) < 100000.0f) {
    wire_u64(p, fix.header.timestamp_sample_us);
    wire_u32(p + 8, (uint32_t)(int32_t)lround(fix.latitude_deg * 1e7));
    wire_u32(p + 12, (uint32_t)(int32_t)lround(fix.longitude_deg * 1e7));
    wire_u32(p + 16, (uint32_t)(int32_t)lround(msl * 1000.0));
    p[28] = mav_fix[fix.fix_type];
    p[29] = fix.satellite_count;
    wire_u32(p + 30, (uint32_t)(int32_t)lround(fix.altitude_m * 1000.0));
    if (fix.quality_flags & GNSS_Q_VELOCITY_VALID) {
      const float speed = hypotf(fix.velocity_ned_mps[0], fix.velocity_ned_mps[1]);
      if (isfinite(speed) && speed <= 655.34f)
        wire_u16(p + 24, (uint16_t)lroundf(100.0f * speed));
      if (isfinite(speed) && speed >= 0.5f) {
        float course = atan2f(fix.velocity_ned_mps[1], fix.velocity_ned_mps[0]) * (180.0f / 3.14159265359f);
        if (course < 0.0f) course += 360.0f;
        wire_u16(p + 26, (uint16_t)(lroundf(100.0f * course) % 36000L));
      }
    }
  }
  telemetry_link_send(24, 24, p, sizeof(p)); /* GPS_RAW_INT */
}
#endif

static void write_standard_sensor_status(uint8_t *payload, int prearm_ready, int rc_state)
{
  /* SYS_STATUS uses separate bits for gyro and accelerometer, which share
   * one integrity report in Flight's IMU owner. */
  static const uint32_t sensor_bits[] = {3u, 4u, 8u, 32u};
  const uint32_t prearm_bit = UINT32_C(1) << 28;
  uint32_t present = prearm_bit, enabled = prearm_bit;
  uint32_t healthy = prearm_ready ? prearm_bit : 0u;
  for (unsigned i = 0; i < sizeof(sensor_bits) / sizeof(sensor_bits[0]); ++i) {
    RuntimeSensorHealth status;
    if (runtime_get_sensor_health(i, &status) != STATUS_OK || !status.sensor_instance_id)
      continue;
    present |= sensor_bits[i];
    if (status.use_state == SENSOR_USE_REJECT)
      continue;
    enabled |= sensor_bits[i];
    if (status.health_state == 2u)
      healthy |= sensor_bits[i];
  }
  if (rc_state != 0) {
    const uint32_t receiver_bit = UINT32_C(1) << 16;
    present |= receiver_bit;
    enabled |= receiver_bit;
    if (rc_state == 1)
      healthy |= receiver_bit;
  }
  wire_u32(payload, present);
  wire_u32(payload + 4, enabled);
  wire_u32(payload + 8, healthy);
}

void comm_gcs_publish_standard_status(uint64_t now, bool periodic)
{
  FmsStateSnapshot fms = {0};
  uint8_t status[31] = {0};
  const bool have_fms = runtime_get_fms(&fms, &telemetry_prearm) == STATUS_OK &&
                        runtime_data_header_is_current(&fms.header, now);
  if (periodic) {
    uint8_t heartbeat[9] = {0,0,0,0,2,0,1,3,3}; /* CUSTOM_MODE_ENABLED */
    if (have_fms) {
      wire_u32(heartbeat, fms.flight_mode);
      if (fms.arm_state == ARM_STATE_ARMED || fms.arm_state == ARM_STATE_DISARMING) {
        heartbeat[6] |= 128; /* SAFETY_ARMED */
        heartbeat[7] = 4; /* ACTIVE */
      }
      if (fms.failsafe_level >= FAILSAFE_ACTION_REQUIRED) heartbeat[7] = 5; /* CRITICAL */
    }
    telemetry_link_send(0, 50, heartbeat, sizeof(heartbeat));
    if (have_fms)
      (void)comm_gcs_publish_current_mode(fms.flight_mode);
  }
  const bool ready = have_fms && runtime_data_header_is_current(&telemetry_prearm.header, now) &&
                     telemetry_prearm.state == PREARM_READY;
  write_standard_sensor_status(status, ready, comm_rc_status(now));
  uint16_t voltage_mv = UINT16_MAX;
  int16_t current_ca = -1;
#if defined(FLIGHT_INA228) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
  uint8_t energy = ENERGY_UNKNOWN;
  runtime_power_telemetry(&voltage_mv, &current_ca, &energy);
#endif
  wire_u16(status + 14, voltage_mv);
  wire_u16(status + 16, (uint16_t)current_ca);
  status[30] = UINT8_MAX; /* battery remaining unknown (-1) */
  telemetry_link_send(1, 124, status, sizeof(status));
#if defined(FLIGHT_INA228) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
  if (!periodic)
    return;
  uint8_t battery[41] = {0};
  memset(battery, 0xff, 8u); /* Consumed charge and energy are unknown. */
  wire_u16(battery + 8, INT16_MAX);
  memset(battery + 10, 0xff, 20u); /* Only the total pack voltage is measured. */
  wire_u16(battery + 10, voltage_mv);
  wire_u16(battery + 30, (uint16_t)current_ca);
  battery[33] = 1u; /* MAV_BATTERY_FUNCTION_ALL */
  battery[34] = 1u; /* MAV_BATTERY_TYPE_LIPO */
  battery[35] = UINT8_MAX;
  battery[40] = energy == ENERGY_NORMAL ? 1u : energy == ENERGY_LOW ? 2u :
                energy == ENERGY_CRITICAL ? 3u : 0u;
  telemetry_link_send(147, 154, battery, sizeof(battery));
#endif
}
