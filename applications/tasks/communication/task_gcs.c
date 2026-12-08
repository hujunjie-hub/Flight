#include "task_comm.h"
#include "task_gcs_internal.h"
#include "runtime_internal.h"
#include "task_log_export.h"
#include "fms_contract/fms_contract.h"
#include "mavlink/mavlink_action.h"
#include "mavlink/mavlink_frame.h"
#include "mavlink/mavlink_position.h"
#include "mavlink/mavlink_rtcm.h"
#include "calibration/sensor_calibration_service.h"
#include "parameter_store.h"
#include "sample_acquisition/sensor_input.h"
#include "telemetry_link/telemetry_link.h"
#include <rtthread.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
  MAV_ACCEPTED = 0, MAV_TEMPORARILY_REJECTED = 1, MAV_DENIED = 2, MAV_UNSUPPORTED = 3,
  MAV_CMD_PREFLIGHT_CALIBRATION = 241, MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN = 246,
  MAV_CMD_USER_2 = 31011,
  MAV_CMD_SET_MESSAGE_INTERVAL = 511, MAV_CMD_REQUEST_MESSAGE = 512,
  MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES = 520,
  BENCH_POLICY_REASON = 19, EXTENDED_STATE_DEFAULT_US = 1000000
};
/* UINT16_MAX means "no PARAM_REQUEST_LIST received yet". */
static uint16_t next_parameter = UINT16_MAX;
static uint32_t extended_state_period_us = EXTENDED_STATE_DEFAULT_US;
static uint64_t reboot_at_us;
static uint64_t next_geographic, next_home;
#if defined(FLIGHT_NOR_LOG_ENABLE) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
static unsigned last_tuning_status;
static uint32_t last_tuning_revision;
#endif

void comm_gcs_reset(void)
{
  next_parameter = UINT16_MAX;
  extended_state_period_us = EXTENDED_STATE_DEFAULT_US;
  reboot_at_us = 0u;
  next_geographic = next_home = 0u;
#if defined(FLIGHT_NOR_LOG_ENABLE) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
  last_tuning_status = 0u;
  last_tuning_revision = 0u;
#endif
#ifdef FLIGHT_GCS_SIGNING_ENABLED
  comm_gcs_signed_reset();
#ifdef FLIGHT_LOGGER_ENABLE
  log_export_reset();
#endif
#endif
}

static uint16_t gcs_read_u16(const uint8_t *p)
{
  return (uint16_t)(p[0] | (uint16_t)p[1] << 8);
}

static bool targets_vehicle(const uint8_t *p)
{
  return (p[0] == 0 || p[0] == 1) && (p[1] == 0 || p[1] == 1);
}

static void gcs_status_text(uint8_t severity, const char *text)
{
  uint8_t p[51];
  size_t length = strlen(text);
  memset(p, 0, sizeof(p));
  p[0] = severity;
  if (length > 50u)
    length = 50u;
  memcpy(p + 1, text, length);
  telemetry_link_send(STATUSTEXT, 83, p, sizeof(p));
}

static void send_parameter_by_index(unsigned index)
{
  uint8_t p[25] = {0};
  const int ordinal = parameter_store_exposed_ordinal(index);
  if (index >= parameter_store_count() || ordinal < 0)
    return;
  wire_float(p, parameter_store_value(index));
  wire_u16(p + 4, (uint16_t)parameter_store_exposed_count());
  wire_u16(p + 6, (uint16_t)ordinal);
  memcpy(p + 8, parameter_store_name(index), 16);
  p[24] = 9; /* MAV_PARAM_TYPE_REAL32 */
  telemetry_link_send(PARAM_VALUE, 220, p, sizeof(p));
}

/* MAVLink parameter indexes address the exposed tuning list, not the internal
 * store that also carries calibration values. */
static void send_parameter(unsigned ordinal)
{
  const unsigned index = parameter_store_exposed_at(ordinal);
  if (index != UINT16_MAX)
    send_parameter_by_index(index);
}

static void send_named_parameter(const uint8_t name[16])
{
  const int index = parameter_store_find_exposed((const char *)name);
  if (index >= 0)
    send_parameter_by_index((unsigned)index);
}

static void send_extended_state(void)
{
  /* VTOL and landing state are undefined without target-board evidence. */
  const uint8_t payload[2] = {0, 0};
  telemetry_link_send(EXTENDED_SYS_STATE, 130, payload, sizeof(payload));
}

static bool maintenance_allowed(void)
{
  FmsStateSnapshot fms = {0};
  PreArmCheckResult prearm = {0};
#ifdef FLIGHT_HOST_SIL
  const bool maintenance_session = runtime_running();
#else
  const bool maintenance_session = runtime_bench_inhibit_active();
#endif
  return maintenance_session && runtime_get_fms(&fms, &prearm) == STATUS_OK &&
         runtime_data_header_is_current(&fms.header, runtime_now_us()) &&
         fms.arm_state == ARM_STATE_DISARMED;
}

static void handle_preflight_calibration(const uint8_t *p, uint8_t *ack)
{
  if (!maintenance_allowed()) {
    gcs_status_text(4, "Calibration needs bench policy and DISARMED");
    ack[2] = MAV_DENIED;
    wire_u32(ack + 4, 1u); /* MAV_RESULT_DENIED */
    return;
  }
  const uint8_t kind = mavlink_calibration_kind(p);
  if (kind == SENSOR_CAL_NONE) {
    gcs_status_text(4, "Flight: no calibration selected");
    ack[2] = MAV_DENIED;
    wire_u32(ack + 4, 1u);
    return;
  }
  char error[40];
  if (!sensor_calibration_start(kind, runtime_now_us(), error, sizeof(error))) {
    gcs_status_text(4, error);
    ack[2] = MAV_DENIED;
    wire_u32(ack + 4, 1u);
    return;
  }
  ack[2] = MAV_ACCEPTED;
  gcs_status_text(6, kind == SENSOR_CAL_ACCEL ? "ACCEL CAL started: capture 6 faces" :
                    kind == SENSOR_CAL_RC ? "RC CAL started: move the sticks" :
                    kind == SENSOR_CAL_MAG ? "MAG CAL started: rotate the vehicle" :
                    kind == SENSOR_CAL_GYRO ? "GYRO CAL started: keep still" :
                    kind == SENSOR_CAL_BARO ? "BARO CAL started" : "LEVEL CAL started");
}

static void handle_calibration_capture(const uint8_t *p, uint8_t *ack)
{
  if (!maintenance_allowed()) {
    gcs_status_text(4, "Calibration needs bench policy and DISARMED");
    ack[2] = MAV_DENIED;
    wire_u32(ack + 4, 1u);
    return;
  }
  const float face = wire_read_float(p);
  const float action = wire_read_float(p + 4);
  const uint64_t now = runtime_now_us();
  char error[48] = "Flight: invalid calibration action";
  bool accepted = false;
  if (action == 2.0f) {
    sensor_calibration_cancel(now);
    accepted = true;
  } else if (action == 3.0f) {
    accepted = sensor_calibration_finish_rc(now, error, sizeof(error));
  } else if (action == 5.0f) {
    static uint64_t last_bind_us;
    SensorCalibrationStatus status;
    sensor_calibration_get_status(&status);
    if (status.state == SENSOR_CAL_RUNNING) {
      snprintf(error, sizeof(error), "RC bind: stop calibration first");
    } else if (last_bind_us != 0u && now - last_bind_us < 3000000u) {
      snprintf(error, sizeof(error), "RC bind: retry in 3 seconds");
    } else if (telemetry_link_request_rc_bind()) {
      last_bind_us = now;
      accepted = true;
      gcs_status_text(6, "CRSF bind request sent");
    } else {
      snprintf(error, sizeof(error), "CRSF bind: UART write failed");
    }
  } else if (action == 4.0f) {
    accepted = sensor_calibration_copy_rc_trims(now, error, sizeof(error));
    if (accepted)
      gcs_status_text(6, "RC TRIM copied");
  } else if (action == 1.0f && face >= 0.0f && face < SENSOR_CAL_ACCEL_FACES &&
             face == (float)(uint8_t)face) {
    accepted = sensor_calibration_capture_accel_face((uint8_t)face, now, error, sizeof(error));
  }
  ack[2] = accepted ? MAV_ACCEPTED : MAV_DENIED;
  if (!accepted) {
    gcs_status_text(4, error);
    wire_u32(ack + 4, 1u);
  }
}

static void publish_calibration_status(void)
{
  static uint8_t last_state, last_kind, last_faces;
  static uint32_t last_started;
  static uint64_t last_publish;
  SensorCalibrationStatus status;
  const uint64_t now = runtime_now_us();
  sensor_calibration_get_status(&status);
  if (status.state == SENSOR_CAL_IDLE)
    return;
  const bool changed = status.state != last_state || status.kind != last_kind ||
                       status.face_mask != last_faces || status.started_us != last_started;
  if (!changed && (status.state != SENSOR_CAL_RUNNING || now - last_publish < 1000000u))
    return;
  char message[48];
  snprintf(message, sizeof(message), "FCAL %u %u %u %u", (unsigned)status.kind,
           (unsigned)status.state, (unsigned)status.face_mask,
           (unsigned)(status.progress_permille / 10u));
  gcs_status_text(6, message);
  if (status.state == SENSOR_CAL_DONE || status.state == SENSOR_CAL_FAILED)
    gcs_status_text(status.state == SENSOR_CAL_DONE ? 6 : 4, status.message);
  last_state = status.state;
  last_kind = status.kind;
  last_faces = status.face_mask;
  last_started = status.started_us;
  last_publish = now;
}

static void respond_to_command(uint8_t id, const uint8_t *p, uint8_t system, uint8_t component)
{
  const uint16_t command = gcs_read_u16(p + 28);
  const float message = wire_read_float(p);
  uint8_t ack[10] = {0};
  ack[2] = MAV_UNSUPPORTED;
  if (command == MAV_CMD_REQUEST_AUTOPILOT_CAPABILITIES ||
      (command == MAV_CMD_REQUEST_MESSAGE && message == AUTOPILOT_VERSION)) {
    uint8_t payload[60] = {0};
    /* MAVLINK2 and PARAM_ENCODE_C_CAST. All exposed parameters are floats. */
    wire_u64(payload, (UINT64_C(1) << 13) | (UINT64_C(1) << 17));
    telemetry_link_send(AUTOPILOT_VERSION, 178, payload, sizeof(payload));
    ack[2] = MAV_ACCEPTED;
  } else if (command == MAV_CMD_REQUEST_MESSAGE && message == EXTENDED_SYS_STATE) {
    send_extended_state();
    ack[2] = MAV_ACCEPTED;
  } else if (command == MAV_CMD_PREFLIGHT_CALIBRATION && id == COMMAND_LONG) {
    handle_preflight_calibration(p, ack);
  } else if (command == MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN && id == COMMAND_LONG) {
    if (message != 1.0f || !maintenance_allowed()) {
      gcs_status_text(4, "Reboot needs command 1, bench policy and DISARMED");
      ack[2] = MAV_DENIED;
      wire_u32(ack + 4, 1u);
    } else {
      ack[2] = MAV_ACCEPTED;
      gcs_status_text(6, "Flight: rebooting");
      reboot_at_us = runtime_now_us() + 500000u;
    }
  } else if (command == MAV_CMD_USER_2 && id == COMMAND_LONG) {
    handle_calibration_capture(p, ack);
  } else if (command == MAV_CMD_REQUEST_MESSAGE && message == FLIGHT_MAV_HOME_POSITION) {
    ack[2] = comm_gcs_publish_geographic(runtime_now_us(), true) ? MAV_ACCEPTED : MAV_TEMPORARILY_REJECTED;
  } else if (command == MAV_CMD_SET_MESSAGE_INTERVAL && message == EXTENDED_SYS_STATE) {
    const float interval = wire_read_float(p + 4);
    if (interval == -1.0f || interval == 0.0f ||
        (interval >= 200000.0f && interval <= EXTENDED_STATE_DEFAULT_US)) {
      extended_state_period_us = interval < 0.0f ? 0u :
          interval == 0.0f ? EXTENDED_STATE_DEFAULT_US : (uint32_t)interval;
      ack[2] = MAV_ACCEPTED;
    } else {
      ack[2] = MAV_DENIED;
      wire_u32(ack + 4, 1u); /* INVALID_ARGUMENT */
    }
  } else {
    MavlinkAction action;
    const MavlinkActionResult decoded = mavlink_action_decode(command, id == COMMAND_LONG, p, &action);
    if (decoded != MAVLINK_ACTION_UNKNOWN) {
      /* The unsigned radio cannot assign a trusted session to a flight request. */
      ack[2] = MAV_DENIED;
      wire_u32(ack + 4, decoded == MAVLINK_ACTION_VALID ? BENCH_POLICY_REASON : 1u);
    }
  }
  wire_u16(ack, command);
  ack[8] = system;
  ack[9] = component;
  telemetry_link_send(COMMAND_ACK, 143, ack, sizeof(ack));
}

void comm_gcs_receive(uint8_t id, const uint8_t *p, uint8_t system, uint8_t component,
                      uint32_t verified_session)
{
#ifdef FLIGHT_GCS_SIGNING_ENABLED
#ifdef FLIGHT_LOGGER_ENABLE
  if (log_export_receive(id, p, verified_session))
    return;
#endif
  if (comm_gcs_signed_receive(id, p, system, component, verified_session))
    return;
#else
  (void)verified_session;
#endif
#if defined(BSP_USING_FLIGHT_DRIVERS) && !defined(FLIGHT_SIM_LINK)
  if (id == MAVLINK_GPS_RTCM_DATA) {
    static MavlinkRtcm rtcm;
    /* Corrections on this unsigned radio are only available in bench policy. */
    if (maintenance_allowed())
      mavlink_rtcm_receive(&rtcm, p, (uint16_t)(system << 8 | component), runtime_now_us(),
                           sensor_gnss_queue_rtcm);
    return;
  }
#endif
  if (id == PARAM_REQUEST_LIST && targets_vehicle(p)) {
    next_parameter = 0;
  } else if (id == PARAM_REQUEST_READ && targets_vehicle(p + 2)) {
    const uint16_t index = gcs_read_u16(p);
    if (index < parameter_store_exposed_count())
      send_parameter(index);
    else if (index == UINT16_MAX)
      send_named_parameter(p + 4);
  } else if (id == PARAM_SET && p[4] == 1 && targets_vehicle(p + 4)) {
    const float value = wire_read_float(p);
    const int index = parameter_store_find_exposed((const char *)(p + 6));
    if (index < 0) {
      gcs_status_text(4, "Flight: unknown parameter");
      return;
    }
    if (p[22] != 9 || !isfinite(value)) {
      gcs_status_text(4, "Flight: parameter type must be REAL32");
    } else if (!maintenance_allowed()
#ifdef FLIGHT_GCS_SIGNING_ENABLED
               || !verified_session || p[5] != 1u
#endif
               || !runtime_set_tuning_parameter((unsigned)index, value)) {
      gcs_status_text(4, "Flight: parameter rejected (range or state)");
    }
    /* QGC only commits a value after seeing the echoed PARAM_VALUE. */
    send_parameter_by_index((unsigned)index);
  } else if (id == MISSION_REQUEST_LIST && targets_vehicle(p)) {
    const uint8_t reply[5] = {0, 0, system, component, p[2]};
    telemetry_link_send(MISSION_COUNT, 221, reply, sizeof(reply));
  } else if ((id == MISSION_COUNT && p[2] == 1 && targets_vehicle(p + 2)) ||
             (id == MISSION_CLEAR_ALL && p[0] == 1 && targets_vehicle(p))) {
    const uint8_t reply[4] = {system, component, 14, p[id == MISSION_COUNT ? 4 : 2]};
    telemetry_link_send(MISSION_ACK, 153, reply, sizeof(reply)); /* MAV_MISSION_DENIED */
  } else if ((id == COMMAND_LONG || id == COMMAND_INT) && p[30] == 1 &&
             targets_vehicle(p + 30)) {
    respond_to_command(id, p, system, component);
  }
}

static void send_pending_parameter(void)
{
  if (next_parameter < parameter_store_exposed_count() && telemetry_link_tx_idle())
    send_parameter(next_parameter++);
}

void comm_gcs_publish(uint64_t now) {
  static uint64_t last_telemetry, last_heartbeat, next_navigation, last_extended_state;
#ifdef FLIGHT_GCS_SIGNING_ENABLED
  comm_gcs_signed_poll(now);
#endif
#ifndef FLIGHT_HOST_TEST
  if (reboot_at_us && now >= reboot_at_us) {
    reboot_at_us = 0;
    if (maintenance_allowed())
      rt_hw_cpu_reset();
    else
      gcs_status_text(4, "Flight: reboot cancelled by maintenance policy");
  }
#endif
  send_pending_parameter();
  publish_calibration_status();
  if (!next_navigation) next_navigation = now + 50000u;
  if (!last_heartbeat || now - last_heartbeat >= 1000000u) {
    comm_gcs_publish_standard_status(now);
    last_heartbeat = now;
  }
  if (now >= next_navigation && telemetry_link_tx_idle()) {
    comm_gcs_publish_standard_navigation(now);
    next_navigation = now + 100000u;
  }
  if (extended_state_period_us && now - last_extended_state >= extended_state_period_us &&
      telemetry_link_tx_idle()) {
    send_extended_state();
    last_extended_state = now;
  }
#ifndef FLIGHT_SIM_LINK
  static uint64_t next_gps;
  if (!next_gps) next_gps = now + 250000u;
  if (now >= next_gps && telemetry_link_tx_idle()) {
    comm_gcs_publish_raw_gps(now);
    next_gps = now + 500000u;
  }
#endif
  comm_gcs_publish_event_telemetry();
  if(now-last_telemetry>=100000) { comm_gcs_publish_flight_status(now); last_telemetry=now; }
  if (now >= next_geographic && telemetry_link_tx_idle()) {
    next_geographic = now + 200000u;
    if (now >= next_home && comm_gcs_publish_geographic(now, true))
      next_home = now + 1000000u;
    else
      (void)comm_gcs_publish_geographic(now, false);
  }
#if defined(FLIGHT_NOR_LOG_ENABLE) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
  uint32_t tuning_revision;
  const unsigned tuning_status = runtime_tuning_storage_status(&tuning_revision);
  if ((tuning_status != last_tuning_status || tuning_revision != last_tuning_revision) &&
      telemetry_link_tx_idle()) {
    last_tuning_status = tuning_status;
    last_tuning_revision = tuning_revision;
    if (tuning_status == 1u)
      gcs_status_text(6, "Flight: controller tuning pending NOR save");
    else if (tuning_status == 2u)
      gcs_status_text(6, "Flight: controller tuning saved to NOR");
    else if (tuning_status == 3u)
      gcs_status_text(4, "Flight: controller tuning NOR save failed");
  }
#endif
#if defined(FLIGHT_GCS_SIGNING_ENABLED) && defined(FLIGHT_LOGGER_ENABLE)
  log_export_publish();
#endif
}
