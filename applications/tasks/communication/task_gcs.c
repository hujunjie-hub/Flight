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
  BENCH_POLICY_REASON = 19, EXTENDED_STATE_DEFAULT_US = 1000000,
  GCS_SYS_STATUS = 1, GCS_PROTOCOL_VERSION = 300, GCS_AVAILABLE_MODES = 435, GCS_CURRENT_MODE = 436,
  MODE_NOT_USER_SELECTABLE = 2, MODE_AUTO = 4,
  STANDARD_POSITION = 1, STANDARD_ALTITUDE = 4, STANDARD_RETURN = 5,
  STANDARD_MISSION = 6, STANDARD_LAND = 7
};
/* Mode discovery is informational. Switching modes still belongs to FMS
 * through RC input or the existing authenticated operations. */
static const struct {
  uint8_t standard;
  uint8_t properties;
  const char *name;
} gcs_modes[] = {
  [FLIGHT_MODE_NONE]            = {0, 0, "Standby"},
  [FLIGHT_MODE_MANUAL_RATE]     = {0, 0, "Rate"},
  [FLIGHT_MODE_MANUAL_ATTITUDE] = {0, 0, "Attitude"},
  [FLIGHT_MODE_ALT_HOLD]       = {STANDARD_ALTITUDE, 0, ""},
  [FLIGHT_MODE_POS_HOLD]       = {STANDARD_POSITION, 0, ""},
  [FLIGHT_MODE_AUTO_MISSION]   = {STANDARD_MISSION, MODE_AUTO, ""},
  [FLIGHT_MODE_AUTO_RETURN]    = {STANDARD_RETURN, MODE_AUTO, ""},
  [FLIGHT_MODE_AUTO_LAND]      = {STANDARD_LAND, MODE_AUTO, ""},
  [FLIGHT_MODE_EMERGENCY_LAND] = {0, MODE_AUTO, "Emergency Land"}
};
enum { GCS_MODE_COUNT = sizeof(gcs_modes) / sizeof(gcs_modes[0]) };
CONTRACT_STATIC_ASSERT(GCS_MODE_COUNT <= 16, "pending mode mask width");
static uint16_t pending_modes;
/* UINT16_MAX means "no PARAM_REQUEST_LIST received yet". */
static uint16_t next_parameter = UINT16_MAX;
static uint32_t extended_state_period_us = EXTENDED_STATE_DEFAULT_US;
static uint64_t reboot_at_us;
static struct {
  uint64_t last_telemetry, last_heartbeat, last_extended_state;
  uint64_t next_navigation, next_geographic, next_home, next_mag;
#ifndef FLIGHT_SIM_LINK
  uint64_t next_gps;
#endif
} publication;
static struct {
  uint64_t last_publish;
  uint32_t started;
  uint8_t state, kind, faces;
} calibration_report;
#if defined(BSP_USING_FLIGHT_DRIVERS) && !defined(FLIGHT_SIM_LINK)
static MavlinkRtcm rtcm;
#endif
#if defined(FLIGHT_NOR_LOG_ENABLE) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
static unsigned last_tuning_status;
static uint32_t last_tuning_revision;
#endif

void comm_gcs_reset(void)
{
  next_parameter = UINT16_MAX;
  pending_modes = 0u;
  extended_state_period_us = EXTENDED_STATE_DEFAULT_US;
  reboot_at_us = 0u;
  memset(&publication, 0, sizeof(publication));
  memset(&calibration_report, 0, sizeof(calibration_report));
  comm_gcs_reset_telemetry();
#if defined(BSP_USING_FLIGHT_DRIVERS) && !defined(FLIGHT_SIM_LINK)
  memset(&rtcm, 0, sizeof(rtcm));
#endif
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
  LandedStateSnapshot landed = {0};
  if (runtime_data_lock(0)) {
    landed = runtime_data.landed;
    runtime_data_unlock();
  }
  const uint8_t state = landed.state <= LANDED_STATE_LANDING &&
      runtime_data_header_is_current(&landed.header, runtime_now_us())
      ? (uint8_t)landed.state : LANDED_STATE_UNKNOWN;
  const uint8_t payload[2] = {0, state};
  telemetry_link_send(EXTENDED_SYS_STATE, 130, payload, sizeof(payload));
}

static void send_protocol_version(void)
{
  uint8_t payload[22] = {0};
  wire_u16(payload, 200u);       /* Downlink is always MAVLink 2. */
  wire_u16(payload + 2, 200u);   /* Full bidirectional feature set requires MAVLink 2. */
  wire_u16(payload + 4, 200u);
  telemetry_link_send(GCS_PROTOCOL_VERSION, 217, payload, sizeof(payload));
}

bool comm_gcs_publish_current_mode(uint8_t flight_mode)
{
  if (flight_mode >= GCS_MODE_COUNT)
    return false;
  uint8_t payload[9] = {0};
  wire_u32(payload, flight_mode);
  /* Intended mode is unknown. Flight reports the actual FMS mode only. */
  payload[8] = gcs_modes[flight_mode].standard;
  telemetry_link_send(GCS_CURRENT_MODE, 193, payload, sizeof(payload));
  return true;
}

static bool send_requested_current_mode(void)
{
  if (!runtime_data_lock(0))
    return false;
  const ContractHeader header = runtime_data.fms.header;
  const uint8_t mode = runtime_data.fms.flight_mode;
  runtime_data_unlock();
  return runtime_data_header_is_current(&header, runtime_now_us()) &&
         comm_gcs_publish_current_mode(mode);
}

static bool queue_available_modes(float index)
{
  if (!isfinite(index) || index < 0.0f || index > GCS_MODE_COUNT ||
      index != (float)(unsigned)index)
    return false;
  pending_modes |= index == 0.0f ? (1u << GCS_MODE_COUNT) - 1u :
      1u << ((unsigned)index - 1u);
  return true;
}

static void send_pending_mode(void)
{
  if (!pending_modes || !telemetry_link_tx_idle())
    return;
  unsigned mode = 0u;
  while (!(pending_modes & (1u << mode)))
    ++mode;
  uint8_t payload[46] = {0};
  wire_u32(payload, mode);
  wire_u32(payload + 4, MODE_NOT_USER_SELECTABLE | gcs_modes[mode].properties);
  payload[8] = GCS_MODE_COUNT;
  payload[9] = (uint8_t)(mode + 1u);
  payload[10] = gcs_modes[mode].standard;
  memcpy(payload + 11, gcs_modes[mode].name, strlen(gcs_modes[mode].name));
  telemetry_link_send(GCS_AVAILABLE_MODES, 134, payload, sizeof(payload));
  pending_modes &= (uint16_t)~(1u << mode);
}

static bool maintenance_allowed(void)
{
  FmsStateSnapshot fms = {0};
  PreArmCheckResult prearm = {0};
  const bool maintenance_session = runtime_bench_inhibit_active();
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
  SensorCalibrationStatus status;
  const uint64_t now = runtime_now_us();
  sensor_calibration_get_status(&status);
  if (status.state == SENSOR_CAL_IDLE)
    return;
  const bool changed = status.state != calibration_report.state || status.kind != calibration_report.kind ||
                       status.face_mask != calibration_report.faces || status.started_us != calibration_report.started;
  if (!changed && (status.state != SENSOR_CAL_RUNNING || now - calibration_report.last_publish < 1000000u))
    return;
  char message[48];
  snprintf(message, sizeof(message), "FCAL %u %u %u %u", (unsigned)status.kind,
           (unsigned)status.state, (unsigned)status.face_mask,
           (unsigned)(status.progress_permille / 10u));
  gcs_status_text(6, message);
  if (status.state == SENSOR_CAL_DONE || status.state == SENSOR_CAL_FAILED)
    gcs_status_text(status.state == SENSOR_CAL_DONE ? 6 : 4, status.message);
  calibration_report.state = status.state;
  calibration_report.kind = status.kind;
  calibration_report.faces = status.face_mask;
  calibration_report.started = status.started_us;
  calibration_report.last_publish = now;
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
    uint64_t capabilities = (UINT64_C(1) << 13) | (UINT64_C(1) << 17);
#ifdef FLIGHT_GCS_SIGNING_ENABLED
    /* MISSION_INT, MISSION_FENCE and MISSION_RALLY. */
    capabilities |= (UINT64_C(1) << 2) | (UINT64_C(1) << 14) | (UINT64_C(1) << 15);
#endif
    wire_u64(payload, capabilities);
    telemetry_link_send(AUTOPILOT_VERSION, 178, payload, sizeof(payload));
    ack[2] = MAV_ACCEPTED;
  } else if (command == MAV_CMD_REQUEST_MESSAGE && message == EXTENDED_SYS_STATE) {
    send_extended_state();
    ack[2] = MAV_ACCEPTED;
  } else if (command == MAV_CMD_REQUEST_MESSAGE && message == GCS_SYS_STATUS) {
    comm_gcs_publish_standard_status(runtime_now_us(), false);
    ack[2] = MAV_ACCEPTED;
  } else if (command == MAV_CMD_REQUEST_MESSAGE && message == GCS_PROTOCOL_VERSION) {
    send_protocol_version();
    ack[2] = MAV_ACCEPTED;
  } else if (command == MAV_CMD_REQUEST_MESSAGE && message == GCS_CURRENT_MODE) {
    ack[2] = send_requested_current_mode() ? MAV_ACCEPTED : MAV_TEMPORARILY_REJECTED;
  } else if (command == MAV_CMD_REQUEST_MESSAGE && message == GCS_AVAILABLE_MODES) {
    ack[2] = queue_available_modes(wire_read_float(p + 4)) ? MAV_ACCEPTED : MAV_DENIED;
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
    ack[2] = comm_gcs_publish_geographic(true) ? MAV_ACCEPTED : MAV_TEMPORARILY_REJECTED;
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
  if (!now)
    return;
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
  if (!publication.next_navigation) publication.next_navigation = now + 50000u;
  if (!publication.last_heartbeat || now - publication.last_heartbeat >= 1000000u) {
    comm_gcs_publish_standard_status(now, true);
    publication.last_heartbeat = now;
  }
  if (now >= publication.next_geographic && telemetry_link_tx_idle()) {
    publication.next_geographic = now + 200000u;
    (void)comm_gcs_publish_geographic(false);
  }
  if (now >= publication.next_home && telemetry_link_tx_idle()) {
    publication.next_home = now + (comm_gcs_publish_geographic(true) ? 1000000u : 200000u);
  }
  if (now >= publication.next_navigation && telemetry_link_tx_idle()) {
    comm_gcs_publish_standard_navigation(now);
    publication.next_navigation = now + 100000u;
  }
#ifdef FLIGHT_GCS_SIGNING_ENABLED
  comm_gcs_signed_publish_mission(now);
#endif
  if (extended_state_period_us && now - publication.last_extended_state >= extended_state_period_us &&
      telemetry_link_tx_idle()) {
    send_extended_state();
    publication.last_extended_state = now;
  }
#ifndef FLIGHT_SIM_LINK
  if (!publication.next_gps) publication.next_gps = now + 250000u;
  if (now >= publication.next_gps && telemetry_link_tx_idle()) {
    comm_gcs_publish_raw_gps(now);
    publication.next_gps = now + 500000u;
  }
#endif
  if (now - publication.last_telemetry >= 100000u && telemetry_link_tx_idle()) {
    comm_gcs_publish_flight_status(now);
    publication.last_telemetry = now;
  }
  send_pending_mode();
  send_pending_parameter();
  publish_calibration_status();
  comm_gcs_publish_event_telemetry();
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
  if (now >= publication.next_mag && telemetry_link_tx_idle())
    publication.next_mag = now + (comm_gcs_publish_magnetometer() ? 200000u : 12000u);
}
