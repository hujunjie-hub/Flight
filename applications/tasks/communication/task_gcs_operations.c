#include "runtime_internal.h"
#include "task_gcs_internal.h"

#ifdef FLIGHT_GCS_SIGNING_ENABLED
#include "fms_contract/fms_contract.h"
#include "mavlink/mavlink_action.h"
#include "mavlink/mavlink_frame.h"
#include "messages/message_ids.h"
#include "telemetry_link/telemetry_link.h"
#include <math.h>
#include <string.h>

enum {
    MAV_RESULT_ACCEPTED = 0, MAV_RESULT_BUSY = 1, MAV_RESULT_DENIED = 2, MAV_RESULT_FAILED = 4,
    MISSION_ACCEPTED = 0, MISSION_ERROR = 1, MISSION_FRAME = 2, MISSION_UNSUPPORTED = 3,
    MISSION_NO_SPACE = 4, MISSION_INVALID = 5, MISSION_DENIED = 14,
    MISSION_WAYPOINT = 16, MISSION_START = 300, MISSION_WAYPOINT_AVOIDANCE = 31000,
    ITEM_LENGTH = 38, UPLOAD_RETRY_US = 700000,
    UPLOAD_TIMEOUT_US = 5000000, REQUEST_TTL_US = 500000, ACK_TIMEOUT_US = 1500000,
};

typedef struct { uint32_t session; uint8_t system, component; } GroundPeer;

static struct {
    GroundPeer peer;
    NavigationOriginSnapshot origin;
    float reference_down;
    uint64_t expires_at, retry_at;
    uint8_t items[PRODUCT_MAX_MISSION_WAYPOINTS][ITEM_LENGTH];
    MissionUploadCandidate candidate;
    uint16_t next;
} upload;

static struct {
    GroundPeer peer;
    uint32_t request;
    uint16_t command;
    uint64_t expires_at;
    bool mission;
    bool reply_ready;
    uint8_t result;
    uint16_t reason;
} pending;

static struct {
    uint64_t boot_id;
    uint32_t time_epoch, mission_id;
    uint16_t count;
    uint8_t items[PRODUCT_MAX_MISSION_WAYPOINTS][ITEM_LENGTH];
} plan;

static uint32_t next_request_id;

static uint16_t read_u16(const uint8_t *bytes)
{ return (uint16_t)(bytes[0] | (uint16_t)bytes[1] << 8); }

static int32_t read_i32(const uint8_t *bytes)
{
    const uint32_t bits = (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8 |
                          (uint32_t)bytes[2] << 16 | (uint32_t)bytes[3] << 24;
    int32_t result;
    memcpy(&result, &bits, sizeof(result));
    return result;
}

static bool same_peer(GroundPeer left, GroundPeer right)
{
    return left.session == right.session && left.system == right.system && left.component == right.component;
}

static bool send(GroundPeer peer, uint8_t id, uint8_t crc, const uint8_t *p, size_t size)
{ return telemetry_link_send_authenticated(peer.session, id, crc, p, size); }

static bool mission_ack(GroundPeer peer, uint8_t result, uint8_t type)
{
    const uint8_t reply[] = {peer.system, peer.component, result, type};
    return send(peer, MISSION_ACK, 153u, reply, sizeof(reply));
}

static bool command_ack(GroundPeer peer, uint16_t command, uint8_t result, uint16_t reason)
{
    uint8_t reply[10] = {0};
    wire_u16(reply, command);
    reply[2] = result;
    wire_u32(reply + 4, reason);
    reply[8] = peer.system;
    reply[9] = peer.component;
    return send(peer, COMMAND_ACK, 143u, reply, sizeof(reply));
}

static void request_item(uint64_t now)
{
    uint8_t reply[5] = {0, 0, upload.peer.system, upload.peer.component, 0};
    wire_u16(reply, upload.next);
    (void)send(upload.peer, MISSION_REQUEST_INT, 196u, reply, sizeof(reply));
    upload.retry_at = now + UPLOAD_RETRY_US;
}

static bool current_navigation(const ClockInstant *clock, NavigationSnapshot *nav,
                               NavigationOriginSnapshot *origin)
{
    const uint32_t required = NAV_VALID_HORIZONTAL_POSITION | NAV_VALID_VERTICAL_POSITION;
    NavigationCapability capability;
    return runtime_get_gcs_navigation(nav, &capability, origin) == STATUS_OK &&
           runtime_data_header_is_current(&nav->header, clock->monotonic_us) &&
           runtime_data_header_is_current(&capability.header, clock->monotonic_us) &&
           runtime_data_header_is_current(&origin->header, clock->monotonic_us) &&
           (capability.capability_mask & required) == required &&
           (nav->core.valid_mask & required) == required && nav->origin_id && nav->state_epoch &&
           origin->origin_id == nav->origin_id && origin->state_epoch == nav->state_epoch &&
           (origin->valid_mask & 3u) == 3u;
}

static bool editable(const ClockInstant *clock)
{
    FmsStateSnapshot fms;
    PreArmCheckResult prearm;
    return runtime_get_fms(&fms, &prearm) == STATUS_OK &&
           runtime_data_header_is_current(&fms.header, clock->monotonic_us) &&
           fms.arm_state == ARM_STATE_DISARMED;
}

static ContractHeader header(const ClockInstant *clock, uint16_t message, uint32_t sequence)
{
    return (ContractHeader){
        .message_type = message, .schema_major = CONTRACT_SCHEMA_MAJOR,
        .schema_minor = CONTRACT_SCHEMA_MINOR, .source_id = SOURCE_GCS,
        .profile_id = PRODUCT_PROFILE_ID, .sequence = sequence, .frame_id = FRAME_LOCAL_NED,
        .boot_id = clock->boot_id, .time_epoch = clock->time_epoch,
        .clock_domain_id = CLOCK_DOMAIN_FCU_MONOTONIC,
        .timestamp_sample_us = clock->monotonic_us, .timestamp_publish_us = clock->monotonic_us,
        .valid_until_us = clock->monotonic_us + REQUEST_TTL_US,
        .validity_flags = VALIDITY_PAYLOAD_VALID | VALIDITY_TIME_VALID,
        .timestamp_quality = TIMESTAMP_QUALITY_RECEIVE_TIME_ESTIMATED,
    };
}

static OperationRequest make_request(const ClockInstant *clock, GroundPeer peer, uint16_t command)
{
    if (++next_request_id == 0u)
        ++next_request_id;
    return (OperationRequest){
        .header = header(clock, MSG_OPERATION_REQUEST, next_request_id),
        .request_id = next_request_id, .source_session_id = peer.session,
        .command_code = command, .authority_class = AUTHORITY_GCS_SUPERVISED,
        .execution_deadline_us = clock->monotonic_us + REQUEST_TTL_US,
    };
}

static void await_result(const ClockInstant *clock, GroundPeer peer, const OperationRequest *request,
                         uint16_t wire_command, bool mission)
{
    pending.peer = peer;
    pending.request = request->request_id;
    pending.command = wire_command;
    pending.mission = mission;
    pending.reply_ready = false;
    pending.expires_at = clock->monotonic_us + ACK_TIMEOUT_US;
}

static void start_upload(const ClockInstant *clock, GroundPeer peer, uint16_t count)
{
    NavigationSnapshot nav;
    NavigationOriginSnapshot origin;
    if (count > PRODUCT_MAX_MISSION_WAYPOINTS) {
        (void)mission_ack(peer, MISSION_NO_SPACE, 0u);
        return;
    }
    if (!count || pending.request || !editable(clock) || !current_navigation(clock, &nav, &origin) ||
        !isfinite(origin.local_radius_limit_m) ||
        origin.local_radius_limit_m <= 0.0f || !isfinite(nav.core.position_ned_m[2])) {
        (void)mission_ack(peer, MISSION_DENIED, 0u);
        return;
    }
    if (upload.expires_at && same_peer(peer, upload.peer) &&
        count == upload.candidate.mission.waypoint_count &&
        origin.origin_id == upload.origin.origin_id && origin.state_epoch == upload.origin.state_epoch) {
        request_item(clock->monotonic_us);
        return;
    }
    memset(&upload, 0, sizeof(upload));
    upload.peer = peer;
    upload.origin = origin;
    upload.reference_down = nav.core.position_ned_m[2];
    upload.expires_at = clock->monotonic_us + UPLOAD_TIMEOUT_US;
    upload.candidate.mission.waypoint_count = count;
    request_item(clock->monotonic_us);
}

static uint8_t decode_item(const uint8_t *p, ProductMissionWaypoint *waypoint)
{
    const uint16_t command = read_u16(p + 30);
    if (command != MISSION_WAYPOINT && command != MISSION_WAYPOINT_AVOIDANCE)
        return MISSION_UNSUPPORTED;
#ifndef FLIGHT_M5_HOST_PLANNER
    if (command == MISSION_WAYPOINT_AVOIDANCE)
        return MISSION_UNSUPPORTED;
#endif
    if (p[34] != 3u && p[34] != 6u)
        return MISSION_FRAME; /* MAV_FRAME_GLOBAL_RELATIVE_ALT[_INT] */
    const double latitude = read_i32(p + 16) * 1e-7;
    const double longitude = read_i32(p + 20) * 1e-7;
    const float radius = wire_read_float(p + 4);
    const float yaw = wire_read_float(p + 12);
    const float altitude = wire_read_float(p + 24);
    if (wire_read_float(p) != 0.0f || wire_read_float(p + 8) != 0.0f || p[36] != 1u ||
        fabs(latitude) > 90.0 || fabs(longitude) > 180.0 || !isfinite(altitude) || altitude <= 0.0f ||
        !isfinite(radius) || radius < 0.0f || radius > 100.0f ||
        (!isnan(yaw) && (!isfinite(yaw) || yaw < -180.0f || yaw > 360.0f)))
        return MISSION_INVALID;

    const double radians = 0.017453292519943295;
    const double anchor = upload.origin.latitude_deg * radians;
    const double sin_lat = sin(anchor);
    const double wgs84_e2 = 0.0066943799901413165;
    const double q = 1.0 - wgs84_e2 * sin_lat * sin_lat;
    const double prime = 6378137.0 / sqrt(q);
    const double meridian = prime * (1.0 - wgs84_e2) / q;
    const double north = (latitude - upload.origin.latitude_deg) * radians *
                         (meridian + upload.origin.ellipsoid_height_m);
    const double east = remainder(longitude - upload.origin.longitude_deg, 360.0) * radians *
                        (prime + upload.origin.ellipsoid_height_m) * cos(anchor);
    if (!isfinite(north) || !isfinite(east) || hypot(north, east) > upload.origin.local_radius_limit_m)
        return MISSION_INVALID;
    *waypoint = (ProductMissionWaypoint){
        .waypoint_id = (uint32_t)upload.next + 1u,
        .position_ned_m = {(float)north, (float)east, upload.reference_down - altitude},
        .yaw_rad = isnan(yaw) ? 0.0f : (float)remainder(yaw * radians, 360.0 * radians),
        .acceptance_radius_m = radius > 0.0f ? radius : 0.35f,
        .speed_limit_mps = 2.0f,
    };
    return MISSION_ACCEPTED;
}

static void commit_upload(const ClockInstant *clock)
{
    MissionUploadCandidate *candidate = &upload.candidate;
    const GroundPeer peer = upload.peer;
    NavigationSnapshot nav;
    NavigationOriginSnapshot origin;
    upload.expires_at = 0u;
    if (!editable(clock) || !current_navigation(clock, &nav, &origin) ||
        origin.origin_id != upload.origin.origin_id || origin.state_epoch != upload.origin.state_epoch ||
        fabsf(nav.core.position_ned_m[2] - upload.reference_down) > 0.5f) {
        (void)mission_ack(peer, MISSION_DENIED, 0u);
        return;
    }
    OperationRequest request = make_request(clock, peer, PRODUCT_CMD_MISSION_COMMIT);
    uint32_t hash = 2166136261u;
    for (uint16_t i = 0; i < upload.next; ++i)
        for (unsigned j = 0; j < ITEM_LENGTH; ++j)
            hash = (hash ^ upload.items[i][j]) * 16777619u;
    candidate->header = header(clock, MSG_MISSION_UPLOAD_CANDIDATE, request.request_id);
    candidate->transaction_id = request.request_id;
    candidate->source_session_id = peer.session;
    candidate->origin_id = nav.origin_id;
    candidate->state_epoch = nav.state_epoch;
    candidate->mission_hash = hash ? hash : 1u;
    candidate->mission.mission_hash = candidate->mission_hash;
    candidate->mission.mission_id = request.request_id;
    candidate->mission.mission_revision = 1u;
    request.payload.valid_mask = PRODUCT_OPERATION_VALID_MISSION_ID | PRODUCT_OPERATION_VALID_MISSION_TRANSACTION;
    request.payload.mission_id = candidate->mission.mission_id;
    request.payload.mission_transaction_id = candidate->transaction_id;
    if (runtime_submit_mission(candidate, &request) != STATUS_OK) {
        (void)mission_ack(peer, MISSION_ERROR, 0u);
        return;
    }
    await_result(clock, peer, &request, 0u, true);
}

static void receive_item(const ClockInstant *clock, GroundPeer peer, const uint8_t *p)
{
    const uint64_t now = clock->monotonic_us;
    if (!upload.expires_at || now >= upload.expires_at || !same_peer(peer, upload.peer)) {
        if (upload.next && same_peer(peer, upload.peer) &&
            read_u16(p + 28) == upload.next - 1u &&
            memcmp(p, upload.items[upload.next - 1u], ITEM_LENGTH) == 0) {
            if (pending.request && pending.mission)
                return;
            MissionStatus status;
            if (plan.count && clock->boot_id == plan.boot_id && clock->time_epoch == plan.time_epoch &&
                plan.mission_id == upload.candidate.mission.mission_id &&
                runtime_get_mission_status(&status) == STATUS_OK && status.mission_id == plan.mission_id) {
                (void)mission_ack(peer, MISSION_ACCEPTED, 0u);
                return;
            }
        }
        (void)mission_ack(peer, MISSION_DENIED, 0u);
        return;
    }
    if (read_u16(p + 28) != upload.next) {
        request_item(now);
        return;
    }
    const uint32_t flags = read_u16(p + 30) == MISSION_WAYPOINT_AVOIDANCE
        ? PRODUCT_MISSION_REQUIRES_OBSTACLE_AVOIDANCE : 0u;
    const uint8_t outcome = upload.next && flags != upload.candidate.mission.flags
        ? MISSION_UNSUPPORTED : decode_item(p, &upload.candidate.mission.waypoints[upload.next]);
    if (outcome != MISSION_ACCEPTED) {
        upload.expires_at = 0u;
        (void)mission_ack(peer, outcome, 0u);
        return;
    }
    upload.candidate.mission.flags = flags;
    memcpy(upload.items[upload.next++], p, ITEM_LENGTH);
    if (upload.next == upload.candidate.mission.waypoint_count)
        commit_upload(clock);
    else {
        upload.expires_at = now + UPLOAD_TIMEOUT_US;
        request_item(now);
    }
}

static void respond_download(const ClockInstant *clock, GroundPeer peer, uint8_t id, const uint8_t *p)
{
    MissionStatus status;
    const bool current = plan.count && clock->boot_id == plan.boot_id && clock->time_epoch == plan.time_epoch &&
        runtime_get_mission_status(&status) == STATUS_OK && status.mission_id == plan.mission_id;
    if (id == MISSION_REQUEST_LIST) {
        uint8_t reply[5] = {0, 0, peer.system, peer.component, 0};
        wire_u16(reply, current ? plan.count : 0u);
        (void)send(peer, MISSION_COUNT, 221u, reply, sizeof(reply));
        return;
    }
    const uint16_t index = read_u16(p);
    if (!current || index >= plan.count) {
        (void)mission_ack(peer, MISSION_DENIED, 0u);
        return;
    }
    uint8_t reply[ITEM_LENGTH];
    memcpy(reply, plan.items[index], sizeof(reply));
    reply[32] = peer.system;
    reply[33] = peer.component;
    (void)send(peer, MISSION_ITEM_INT, 38u, reply, sizeof(reply));
}

static bool receive_command(const ClockInstant *clock, GroundPeer peer, uint8_t id, const uint8_t *p)
{
    const uint16_t wire_command = read_u16(p + 28);
    uint16_t product_command;
    if (wire_command == MISSION_START && id == COMMAND_LONG) {
        product_command = PRODUCT_CMD_MISSION_START;
    } else {
        MavlinkAction action;
        if (mavlink_action_decode(wire_command, id == COMMAND_LONG, p, &action) != MAVLINK_ACTION_VALID ||
            (action.product_command != PRODUCT_CMD_RETURN && action.product_command != PRODUCT_CMD_LAND))
            return false;
        product_command = action.product_command;
    }
    if (pending.request) {
        (void)command_ack(peer, wire_command, MAV_RESULT_BUSY, 0u);
        return true;
    }
    OperationRequest request = make_request(clock, peer, product_command);
    if (product_command == PRODUCT_CMD_MISSION_START) {
        MissionStatus status;
        if ((wire_read_float(p) != 0.0f && wire_read_float(p) != -1.0f) ||
            (wire_read_float(p + 4) != 0.0f && wire_read_float(p + 4) != -1.0f) ||
            runtime_get_mission_status(&status) != STATUS_OK || !status.mission_id || !status.mission_epoch) {
            (void)command_ack(peer, wire_command, MAV_RESULT_DENIED, 1u);
            return true;
        }
        request.payload.valid_mask = PRODUCT_OPERATION_VALID_MISSION_ID | PRODUCT_OPERATION_VALID_MISSION_EPOCH;
        request.payload.mission_id = status.mission_id;
        request.payload.mission_epoch = status.mission_epoch;
    }
    if (runtime_submit_operation_request(&request) != STATUS_OK) {
        (void)command_ack(peer, wire_command, MAV_RESULT_BUSY, 0u);
        return true;
    }
    await_result(clock, peer, &request, wire_command, false);
    return true;
}

bool comm_gcs_signed_receive(uint8_t id, const uint8_t *p, uint8_t system, uint8_t component, uint32_t session)
{
    if (!session)
        return false;
    const GroundPeer peer = {session, system, component};
    ClockInstant clock;
    if (clock_read(&clock) != STATUS_OK)
        return false;
    if (id == COMMAND_LONG || id == COMMAND_INT) {
        return p[30] == 1u && p[31] == 1u && receive_command(&clock, peer, id, p);
    }
    unsigned destination, type;
    switch (id) {
    case MISSION_REQUEST_LIST: destination = 0u; type = 2u; break;
    case MISSION_COUNT: case MISSION_REQUEST_INT: destination = 2u; type = 4u; break;
    case MISSION_ITEM_INT: destination = 32u; type = 37u; break;
    default: return false;
    }
    if (p[destination] != 1u || p[destination + 1u] != 1u)
        return true;
    if (p[type] != 0u) {
        (void)mission_ack(peer, MISSION_UNSUPPORTED, p[type]);
    } else if (id == MISSION_COUNT) {
        start_upload(&clock, peer, read_u16(p));
    } else if (id == MISSION_ITEM_INT) {
        receive_item(&clock, peer, p);
    } else {
        respond_download(&clock, peer, id, p);
    }
    return true;
}

void comm_gcs_signed_poll(uint64_t now)
{
    if (upload.expires_at && now >= upload.expires_at) {
        upload.expires_at = 0u;
        (void)mission_ack(upload.peer, MISSION_ERROR, 0u);
    } else if (upload.expires_at && now >= upload.retry_at) {
        request_item(now);
    }
    if (!pending.request)
        return;
    if (!pending.reply_ready) {
        CommandAck ack;
        const bool have = runtime_get_gcs_ack(pending.peer.session, pending.request, &ack) == STATUS_OK;
        if (!have && now < pending.expires_at)
            return;
        pending.reply_ready = true;
        pending.reason = have ? ack.reason_code : 0u;
        if (pending.mission) {
            const bool committed = have && ack.ack_state == COMMAND_ACK_COMPLETED;
            if (committed) {
                plan.boot_id = upload.candidate.header.boot_id;
                plan.time_epoch = upload.candidate.header.time_epoch;
                plan.mission_id = upload.candidate.mission.mission_id;
                plan.count = upload.next;
                memcpy(plan.items, upload.items, plan.count * sizeof(plan.items[0]));
            }
            pending.result = committed ? MISSION_ACCEPTED : MISSION_ERROR;
        } else {
            const bool accepted = have && (ack.ack_state == COMMAND_ACK_ACCEPTED ||
                ack.ack_state == COMMAND_ACK_IN_PROGRESS || ack.ack_state == COMMAND_ACK_COMPLETED);
            pending.result = accepted ? MAV_RESULT_ACCEPTED : (have ? MAV_RESULT_DENIED : MAV_RESULT_FAILED);
        }
    }
    const bool sent = pending.mission ? mission_ack(pending.peer, pending.result, 0u) :
        command_ack(pending.peer, pending.command, pending.result, pending.reason);
    if (sent || now >= pending.expires_at)
        pending.request = 0u;
}

void comm_gcs_signed_reset(void)
{
    upload.expires_at = 0u;
    pending.request = 0u;
    plan.count = 0u;
}
#endif
