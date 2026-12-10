#include "runtime_internal.h"
#include "task_gcs_internal.h"

#ifdef FLIGHT_GCS_SIGNING_ENABLED
#include "fms_contract/fms_contract.h"
#include "mavlink/mavlink_action.h"
#include "mavlink/mavlink_frame.h"
#include "messages/message_ids.h"
#include "telemetry_link/telemetry_link.h"
#include "mavlink/mavlink_position.h"

#include <math.h>
#include <string.h>

enum {
    MAV_RESULT_ACCEPTED = 0, MAV_RESULT_BUSY = 1, MAV_RESULT_DENIED = 2, MAV_RESULT_FAILED = 4,
    MISSION_ACCEPTED = 0, MISSION_ERROR = 1, MISSION_FRAME = 2, MISSION_UNSUPPORTED = 3,
    MISSION_FULL = 4, MISSION_INVALID = 5, MISSION_SEQUENCE = 13, MISSION_DENIED = 14,
    MISSION_ITEM_LENGTH = 37, MISSION_TYPE_MISSION = 0,
    MAV_CMD_NAV_WAYPOINT = 16, MAV_CMD_NAV_RETURN = 20, MAV_CMD_NAV_LAND = 21,
    MAV_CMD_NAV_TAKEOFF = 22,
    SET_HOME = 179, MISSION_START = 300, PAUSE_CONTINUE = 193, REQUEST_TTL_US = 500000, ACK_TIMEOUT_US = 1500000,
};

typedef struct { uint32_t session; uint8_t system, component; } GroundPeer;

static struct {
    GroundPeer peer;
    uint32_t request;
    uint16_t command;
    uint64_t expires_at;
    bool clear_mission;
    bool plan_upload;
    bool reply_ready;
    uint8_t result;
    uint16_t reason;
} pending;

static uint32_t next_request_id;

static uint16_t read_u16(const uint8_t *bytes)
{ return (uint16_t)(bytes[0] | (uint16_t)bytes[1] << 8); }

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
                         uint16_t wire_command, bool clear_mission)
{
    pending.peer = peer;
    pending.request = request->request_id;
    pending.command = wire_command;
    pending.clear_mission = clear_mission;
    pending.plan_upload = false;
    pending.reply_ready = false;
    pending.expires_at = clock->monotonic_us + ACK_TIMEOUT_US;
}

static bool receive_command(const ClockInstant *clock, GroundPeer peer, uint8_t id, const uint8_t *p)
{
    const uint16_t wire_command = read_u16(p + 28);
    uint16_t product_command;
    if (wire_command == MISSION_START && id == COMMAND_LONG) {
        product_command = PRODUCT_CMD_MISSION_START;
    } else if (wire_command == PAUSE_CONTINUE) {
        /* QGC pause / continue mission: param1 = 0 pauses a running mission,
         * 1 resumes a paused one. The FMS validates the mission state. */
        const float pause = wire_read_float(p);
        if (pause == 0.0f)
            product_command = PRODUCT_CMD_MISSION_PAUSE;
        else if (pause == 1.0f)
            product_command = PRODUCT_CMD_MISSION_RESUME;
        else
            return false;
    } else if (wire_command == SET_HOME && wire_read_float(p) == 1.0f) {
        product_command = PRODUCT_CMD_SET_HOME;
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
    if (product_command == PRODUCT_CMD_SET_HOME) {
        if (!editable(clock)) {
            (void)command_ack(peer, wire_command, MAV_RESULT_DENIED, 13u);
            return true;
        }
    } else if (product_command == PRODUCT_CMD_MISSION_START) {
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

static void clear_mission(const ClockInstant *clock, GroundPeer peer)
{
    MissionStatus status;
    if (pending.request || !editable(clock) ||
        runtime_get_mission_status(&status) != STATUS_OK ||
        status.mission_state == MISSION_STATE_RUNNING || status.mission_state == MISSION_STATE_PAUSED) {
        (void)mission_ack(peer, MISSION_DENIED, 0u);
        return;
    }
    OperationRequest request = make_request(clock, peer, PRODUCT_CMD_MISSION_CLEAR);
    if (status.mission_id) {
        request.payload.valid_mask = PRODUCT_OPERATION_VALID_MISSION_ID | PRODUCT_OPERATION_VALID_MISSION_EPOCH;
        request.payload.mission_id = status.mission_id;
        request.payload.mission_epoch = status.mission_epoch;
    }
    if (runtime_submit_operation_request(&request) != STATUS_OK) {
        (void)mission_ack(peer, MISSION_ERROR, 0u);
        return;
    }
    await_result(clock, peer, &request, 0u, true);
}

/* ---------------------------------------------------------------- mission
 * Ground waypoint upload/download for signed sessions. The FMS validates the
 * committed plan (altitude window above home, speed, geofence, origin/epoch);
 * this layer only translates the MAVLink mission protocol. Items are kept in
 * the wire layout so a download can echo exactly what was uploaded. */
typedef struct {
    bool active;
    uint16_t count, next;
    GroundPeer peer;
    uint8_t items[PRODUCT_MAX_MISSION_WAYPOINTS][MISSION_ITEM_LENGTH];
} MissionUploadState;

static MissionUploadState upload;
static struct {
    uint16_t count;
    uint8_t items[PRODUCT_MAX_MISSION_WAYPOINTS][MISSION_ITEM_LENGTH];
} stored;
static uint32_t mission_sequence, mission_transaction, mission_identity, mission_revision;

static float read_float(const uint8_t *bytes)
{
    float value;
    memcpy(&value, bytes, sizeof(value));
    return value;
}

static uint32_t read_u32(const uint8_t *bytes)
{
    return (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8 |
           (uint32_t)bytes[2] << 16 | (uint32_t)bytes[3] << 24;
}

static int32_t read_i32(const uint8_t *bytes)
{
    return (int32_t)read_u32(bytes);
}

static void request_mission_item(GroundPeer peer, uint16_t index)
{
    uint8_t p[4] = {0, 0, 1, 1};
    wire_u16(p, index);
    (void)send(peer, MISSION_REQUEST_INT, 196u, p, sizeof(p));
}

static bool send_stored_item(GroundPeer peer, uint16_t index)
{
    uint8_t item[MISSION_ITEM_LENGTH];
    if (index >= stored.count)
        return false;
    memcpy(item, stored.items[index], sizeof(item));
    item[32] = 1u;
    item[33] = 1u;
    return send(peer, MISSION_ITEM_INT, 38u, item, sizeof(item));
}

/// One waypoint item: relative-altitude global frame, within the local frame.
static unsigned decode_waypoint(const uint8_t *item, const NavigationOriginSnapshot *origin,
                                double north_scale, double east_scale, float home_down,
                                ProductMissionWaypoint *waypoint)
{
    if (read_u16(item + 30) != MAV_CMD_NAV_WAYPOINT)
        return MISSION_UNSUPPORTED;
    if (item[34] != 3u && item[34] != 6u)
        return MISSION_FRAME;
    const float hold = read_float(item), radius = read_float(item + 4);
    const float pass_radius = read_float(item + 8), yaw = read_float(item + 12);
    const float altitude = read_float(item + 24);
    const double north = (read_i32(item + 16) / 1e7 - origin->latitude_deg) * north_scale;
    const double east = (read_i32(item + 20) / 1e7 - origin->longitude_deg) * east_scale;
    if (hold != 0.0f || pass_radius != 0.0f || !item[36] ||
        !isfinite(radius) || radius < 0.0f || radius > 5.0f ||
        (!isnan(yaw) && (!isfinite(yaw) || yaw < -180.0f || yaw > 360.0f)) ||
        !isfinite(altitude) || altitude <= 0.0f || altitude > 10.0f ||
        hypot(north, east) > origin->local_radius_limit_m)
        return MISSION_INVALID;
    waypoint->waypoint_id = read_u16(item + 28) + 1u;
    waypoint->position_ned_m[0] = (float)north;
    waypoint->position_ned_m[1] = (float)east;
    waypoint->position_ned_m[2] = home_down - altitude;
    waypoint->yaw_rad = isnan(yaw) ? 0.0f : yaw * 0.01745329252f;
    waypoint->acceptance_radius_m = radius > 0.0f ? radius : 0.35f;
    waypoint->speed_limit_mps = 2.0f;
    return MISSION_ACCEPTED;
}

/// Wire items -> ProductMissionPayload. Optional takeoff first, optional
/// return/land last, 1..PRODUCT_MAX_MISSION_WAYPOINTS waypoints between.
static unsigned decode_plan(const NavigationSnapshot *nav, const NavigationOriginSnapshot *origin,
                            const ProductHomeTargetSnapshot *home, ProductMissionPayload *candidate)
{
    unsigned first = 0, end = upload.count;
    double north_scale = 0.0, east_scale = 0.0;
    if (!mavlink_local_scale(origin, &north_scale, &east_scale))
        return MISSION_DENIED;
    const float home_down = home->validity == PRODUCT_HOME_VALID
                            ? home->position_ned_m[2] : nav->core.position_ned_m[2];
    const uint8_t *takeoff = upload.items[0];
    if (read_u16(takeoff + 30) == MAV_CMD_NAV_TAKEOFF) {
        if (takeoff[34] != 3u && takeoff[34] != 6u)
            return MISSION_FRAME;
        const float altitude = read_float(takeoff + 24);
        const double north = (read_i32(takeoff + 16) / 1e7 - origin->latitude_deg) * north_scale;
        const double east = (read_i32(takeoff + 20) / 1e7 - origin->longitude_deg) * east_scale;
        if (!takeoff[36] || !isfinite(altitude) || altitude <= 0.0f || altitude > 10.0f ||
            hypot(north - nav->core.position_ned_m[0], east - nav->core.position_ned_m[1]) > 1.0)
            return MISSION_INVALID;
        ++first;
    }
    const uint8_t *finish = upload.items[end - 1];
    const uint16_t finish_command = read_u16(finish + 30);
    if (finish_command == MAV_CMD_NAV_RETURN || finish_command == MAV_CMD_NAV_LAND)
        --end;
    if (first >= end)
        return MISSION_INVALID;
    if (end - first > PRODUCT_MAX_MISSION_WAYPOINTS)
        return MISSION_FULL;
    if (finish_command == MAV_CMD_NAV_LAND) {
        const uint8_t *last_waypoint = upload.items[end - 1];
        if ((finish[34] != 3u && finish[34] != 6u) ||
            read_float(finish + 24) != 0.0f ||
            memcmp(finish + 16, last_waypoint + 16, 8u) != 0)
            return MISSION_INVALID;
    }
    candidate->waypoint_count = (uint16_t)(end - first);
    candidate->mission_revision = ++mission_revision;
    candidate->mission_hash = 2166136261u;
    for (unsigned i = 0; i < upload.count; ++i) {
        if (i >= first && i < end) {
            const unsigned result = decode_waypoint(upload.items[i], origin, north_scale, east_scale,
                                                    home_down, &candidate->waypoints[i - first]);
            if (result != MISSION_ACCEPTED)
                return result;
        }
        for (unsigned j = 0; j < MISSION_ITEM_LENGTH; ++j)
            candidate->mission_hash = (candidate->mission_hash ^ upload.items[i][j]) * 16777619u;
    }
    if (!candidate->mission_hash)
        candidate->mission_hash = 1u;
    return MISSION_ACCEPTED;
}

/// Queue the validated plan as a mission candidate plus its commit request.
/// Returns MISSION_ACCEPTED when the ack is pending, otherwise an error code.
static unsigned commit_upload(const ClockInstant *clock, GroundPeer peer)
{
    NavigationSnapshot nav;
    NavigationCapability capability;
    NavigationOriginSnapshot origin;
    ProductHomeTargetSnapshot home;
    MissionUploadCandidate candidate = {0};
    OperationRequest commit = {0};
    ProductMissionPayload plan = {0};

    if (!runtime_running() ||
        runtime_get_navigation(&nav, &capability) != STATUS_OK ||
        runtime_get_origin(&origin) != STATUS_OK ||
        runtime_get_home(&home) != STATUS_OK)
        return MISSION_DENIED;
    const uint64_t now = clock->monotonic_us;
    if (!runtime_data_header_is_current(&nav.header, now) ||
        !runtime_data_header_is_current(&origin.header, now) ||
        !(origin.valid_mask & 2u) || origin.local_radius_limit_m <= 0.0f)
        return MISSION_DENIED;
    const unsigned decoded = decode_plan(&nav, &origin, &home, &plan);
    if (decoded != MISSION_ACCEPTED)
        return decoded;

    plan.mission_id = ++mission_identity;
    candidate.header = header(clock, MSG_MISSION_UPLOAD_CANDIDATE, ++mission_sequence);
    candidate.header.valid_until_us = now + 200000u;
    candidate.transaction_id = ++mission_transaction;
    candidate.source_session_id = peer.session;
    candidate.origin_id = nav.origin_id;
    candidate.state_epoch = nav.state_epoch;
    candidate.mission = plan;
    candidate.mission_hash = plan.mission_hash;

    commit = make_request(clock, peer, PRODUCT_CMD_MISSION_COMMIT);
    commit.payload.valid_mask = PRODUCT_OPERATION_VALID_MISSION_ID |
                                PRODUCT_OPERATION_VALID_MISSION_TRANSACTION;
    commit.payload.mission_id = candidate.mission.mission_id;
    commit.payload.mission_transaction_id = candidate.transaction_id;
    if (runtime_submit_mission(&candidate, &commit) != STATUS_OK)
        return MISSION_DENIED;

    pending.peer = peer;
    pending.request = commit.request_id;
    pending.command = 0u;
    pending.clear_mission = false;
    pending.plan_upload = true;
    pending.reply_ready = false;
    pending.expires_at = now + ACK_TIMEOUT_US;
    return MISSION_ACCEPTED;
}

static bool receive_mission(const ClockInstant *clock, GroundPeer peer, uint8_t id, const uint8_t *p)
{
    if (id == MISSION_REQUEST_LIST || id == MISSION_CLEAR_ALL) {
        if (p[0] != 1u || p[1] != 1u)
            return true;
        const uint8_t type = id == MISSION_REQUEST_LIST && p[2] != MISSION_TYPE_MISSION ? p[2] : MISSION_TYPE_MISSION;
        if (id == MISSION_CLEAR_ALL) {
            if (type != MISSION_TYPE_MISSION)
                (void)mission_ack(peer, MISSION_UNSUPPORTED, type);
            else
                clear_mission(clock, peer);
            return true;
        }
        uint8_t reply[5] = {1, 1, 0, 0, MISSION_TYPE_MISSION};
        wire_u16(reply, stored.count);
        (void)send(peer, MISSION_COUNT, 221u, reply, sizeof(reply));
        return true;
    }
    if (id == MISSION_COUNT) {
        if (p[2] != 1u || p[3] != 1u)
            return true;
        const uint8_t type = p[4];
        if (type != MISSION_TYPE_MISSION) {
            (void)mission_ack(peer, MISSION_UNSUPPORTED, type);
            return true;
        }
        if (pending.request || upload.active || !editable(clock)) {
            (void)mission_ack(peer, MISSION_DENIED, type);
            return true;
        }
        const uint16_t count = read_u16(p);
        if (count == 0u) {
            clear_mission(clock, peer);
            return true;
        }
        if (count > PRODUCT_MAX_MISSION_WAYPOINTS) {
            (void)mission_ack(peer, MISSION_FULL, type);
            return true;
        }
        upload.active = true;
        upload.count = count;
        upload.next = 0u;
        upload.peer = peer;
        request_mission_item(peer, 0u);
        return true;
    }
    if (id == MISSION_REQUEST_INT) {
        if (p[2] != 1u || p[3] != 1u)
            return true;
        if (upload.active || !send_stored_item(peer, read_u16(p)))
            (void)mission_ack(peer, MISSION_SEQUENCE, MISSION_TYPE_MISSION);
        return true;
    }
    /* MISSION_ITEM_INT */
    if (p[32] != 1u || p[33] != 1u)
        return true;
    if (!upload.active || peer.session != upload.peer.session ||
        peer.system != upload.peer.system || peer.component != upload.peer.component) {
        (void)mission_ack(peer, MISSION_SEQUENCE, MISSION_TYPE_MISSION);
        return true;
    }
    const uint16_t index = read_u16(p + 28);
    if (index != upload.next) {
        request_mission_item(peer, upload.next);
        return true;
    }
    memcpy(upload.items[index], p, MISSION_ITEM_LENGTH);
    if (++upload.next < upload.count) {
        request_mission_item(peer, upload.next);
        return true;
    }
    const unsigned result = commit_upload(clock, peer);
    if (result != MISSION_ACCEPTED) {
        upload.active = false;
        (void)mission_ack(peer, (uint8_t)result, MISSION_TYPE_MISSION);
    }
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
    switch (id) {
    case MISSION_REQUEST_LIST: case MISSION_CLEAR_ALL: case MISSION_COUNT:
    case MISSION_REQUEST_INT: case MISSION_ITEM_INT:
        return receive_mission(&clock, peer, id, p);
    default:
        return false;
    }
}

void comm_gcs_signed_poll(uint64_t now)
{
    if (!pending.request)
        return;
    if (!pending.reply_ready) {
        CommandAck ack;
        const bool have = runtime_get_gcs_ack(pending.peer.session, pending.request, &ack) == STATUS_OK;
        if (!have && now < pending.expires_at)
            return;
        pending.reply_ready = true;
        pending.reason = have ? ack.reason_code : 0u;
        if (pending.clear_mission) {
            const bool cleared = have && ack.ack_state == COMMAND_ACK_COMPLETED;
            pending.result = cleared ? MISSION_ACCEPTED : (have ? MISSION_DENIED : MISSION_ERROR);
            if (cleared)
                stored.count = 0u;
        } else if (pending.plan_upload) {
            const bool accepted = have && (ack.ack_state == COMMAND_ACK_ACCEPTED ||
                                           ack.ack_state == COMMAND_ACK_COMPLETED);
            pending.result = accepted ? MISSION_ACCEPTED : (have ? MISSION_DENIED : MISSION_ERROR);
            if (accepted) {
                memcpy(stored.items, upload.items, upload.count * MISSION_ITEM_LENGTH);
                stored.count = upload.count;
            }
            upload.active = false;
        } else {
            const bool accepted = have && (ack.ack_state == COMMAND_ACK_ACCEPTED ||
                ack.ack_state == COMMAND_ACK_IN_PROGRESS || ack.ack_state == COMMAND_ACK_COMPLETED);
            pending.result = accepted ? MAV_RESULT_ACCEPTED : (have ? MAV_RESULT_DENIED : MAV_RESULT_FAILED);
        }
    }
    const bool sent = (pending.clear_mission || pending.plan_upload)
        ? mission_ack(pending.peer, pending.result, MISSION_TYPE_MISSION)
        : command_ack(pending.peer, pending.command, pending.result, pending.reason);
    if (sent || now >= pending.expires_at)
        pending.request = 0u;
}

void comm_gcs_signed_reset(void)
{
    pending.request = 0u;
    pending.plan_upload = false;
    upload.active = false;
}
#endif
