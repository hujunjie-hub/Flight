#include "runtime_internal.h"
#include "task_gcs_internal.h"

#ifdef FLIGHT_GCS_SIGNING_ENABLED
#include "fms_contract/fms_contract.h"
#include "mavlink/mavlink_action.h"
#include "mavlink/mavlink_frame.h"
#include "messages/message_ids.h"
#include "telemetry_link/telemetry_link.h"

enum {
    MAV_RESULT_ACCEPTED = 0, MAV_RESULT_BUSY = 1, MAV_RESULT_DENIED = 2, MAV_RESULT_FAILED = 4,
    MISSION_ACCEPTED = 0, MISSION_ERROR = 1, MISSION_UNSUPPORTED = 3, MISSION_DENIED = 14,
    SET_HOME = 179, MISSION_START = 300, REQUEST_TTL_US = 500000, ACK_TIMEOUT_US = 1500000,
};

typedef struct { uint32_t session; uint8_t system, component; } GroundPeer;

static struct {
    GroundPeer peer;
    uint32_t request;
    uint16_t command;
    uint64_t expires_at;
    bool clear_mission;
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
    pending.reply_ready = false;
    pending.expires_at = clock->monotonic_us + ACK_TIMEOUT_US;
}

static bool receive_command(const ClockInstant *clock, GroundPeer peer, uint8_t id, const uint8_t *p)
{
    const uint16_t wire_command = read_u16(p + 28);
    uint16_t product_command;
    if (wire_command == MISSION_START && id == COMMAND_LONG) {
        product_command = PRODUCT_CMD_MISSION_START;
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
    case MISSION_REQUEST_LIST: case MISSION_CLEAR_ALL: destination = 0u; type = 2u; break;
    case MISSION_COUNT: case MISSION_REQUEST_INT: destination = 2u; type = 4u; break;
    case MISSION_ITEM_INT: destination = 32u; type = 37u; break;
    default: return false;
    }
    if (p[destination] != 1u || p[destination + 1u] != 1u)
        return true;
    if (p[type] != 0u) {
        (void)mission_ack(peer, MISSION_UNSUPPORTED, p[type]);
    } else if (id == MISSION_CLEAR_ALL) {
        clear_mission(&clock, peer);
    } else if (id == MISSION_REQUEST_LIST) {
        const uint8_t reply[5] = {0, 0, peer.system, peer.component, 0};
        (void)send(peer, MISSION_COUNT, 221u, reply, sizeof(reply));
    } else {
        /* The previous waypoint protocol accepted only relative-altitude
         * frames. Defer uploads until the mission altitude policy is defined. */
        (void)mission_ack(peer, MISSION_UNSUPPORTED, 0u);
    }
    return true;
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
        } else {
            const bool accepted = have && (ack.ack_state == COMMAND_ACK_ACCEPTED ||
                ack.ack_state == COMMAND_ACK_IN_PROGRESS || ack.ack_state == COMMAND_ACK_COMPLETED);
            pending.result = accepted ? MAV_RESULT_ACCEPTED : (have ? MAV_RESULT_DENIED : MAV_RESULT_FAILED);
        }
    }
    const bool sent = pending.clear_mission ? mission_ack(pending.peer, pending.result, 0u) :
        command_ack(pending.peer, pending.command, pending.result, pending.reason);
    if (sent || now >= pending.expires_at)
        pending.request = 0u;
}

void comm_gcs_signed_reset(void)
{
    pending.request = 0u;
}
#endif
