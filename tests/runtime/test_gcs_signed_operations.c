#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "contract_checks/algorithm_checks.h"
#include "fms_contract/fms_contract.h"
#include "mavlink/mavlink_frame.h"
#include "runtime_internal.h"
#include "task_gcs_internal.h"
#include "telemetry_link/telemetry_link.h"

static ClockInstant clock_state = {.boot_id = 1u, .time_epoch = 1u, .monotonic_us = 1000000u};
static uint16_t arm_state = ARM_STATE_DISARMED;
static uint16_t prearm_state = PREARM_READY;
static OperationRequest last_request;
static CommandAck decision;
static MissionStatus mission;
static uint8_t sent_id, sent[64];
static bool tx_busy;
RuntimeData runtime_data;
enum { PEER_SESSION = 7u, MISSION_START = 300u, RETURN = 20u, LAND = 21u,
       ARM_DISARM = 400u, TAKEOFF = 22u, PAUSE_CONTINUE = 193u,
       MISSION_UNSUPPORTED = 3u, FENCE = 1u, RALLY = 2u };

Status clock_read(ClockInstant *clock) { *clock = clock_state; return STATUS_OK; }
Status clock_now_us(uint64_t *now) { *now = clock_state.monotonic_us; return STATUS_OK; }
int runtime_running(void) { return 1; }
int runtime_data_lock(rt_int32_t wait) { (void)wait; return 1; }
void runtime_data_unlock(void) {}
int runtime_data_header_is_current(const ContractHeader *header, uint64_t now)
{ (void)header; return now == clock_state.monotonic_us; }
Status runtime_get_fms(FmsStateSnapshot *out, PreArmCheckResult *prearm)
{
    *prearm = (PreArmCheckResult){.state = prearm_state, .check_epoch = 9u};
    *out = (FmsStateSnapshot){.arm_state = arm_state};
    return STATUS_OK;
}
Status runtime_get_navigation(NavigationSnapshot *nav, NavigationCapability *cap)
{
    (void)cap;
    memset(nav, 0, sizeof(*nav));
    nav->origin_id = 1u;
    nav->state_epoch = 1u;
    return STATUS_OK;
}
Status runtime_get_origin(NavigationOriginSnapshot *origin)
{
    memset(origin, 0, sizeof(*origin));
    origin->valid_mask = 3u;
    origin->origin_id = 1u;
    origin->state_epoch = 1u;
    origin->latitude_deg = 31.2;
    origin->longitude_deg = 121.5;
    origin->local_radius_limit_m = 10000.0f;
    return STATUS_OK;
}
Status runtime_get_home(ProductHomeTargetSnapshot *home)
{
    memset(home, 0, sizeof(*home));
    home->validity = PRODUCT_HOME_VALID;
    return STATUS_OK;
}
Status runtime_submit_operation_request(const OperationRequest *request)
{
    assert(request->header.source_id == SOURCE_GCS && request->source_session_id == PEER_SESSION);
    assert(header_valid(&request->header, clock_state.monotonic_us));
    last_request = *request;
    return STATUS_OK;
}
Status runtime_submit_mission(const MissionUploadCandidate *candidate, const OperationRequest *request)
{
    assert(candidate->mission.waypoint_count == 3u);
    assert(header_valid(&candidate->header, clock_state.monotonic_us));
    assert(header_valid(&request->header, clock_state.monotonic_us));
    assert(candidate->mission.waypoints[0].position_ned_m[2] == -5.0f);
    assert(request->command_code == PRODUCT_CMD_MISSION_COMMIT);
    assert(request->payload.mission_id == candidate->mission.mission_id);
    assert(request->payload.mission_transaction_id == candidate->transaction_id);
    assert(request->source_session_id == candidate->source_session_id);
    last_request = *request;
    return STATUS_OK;
}
Status runtime_get_gcs_ack(uint32_t session, uint32_t request, CommandAck *ack)
{
    if (decision.source_session_id != session || decision.request_id != request)
        return STATUS_NOT_READY;
    *ack = decision;
    return STATUS_OK;
}
Status runtime_get_mission_status(MissionStatus *out)
{
    *out = mission;
    return mission.mission_id ? STATUS_OK : STATUS_NOT_READY;
}
bool telemetry_link_send_authenticated(uint32_t session, uint32_t id, uint8_t crc,
                                       const uint8_t *payload, size_t length)
{
    assert(session == PEER_SESSION && crc && length <= sizeof(sent));
    if (tx_busy)
        return false;
    sent_id = (uint8_t)id;
    memset(sent, 0, sizeof(sent));
    memcpy(sent, payload, length);
    return true;
}
bool telemetry_link_tx_idle(void) { return !tx_busy; }
static uint8_t reported_current[6];
static unsigned reported_reached;
void telemetry_link_send(uint32_t id, unsigned crc, const uint8_t *payload, unsigned length)
{
    if (id == 42u) {
        assert(crc == 28u && length == sizeof(reported_current));
        memcpy(reported_current, payload, length);
    } else {
        assert(id == 46u && crc == 11u && length == 2u && payload[0] == reported_reached);
        ++reported_reached;
    }
}

static bool receive(uint8_t id, const uint8_t *p, uint32_t session)
{ return comm_gcs_signed_receive(id, p, 255u, 190u, session); }

static void finish(uint16_t state)
{
    decision = (CommandAck){.request_id = last_request.request_id, .source_session_id = PEER_SESSION,
                            .request_source_id = SOURCE_GCS, .ack_state = state};
    comm_gcs_signed_poll(clock_state.monotonic_us);
}

int main(void)
{
    /* Three relative-altitude waypoints 5 m above home. */
    uint8_t count[38] = {3, 0, 1, 1};
    uint8_t item[38] = {0};
    item[32] = item[33] = 1u;
    item[34] = 6u; /* GLOBAL_RELATIVE_ALT_INT */
    item[36] = 1u; /* auto continue */
    wire_u16(item + 28, 0u);
    wire_u16(item + 30, 16u); /* MAV_CMD_NAV_WAYPOINT */
    wire_float(item + 24, 5.0f);
    wire_u32(item + 16, (uint32_t)(int32_t)(31.2 * 1e7));
    wire_u32(item + 20, (uint32_t)(int32_t)(121.5 * 1e7));
    uint8_t list[38] = {1, 1};
    uint8_t request[38] = {0};
    request[2] = request[3] = 1u;
    comm_gcs_signed_reset();
    assert(!receive(MISSION_COUNT, count, 0u) && sent_id == 0u);
    tx_busy = true;
    assert(receive(MISSION_COUNT, count, PEER_SESSION) && sent_id == 0u);
    tx_busy = false;
    clock_state.monotonic_us += 500000u;
    comm_gcs_signed_poll(clock_state.monotonic_us);
    assert(sent_id == MISSION_REQUEST_INT && sent[0] == 0u && sent[2] == 255u && sent[3] == 190u);
    assert(receive(MISSION_COUNT, count, PEER_SESSION) && sent_id == MISSION_REQUEST_INT && sent[0] == 0u);
    assert(last_request.request_id == 0u);
    for (uint16_t index = 0; index < count[0]; ++index) {
        assert(sent_id == MISSION_REQUEST_INT && sent[0] == index);
        wire_u16(item + 28, index);
        assert(receive(MISSION_ITEM_INT, item, PEER_SESSION));
    }
    assert(receive(MISSION_ITEM_INT, item, PEER_SESSION) && sent_id == MISSION_REQUEST_INT);
    finish(COMMAND_ACK_COMPLETED);
    assert(sent_id == MISSION_ACK && sent[2] == 0u);
    assert(receive(MISSION_ITEM_INT, item, PEER_SESSION) && sent_id == MISSION_ACK && sent[2] == 0u);
    assert(receive(MISSION_REQUEST_LIST, list, PEER_SESSION) && sent_id == MISSION_COUNT && sent[0] == 3u);
    wire_u16(item + 28, 0u);
    assert(receive(MISSION_REQUEST_INT, request, PEER_SESSION) && sent_id == MISSION_ITEM_INT &&
           sent[30] == 16u && sent[32] == 255u && sent[33] == 190u && sent[34] == 6u);

    mission = (MissionStatus){.mission_id = last_request.payload.mission_id, .mission_state = MISSION_STATE_LOADED};
    comm_gcs_signed_publish_mission(clock_state.monotonic_us);
    assert(reported_current[2] == 3u && reported_current[4] == 2u && reported_reached == 0u);
    clock_state.monotonic_us += 500000u;
    mission.mission_state = MISSION_STATE_RUNNING;
    mission.current_item_id = 3u;
    comm_gcs_signed_publish_mission(clock_state.monotonic_us);
    assert(reported_current[0] == 2u && reported_current[4] == 3u && reported_reached == 1u);
    clock_state.monotonic_us += 500000u;
    mission.mission_state = MISSION_STATE_COMPLETED;
    mission.current_item_id = 0u;
    mission.result_code = MISSION_RESULT_SUCCESS;
    comm_gcs_signed_publish_mission(clock_state.monotonic_us);
    assert(reported_current[0] == 2u && reported_current[4] == 5u && reported_reached == 2u);
    clock_state.monotonic_us += 500000u;
    comm_gcs_signed_publish_mission(clock_state.monotonic_us);
    assert(reported_current[0] == 2u && reported_reached == 3u);

    count[0] = 1u;
    count[4] = 4u;
    assert(receive(MISSION_COUNT, count, PEER_SESSION) && sent_id == MISSION_ACK && sent[2] == MISSION_UNSUPPORTED);
    count[4] = FENCE;
    assert(receive(MISSION_COUNT, count, PEER_SESSION) && sent_id == MISSION_REQUEST_INT && sent[4] == FENCE);
    uint8_t secondary_item[38];
    memcpy(secondary_item, item, sizeof(item));
    secondary_item[34] = 0u;
    secondary_item[37] = FENCE;
    wire_float(secondary_item, 20.0f);
    wire_u16(secondary_item + 30, 5003u);
    assert(receive(MISSION_ITEM_INT, secondary_item, PEER_SESSION) && runtime_data.gcs_fence.pending);
    assert(runtime_data.gcs_fence.count == 1u &&
           runtime_data.gcs_fence.fences[0].vertex_count == PRODUCT_MAX_GEOFENCE_VERTICES);
    assert(header_valid(&runtime_data.gcs_fence.header, clock_state.monotonic_us));
    runtime_data.gcs_fence.result = STATUS_OK;
    runtime_data.gcs_fence.pending = false;
    comm_gcs_signed_poll(clock_state.monotonic_us);
    assert(sent_id == MISSION_ACK && sent[2] == 0u && sent[3] == FENCE);
    list[2] = FENCE;
    assert(receive(MISSION_REQUEST_LIST, list, PEER_SESSION) && sent_id == MISSION_COUNT && sent[0] == 1u);
    request[4] = FENCE;
    assert(receive(MISSION_REQUEST_INT, request, PEER_SESSION) && sent_id == MISSION_ITEM_INT && sent[37] == FENCE);

    count[4] = RALLY;
    assert(receive(MISSION_COUNT, count, PEER_SESSION) && sent[4] == RALLY);
    memcpy(secondary_item, item, sizeof(item));
    secondary_item[37] = RALLY;
    wire_u16(secondary_item + 30, 5100u);
    assert(receive(MISSION_ITEM_INT, secondary_item, PEER_SESSION));
    comm_gcs_signed_poll(clock_state.monotonic_us);
    assert(sent_id == MISSION_ACK && sent[2] == 0u && sent[3] == RALLY);
    request[4] = RALLY;
    assert(receive(MISSION_REQUEST_INT, request, PEER_SESSION) && sent_id == MISSION_ITEM_INT && sent[37] == RALLY);
    uint8_t clear[38] = {1, 1, RALLY};
    assert(receive(MISSION_CLEAR_ALL, clear, PEER_SESSION));
    comm_gcs_signed_poll(clock_state.monotonic_us);
    list[2] = RALLY;
    assert(receive(MISSION_REQUEST_LIST, list, PEER_SESSION) && sent[0] == 0u);
    list[2] = FENCE;
    assert(receive(MISSION_REQUEST_LIST, list, PEER_SESSION) && sent[0] == 1u);
    list[2] = 0u;
    assert(receive(MISSION_REQUEST_LIST, list, PEER_SESSION) && sent[0] == 3u);

    uint8_t set_home[38] = {0};
    set_home[30] = set_home[31] = 1u;
    wire_u16(set_home + 28, 179u);
    wire_float(set_home, 1.0f);
    assert(receive(COMMAND_LONG, set_home, PEER_SESSION));
    assert(last_request.command_code == PRODUCT_CMD_SET_HOME && last_request.payload.valid_mask == 0u);
    const uint8_t last_sent_id = sent_id;
    tx_busy = true;
    finish(COMMAND_ACK_COMPLETED);
    assert(sent_id == last_sent_id);
    tx_busy = false;
    comm_gcs_signed_poll(clock_state.monotonic_us);
    assert(sent_id == COMMAND_ACK && sent[2] == 0u);
    mission = (MissionStatus){.header = {.boot_id = 1u, .time_epoch = 1u},
        .mission_id = 7u, .mission_epoch = 8u, .mission_state = MISSION_STATE_LOADED};

    uint8_t command[38] = {0};
    command[30] = command[31] = 1u;
    wire_u16(command + 28, MISSION_START);
    assert(!receive(COMMAND_LONG, command, 0u));
    assert(receive(COMMAND_LONG, command, PEER_SESSION));
    assert(last_request.command_code == PRODUCT_CMD_MISSION_START);
    assert(last_request.payload.mission_id == mission.mission_id &&
           last_request.payload.mission_epoch == mission.mission_epoch);
    finish(COMMAND_ACK_REJECTED);
    assert(sent_id == COMMAND_ACK && sent[2] == 2u);
    wire_u16(command + 28, RETURN);
    assert(receive(COMMAND_LONG, command, PEER_SESSION) && last_request.command_code == PRODUCT_CMD_RETURN);
    finish(COMMAND_ACK_ACCEPTED);
    assert(sent_id == COMMAND_ACK && sent[2] == 0u);
    wire_u16(command + 28, LAND);
    assert(receive(COMMAND_LONG, command, PEER_SESSION) && last_request.command_code == PRODUCT_CMD_LAND);
    finish(COMMAND_ACK_ACCEPTED);
    wire_u16(command + 28, ARM_DISARM);
    wire_float(command, 1.0f);
    wire_float(command + 4, 21196.0f);
    assert(!receive(COMMAND_LONG, command, PEER_SESSION) && last_request.command_code == PRODUCT_CMD_LAND);
    wire_float(command + 4, 0.0f);
    prearm_state = 0u;
    assert(receive(COMMAND_LONG, command, PEER_SESSION) && sent[2] == 2u && last_request.command_code == PRODUCT_CMD_LAND);
    prearm_state = PREARM_READY;
    assert(receive(COMMAND_LONG, command, PEER_SESSION) && last_request.command_code == PRODUCT_CMD_ARM);
    assert(last_request.payload.prearm_check_epoch == 9u);
    finish(COMMAND_ACK_ACCEPTED);
    wire_float(command, 0.0f);
    assert(receive(COMMAND_LONG, command, PEER_SESSION) && last_request.command_code == PRODUCT_CMD_DISARM);
    finish(COMMAND_ACK_ACCEPTED);
    wire_u16(command + 28, TAKEOFF);
    assert(!receive(COMMAND_LONG, command, PEER_SESSION));
    wire_float(command + 24, 5.0f);
    assert(receive(COMMAND_LONG, command, PEER_SESSION) && last_request.command_code == PRODUCT_CMD_TAKEOFF);
    assert(last_request.payload.requested_altitude_m == 5.0f);
    finish(COMMAND_ACK_ACCEPTED);
    wire_u16(command + 28, PAUSE_CONTINUE);
    assert(receive(COMMAND_LONG, command, PEER_SESSION) && last_request.command_code == PRODUCT_CMD_MISSION_PAUSE);
    assert(last_request.payload.mission_epoch == mission.mission_epoch);
    finish(COMMAND_ACK_ACCEPTED);
    wire_float(command, 1.0f);
    assert(receive(COMMAND_LONG, command, PEER_SESSION) && last_request.command_code == PRODUCT_CMD_MISSION_RESUME);
    finish(COMMAND_ACK_ACCEPTED);

    clear[2] = FENCE;
    assert(receive(MISSION_CLEAR_ALL, clear, PEER_SESSION) && runtime_data.gcs_fence.pending);
    assert(runtime_data.gcs_fence.count == 0u);
    runtime_data.gcs_fence.pending = false;
    comm_gcs_signed_poll(clock_state.monotonic_us);
    assert(sent_id == MISSION_ACK && sent[2] == 0u && sent[3] == FENCE);
    clear[2] = 0u;
    assert(!receive(MISSION_CLEAR_ALL, clear, 0u));
    arm_state = ARM_STATE_ARMED;
    assert(receive(MISSION_CLEAR_ALL, clear, PEER_SESSION) && sent_id == MISSION_ACK && sent[2] == 14u);
    arm_state = ARM_STATE_DISARMED;
    mission.mission_state = MISSION_STATE_RUNNING;
    assert(receive(MISSION_CLEAR_ALL, clear, PEER_SESSION) && sent_id == MISSION_ACK && sent[2] == 14u);
    mission.mission_state = MISSION_STATE_LOADED;
    assert(receive(MISSION_CLEAR_ALL, clear, PEER_SESSION));
    assert(last_request.command_code == PRODUCT_CMD_MISSION_CLEAR);
    finish(COMMAND_ACK_REJECTED);
    assert(sent_id == MISSION_ACK && sent[2] == 14u);
    assert(receive(MISSION_CLEAR_ALL, clear, PEER_SESSION));
    finish(COMMAND_ACK_COMPLETED);
    assert(sent_id == MISSION_ACK && sent[2] == 0u);
    assert(receive(MISSION_REQUEST_LIST, list, PEER_SESSION) && sent[0] == 0u);
    puts("Signed Flight command admission, per-type plans, and upload retries: PASS");
}
