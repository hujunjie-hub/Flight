#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "fms_contract/fms_contract.h"
#include "mavlink/mavlink_frame.h"
#include "runtime_internal.h"
#include "task_gcs_internal.h"
#include "telemetry_link/telemetry_link.h"

static ClockInstant clock_state = {.boot_id = 1u, .time_epoch = 1u, .monotonic_us = 1000000u};
static uint16_t arm_state = ARM_STATE_DISARMED;
static OperationRequest last_request;
static CommandAck decision;
static MissionStatus mission;
static uint8_t sent_id, sent[64];
static bool tx_busy;
enum { PEER_SESSION = 7u, MISSION_START = 300u, RETURN = 20u, LAND = 21u,
       MISSION_UNSUPPORTED = 3u };

Status clock_read(ClockInstant *clock) { *clock = clock_state; return STATUS_OK; }
int runtime_running(void) { return 1; }
int runtime_data_header_is_current(const ContractHeader *header, uint64_t now)
{ (void)header; return now == clock_state.monotonic_us; }
Status runtime_get_fms(FmsStateSnapshot *out, PreArmCheckResult *prearm)
{
    (void)prearm;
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
    last_request = *request;
    return STATUS_OK;
}
Status runtime_submit_mission(const MissionUploadCandidate *candidate, const OperationRequest *request)
{
    assert(candidate->mission.waypoint_count == 1u);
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
    /* One relative-altitude waypoint 5 m above home at the origin. */
    uint8_t count[38] = {1, 0, 1, 1};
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
    assert(receive(MISSION_COUNT, count, PEER_SESSION) && sent_id == MISSION_REQUEST_INT &&
           sent[0] == 0u && sent[2] == 1u);
    assert(last_request.request_id == 0u);
    assert(receive(MISSION_ITEM_INT, item, PEER_SESSION));
    finish(COMMAND_ACK_COMPLETED);
    assert(sent_id == MISSION_ACK && sent[2] == 0u);
    assert(receive(MISSION_REQUEST_LIST, list, PEER_SESSION) && sent_id == MISSION_COUNT && sent[0] == 1u);
    assert(receive(MISSION_REQUEST_INT, request, PEER_SESSION) && sent_id == MISSION_ITEM_INT &&
           sent[30] == 16u && sent[34] == 6u);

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
    wire_u16(command + 28, 400u);
    assert(!receive(COMMAND_LONG, command, PEER_SESSION) && last_request.command_code == PRODUCT_CMD_LAND);
    uint8_t clear[38] = {1, 1};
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
    puts("Waypoint upload/download and signed Home, clear, return and land commands: PASS");
}
