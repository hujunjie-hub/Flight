#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "fms_contract/fms_contract.h"
#include "mavlink/mavlink_frame.h"
#include "runtime_internal.h"
#include "task_gcs_internal.h"
#include "telemetry_link/telemetry_link.h"

static ClockInstant clock_state = {.boot_id = 1u, .time_epoch = 1u, .monotonic_us = 1000000u};
static uint32_t origin_epoch = 1u;
static OperationRequest last_request;
static MissionUploadCandidate last_mission;
static CommandAck decision;
static MissionStatus mission;
static uint8_t sent_id, sent[64];
static bool tx_busy;
enum { PEER_SESSION = 7u, MISSION_START = 300u, RETURN = 20u, LAND = 21u,
       WAYPOINT = 16u, AVOIDANCE_WAYPOINT = 31000u, MISSION_UNSUPPORTED = 3u };

Status clock_read(ClockInstant *clock) { *clock = clock_state; return STATUS_OK; }
int runtime_data_header_is_current(const ContractHeader *header, uint64_t now)
{ (void)header; return now == clock_state.monotonic_us; }
Status runtime_get_fms(FmsStateSnapshot *out, PreArmCheckResult *prearm)
{
    (void)prearm;
    *out = (FmsStateSnapshot){.arm_state = ARM_STATE_DISARMED};
    return STATUS_OK;
}
Status runtime_get_gcs_navigation(NavigationSnapshot *out, NavigationCapability *capability,
                                  NavigationOriginSnapshot *origin)
{
    const uint32_t position = NAV_VALID_HORIZONTAL_POSITION | NAV_VALID_VERTICAL_POSITION;
    *out = (NavigationSnapshot){.state_epoch = origin_epoch, .origin_id = 2u,
                                .core = {.valid_mask = position, .position_ned_m = {0, 0, -1}}};
    *capability = (NavigationCapability){.capability_mask = position};
    *origin = (NavigationOriginSnapshot){.state_epoch = origin_epoch, .origin_id = 2u, .valid_mask = 3u,
        .latitude_deg = 31.2, .longitude_deg = 121.5, .local_radius_limit_m = 200.0f};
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
    assert(candidate->source_session_id == request->source_session_id);
    assert(candidate->mission.mission_id == request->payload.mission_id);
    assert(candidate->transaction_id == request->payload.mission_transaction_id);
    last_mission = *candidate;
    return runtime_submit_operation_request(request);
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
    uint8_t count[38] = {1, 0, 1, 1};
    uint8_t item[38] = {0};
    wire_u32(item + 16, 312000050u);
    wire_u32(item + 20, 1215000000u);
    wire_float(item + 24, 3.0f);
    wire_u16(item + 30, 16u);
    item[32] = item[33] = item[36] = 1u;
    item[34] = 6u;
    comm_gcs_signed_reset();
    assert(!receive(MISSION_COUNT, count, 0u) && sent_id == 0u);
    assert(receive(MISSION_COUNT, count, PEER_SESSION) && sent_id == MISSION_REQUEST_INT);
    wire_u16(item + 28, 1u);
    assert(receive(MISSION_ITEM_INT, item, PEER_SESSION) && sent_id == MISSION_REQUEST_INT);
    assert(last_request.request_id == 0u);
    wire_u16(item + 28, 0u);
    origin_epoch++;
    assert(receive(MISSION_ITEM_INT, item, PEER_SESSION) && sent_id == MISSION_ACK && sent[2] == 14u);
    assert(last_request.request_id == 0u);
    assert(receive(MISSION_COUNT, count, PEER_SESSION) && sent_id == MISSION_REQUEST_INT);
    assert(receive(MISSION_ITEM_INT, item, PEER_SESSION));
    assert(last_request.command_code == PRODUCT_CMD_MISSION_COMMIT && sent_id == MISSION_REQUEST_INT);
    assert(last_mission.mission.waypoints[0].position_ned_m[0] > 0.5f);
    assert(last_mission.mission.waypoints[0].position_ned_m[2] == -4.0f);
    mission = (MissionStatus){.mission_id = last_mission.mission.mission_id, .mission_epoch = 8u};
    tx_busy = true;
    finish(COMMAND_ACK_COMPLETED);
    assert(sent_id == MISSION_REQUEST_INT);
    tx_busy = false;
    comm_gcs_signed_poll(clock_state.monotonic_us);
    assert(sent_id == MISSION_ACK && sent[2] == 0u);
    sent_id = 0u;
    assert(receive(MISSION_ITEM_INT, item, PEER_SESSION) && sent_id == MISSION_ACK && sent[2] == 0u);
    uint8_t list[38] = {1, 1};
    assert(receive(MISSION_REQUEST_LIST, list, PEER_SESSION) && sent_id == MISSION_COUNT && sent[0] == 1u);
    uint8_t fetch[38] = {0, 0, 1, 1};
    assert(receive(MISSION_REQUEST_INT, fetch, PEER_SESSION) && sent_id == MISSION_ITEM_INT && sent[32] == 255u);
    assert(last_mission.mission.flags == 0u);

    const uint32_t ordinary_mission = mission.mission_id;
    wire_u16(item + 30, AVOIDANCE_WAYPOINT);
    assert(receive(MISSION_COUNT, count, PEER_SESSION) && sent_id == MISSION_REQUEST_INT);
    assert(!receive(MISSION_ITEM_INT, item, 0u));
    assert(receive(MISSION_ITEM_INT, item, PEER_SESSION));
#ifdef FLIGHT_M5_HOST_PLANNER
    assert(last_mission.mission.mission_id != ordinary_mission);
    assert(last_mission.mission.flags == PRODUCT_MISSION_REQUIRES_OBSTACLE_AVOIDANCE);
    mission.mission_id = last_mission.mission.mission_id;
    mission.mission_epoch++;
    finish(COMMAND_ACK_COMPLETED);
    assert(sent_id == MISSION_ACK && sent[2] == 0u);
    assert(receive(MISSION_REQUEST_INT, fetch, PEER_SESSION) && sent_id == MISSION_ITEM_INT);
    assert(sent[30] == (AVOIDANCE_WAYPOINT & 255u) && sent[31] == AVOIDANCE_WAYPOINT >> 8);

    const uint32_t committed_avoidance = mission.mission_id;
    count[0] = 2u;
    assert(receive(MISSION_COUNT, count, PEER_SESSION) && sent_id == MISSION_REQUEST_INT);
    assert(receive(MISSION_ITEM_INT, item, PEER_SESSION) && sent_id == MISSION_REQUEST_INT && sent[0] == 1u);
    wire_u16(item + 28, 1u);
    wire_u16(item + 30, WAYPOINT);
    assert(receive(MISSION_ITEM_INT, item, PEER_SESSION) && sent_id == MISSION_ACK &&
           sent[2] == MISSION_UNSUPPORTED);
    assert(last_mission.mission.mission_id == committed_avoidance);
#else
    assert(sent_id == MISSION_ACK && sent[2] == MISSION_UNSUPPORTED);
    assert(last_mission.mission.mission_id == ordinary_mission && last_mission.mission.flags == 0u);
#endif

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
    puts("Signed ground mission transaction, readback and M4 command-result routing: PASS");
}
