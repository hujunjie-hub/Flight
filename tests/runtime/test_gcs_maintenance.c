#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "calibration/sensor_calibration_service.h"
#include "fms_contract/fms_contract.h"
#include "mavlink/mavlink_frame.h"
#include "parameter_store.h"
#include "runtime_internal.h"
#include "task_comm.h"
#include "task_gcs_internal.h"
#include "telemetry_link/telemetry_link.h"

static uint64_t now_us = 1000000u;
static uint8_t arm_state = ARM_STATE_DISARMED;
static bool bench = true;
static bool current = true;
static uint8_t ack;
static unsigned resets;
static bool tx_idle = true;
static unsigned modes_received, version_received, current_mode_received;
static unsigned system_status_requests;
static unsigned heartbeat_reports, navigation_reports, diagnostic_reports, gps_reports;
static uint16_t mode_indexes_seen;
RuntimeData runtime_data;

bool runtime_bench_inhibit_active(void) { return bench; }
bool runtime_set_tuning_parameter(unsigned index, float value)
{
    return parameter_store_set(index, value);
}
Status runtime_get_fms(FmsStateSnapshot *fms, PreArmCheckResult *prearm)
{
    (void)prearm;
    fms->arm_state = arm_state;
    return STATUS_OK;
}
int runtime_data_header_is_current(const ContractHeader *header, uint64_t now)
{ assert(header && now == now_us); return current; }
Status clock_now_us(uint64_t *time) { *time = now_us; return STATUS_OK; }
int runtime_data_lock(rt_int32_t wait) { (void)wait; return 1; }
void runtime_data_unlock(void) {}
void rt_hw_cpu_reset(void) { ++resets; }
rt_base_t rt_hw_interrupt_disable(void) { return 0; }
void rt_hw_interrupt_enable(rt_base_t saved) { assert(saved == 0); }

void telemetry_link_send(uint32_t id, unsigned crc, const uint8_t *payload, unsigned size)
{
    if (id == COMMAND_ACK) {
        assert(size == 10u && payload[8] == 255u && payload[9] == 190u);
        ack = payload[2];
    } else if (id == 300u) {
        assert(crc == 217u && size == 22u && payload[0] == 200u &&
               payload[2] == 200u && payload[4] == 200u);
        ++version_received;
    } else if (id == 435u) {
        assert(crc == 134u && size == 46u && (payload[4] & 2u) &&
               payload[8] == 9u && payload[9] > 0u && payload[9] <= payload[8]);
        assert(payload[0] + 1u == payload[9]);
        mode_indexes_seen |= (uint16_t)(1u << (payload[9] - 1u));
        ++modes_received;
    } else if (id == 436u) {
        assert(crc == 193u && size == 9u && payload[0] == FLIGHT_MODE_POS_HOLD &&
               payload[4] == 0u && payload[8] == 1u);
        ++current_mode_received;
    }
}
bool telemetry_link_tx_idle(void) { return tx_idle; }
bool telemetry_link_request_rc_bind(void) { return false; }
void comm_gcs_reset_telemetry(void) {}
void comm_gcs_publish_standard_status(uint64_t now, bool periodic)
{
    assert(now == now_us);
    if (periodic)
        ++heartbeat_reports;
    else
        ++system_status_requests;
}
void comm_gcs_publish_standard_navigation(uint64_t now) { assert(now == now_us); ++navigation_reports; }
void comm_gcs_publish_flight_status(uint64_t now) { assert(now == now_us); ++diagnostic_reports; }
void comm_gcs_publish_raw_gps(uint64_t now) { assert(now == now_us); ++gps_reports; }
void comm_gcs_publish_event_telemetry(void) {}
bool comm_gcs_publish_magnetometer(void) { return false; }
bool comm_gcs_publish_geographic(bool home)
{
    return home && current;
}

#ifdef FLIGHT_GCS_SIGNING_ENABLED
bool comm_gcs_signed_receive(uint8_t id, const uint8_t *payload, uint8_t system, uint8_t component,
                             uint32_t session)
{
    (void)id;
    (void)payload;
    (void)system;
    (void)component;
    (void)session;
    return false;
}
void comm_gcs_signed_reset(void) {}
void comm_gcs_signed_poll(uint64_t time_us) { (void)time_us; }
void comm_gcs_signed_publish_mission(uint64_t time_us) { (void)time_us; }
#endif

static void command_with_parameter(uint16_t id, float parameter, float second, uint8_t expected)
{
    uint8_t payload[35] = {0};
    wire_float(payload, parameter);
    wire_float(payload + 4, second);
    wire_u16(payload + 28, id);
    payload[30] = 1u;
    ack = UINT8_MAX;
    comm_gcs_receive(COMMAND_LONG, payload, 255u, 190u, 0u);
    assert(ack == expected);
}

static void command(uint16_t id, float parameter, uint8_t expected)
{
    command_with_parameter(id, parameter, 0.0f, expected);
}

static void advance(void)
{
    now_us += 500000u;
    comm_gcs_publish(now_us);
}

static void set_rc_reversal(float value, uint32_t session)
{
    uint8_t payload[35] = {0};
    wire_float(payload, value);
    payload[4] = 1u;
    payload[5] = 1u;
    memcpy(payload + 6, "RC_REV_1", sizeof("RC_REV_1"));
    payload[22] = 9u;
    comm_gcs_receive(PARAM_SET, payload, 255u, 190u, session);
}

static void test_publication_restart(void)
{
    comm_gcs_reset();
    comm_gcs_publish(0u);
    assert(heartbeat_reports == 0u && diagnostic_reports == 0u);
    comm_gcs_publish(now_us);
    now_us += 250000u;
    comm_gcs_publish(now_us);
    assert(heartbeat_reports == 1u && diagnostic_reports == 2u);
    assert(navigation_reports == 1u && gps_reports == 1u);

    /* Runtime restarts within the same board boot and time keeps advancing. */
    comm_gcs_reset();
    ++now_us;
    comm_gcs_publish(now_us);
    assert(heartbeat_reports == 2u && diagnostic_reports == 3u);
    now_us += 50000u;
    comm_gcs_publish(now_us);
    assert(navigation_reports == 2u && gps_reports == 1u);
    now_us += 200000u;
    comm_gcs_publish(now_us);
    assert(gps_reports == 2u);
}

int main(void)
{
    enum { ACCEPTED = 0u, DENIED = 2u, CALIBRATE = 241u, REBOOT = 246u, ARM = 400u };
    const ProductControllerConfigPayload config = {0};
    parameter_store_init(&config);
    sensor_calibration_service_init();
    test_publication_restart();
    comm_gcs_reset();
    const int reversal = parameter_store_find_exposed("RC_REV_1");
    assert(reversal >= 0);
    command(512u, 242.0f, ACCEPTED);
    current = false;
    command(512u, 242.0f, 1u);
    current = true;
    command(512u, 300.0f, ACCEPTED);
    assert(version_received == 1u);
    command(512u, 1.0f, ACCEPTED);
    assert(system_status_requests == 1u);
    runtime_data.fms.flight_mode = FLIGHT_MODE_POS_HOLD;
    command(512u, 436.0f, ACCEPTED);
    assert(current_mode_received == 1u);
    current = false;
    command(512u, 436.0f, 1u);
    assert(current_mode_received == 1u);
    current = true;
    command_with_parameter(512u, 435.0f, NAN, DENIED);
    command_with_parameter(512u, 435.0f, 9.5f, DENIED);
    command_with_parameter(512u, 435.0f, 10.0f, DENIED);
    command_with_parameter(512u, 435.0f, 5.0f, ACCEPTED);
    tx_idle = false;
    advance();
    assert(modes_received == 0u);
    tx_idle = true;
    advance();
    assert(modes_received == 1u && mode_indexes_seen == (1u << 4));
    command(512u, 435.0f, ACCEPTED);
    for (unsigned i = 0; i < 9u; ++i) {
        advance();
        assert(modes_received == 2u + i);
    }
    assert(mode_indexes_seen == 0x1ffu);
    command(512u, 435.0f, ACCEPTED);
    comm_gcs_reset();
    advance();
    assert(modes_received == 10u);
    uint32_t trusted = 0u;
#ifdef FLIGHT_GCS_SIGNING_ENABLED
    set_rc_reversal(1.0f, 0u);
    assert(parameter_store_value((unsigned)reversal) == 0.0f);
    trusted = 17u;
#endif
    bench = false;
    command(CALIBRATE, 1.0f, DENIED);
    command(REBOOT, 1.0f, DENIED);
    set_rc_reversal(1.0f, trusted);
    assert(parameter_store_value((unsigned)reversal) == 0.0f);
    bench = true;
    set_rc_reversal(0.5f, trusted);
    assert(parameter_store_value((unsigned)reversal) == 0.0f);
    set_rc_reversal(1.0f, trusted);
    assert(parameter_store_value((unsigned)reversal) == 1.0f);
    command(REBOOT, 2.0f, DENIED);
    command(REBOOT, NAN, DENIED);
    command(ARM, 1.0f, DENIED);
    current = false;
    command(REBOOT, 1.0f, DENIED);
    current = true;
    command(CALIBRATE, 1.0f, ACCEPTED);
    command(REBOOT, 1.0f, ACCEPTED);
    arm_state = ARM_STATE_ARMED;
    advance();
    assert(resets == 0u);
    arm_state = ARM_STATE_DISARMED;
    command(REBOOT, 1.0f, ACCEPTED);
    comm_gcs_reset();
    advance();
    assert(resets == 0u);
    command(REBOOT, 1.0f, ACCEPTED);
    advance();
    assert(resets == 1u);
    puts("GCS publication restart, bench maintenance and deferred reboot recheck: PASS");
}
