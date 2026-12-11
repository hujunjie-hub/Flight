#define FLIGHT_SIM_UNIT_TEST 1
#include "../../applications/tasks/communication/task_sim.c"
#include "sim/hil_link.h"

#include <assert.h>
#include <stdio.h>

static uint8_t uart_rx[256];
static size_t uart_rx_size, uart_rx_read;
static unsigned received;
static mavlink_hil_frame_t parsed;
static sim_ingress_t staged;
static uint32_t rejected_imu;
static uint32_t repeated[SIM_SOURCE_COUNT];

const char *hil_serial_device_name(void) { return "test"; }
bool hil_serial_open(void) { return true; }
bool hil_serial_is_open(void) { return true; }
bool hil_serial_close(void) { return true; }
size_t hil_serial_read(uint8_t *buffer, size_t capacity)
{
    const size_t remaining = uart_rx_size - uart_rx_read;
    const size_t count = remaining < capacity ? remaining : capacity;
    memcpy(buffer, uart_rx + uart_rx_read, count);
    uart_rx_read += count;
    return count;
}
size_t hil_serial_write(const uint8_t *buffer, size_t size)
{
    (void)buffer;
    return size;
}

static bool accept_one(const mavlink_hil_frame_t *frame)
{
    parsed = *frame;
    ++received;
    return false;
}

static bool stage_one(const mavlink_hil_frame_t *frame)
{
    return sim_stage_frame(&staged, frame, &rejected_imu, repeated);
}

static void enqueue(uint8_t id, const uint8_t *payload, uint8_t length, uint8_t extra)
{
    const size_t encoded = wire_encode_full(id, extra, payload, length, (uint8_t)received,
                                           uart_rx + uart_rx_size, sizeof(uart_rx) - uart_rx_size);
    assert(encoded != 0u);
    uart_rx_size += encoded;
}

static void test_rx_partial_frame_at_capacity(void)
{
    mavlink_hil_rx_t rx = {0};
    mavlink_hil_frame_t frame;
    uint8_t wire[32];
    uint8_t input[MAVLINK_HIL_RX_CAPACITY] = {0};
    const size_t capacity = sizeof(input);
    const size_t first_size = mavlink_hil_build_heartbeat(1u, wire, sizeof(wire));
    const size_t prefix = 5u;
    assert(first_size > prefix);
    const size_t noise = capacity - first_size - prefix;
    memcpy(input + noise, wire, first_size);
    const size_t second_size = mavlink_hil_build_heartbeat(2u, wire, sizeof(wire));
    assert(second_size > prefix);
    memcpy(input + capacity - prefix, wire, prefix);

    assert(mavlink_hil_rx_feed(&rx, input, capacity) == capacity);
    assert(mavlink_hil_rx_feed(&rx, input, 1u) == 0u);
    assert(mavlink_hil_rx_next(&rx, &frame) && frame.sequence == 1u);
    assert(!mavlink_hil_rx_next(&rx, &frame));
    assert(mavlink_hil_rx_feed(&rx, wire + prefix, second_size - prefix) == second_size - prefix);
    assert(mavlink_hil_rx_next(&rx, &frame) && frame.sequence == 2u);
    assert(!mavlink_hil_rx_next(&rx, &frame));
    assert(rx.dropped == noise + 1u);

    /* A corrupt candidate in front of a complete frame must not consume it. */
    memcpy(input, wire, second_size);
    input[second_size - 1u] ^= 1u;
    memcpy(input + second_size, wire, second_size);
    assert(mavlink_hil_rx_feed(&rx, input, second_size * 2u) == second_size * 2u);
    assert(mavlink_hil_rx_next(&rx, &frame) && frame.sequence == 2u);
    assert(!mavlink_hil_rx_next(&rx, &frame));
    assert(rx.dropped == noise + 1u + second_size);
}

int main(void)
{
    test_rx_partial_frame_at_capacity();
    const sim_context_t context = {.boot_id = 2u, .time_epoch = 3u};
    uint8_t sensor_payload[65] = {0};
    wire_float(sensor_payload + 16u, -9.80665f);
    wire_float(sensor_payload + 32u, 0.32f);
    wire_float(sensor_payload + 40u, 0.29f);
    wire_float(sensor_payload + 44u, 1013.25f);
    wire_float(sensor_payload + 56u, NAN);
    wire_u32(sensor_payload + 60u, MAVLINK_HIL_SENSOR_IMU_MASK |
             MAVLINK_HIL_SENSOR_PRESSURE | MAVLINK_HIL_SENSOR_MAG_MASK);
    enqueue(MAVLINK_HIL_MSG_SENSOR, sensor_payload, 64u, 108u);
    sensor_payload[64] = 1u;
    enqueue(MAVLINK_HIL_MSG_SENSOR, sensor_payload, 65u, 108u);
    uint8_t gps_payload[39] = {0};
    wire_u16(gps_payload + 20u, 150u);
    wire_u16(gps_payload + 22u, 175u);
    gps_payload[34] = 3u;
    wire_u16(gps_payload + 37u, 36000u); /* yaw in the valid extension */
    enqueue(MAVLINK_HIL_MSG_GPS, gps_payload, 39u, 124u);

    mavlink_hil_sensor_t sensor;
    ImuSample imu;
    BaroSample baro;
    MagSample mag;
    hil_link_poll_receive(accept_one);
    assert(received == 1u && mavlink_hil_frame_is_sensor(&parsed));
    mavlink_hil_decode_sensor(&parsed, &sensor);
    assert(sim_make_imu(&sensor, &context, 1u, 1000000u, &imu));
    assert(imu.sample_sequence == 1u && imu.header.boot_id == 2u);
    assert((imu.quality_flags & IMU_Q_TEMP_VALID) == 0u && isfinite(imu.temperature_c));
    sim_imu_model_t model = {0};
    sim_imu_model_store(&model, &imu, 1000000u);
    ImuSample held;
    assert(sim_imu_model_take(&model, 1000190u, 10u, &held));
    assert(held.header.timestamp_sample_us == 1000000u && held.sample_sequence == 10u);
    assert(!sim_imu_model_take(&model, 1000999u, 11u, &held));
    assert(sim_imu_model_take(&model, 1002090u, 11u, &held));
    assert(held.header.timestamp_sample_us == 1001000u && held.header.sequence == 11u);
    assert(sim_imu_model_take(&model, 1002090u, 12u, &held));
    assert(held.header.timestamp_sample_us == 1002000u && held.header.timestamp_publish_us == 1002090u);
    assert((held.header.timestamp_flags & TIMESTAMP_FLAG_PIPELINE_CORRECTED) != 0u);
    assert(held.gyro_frd_radps[0] == imu.gyro_frd_radps[0]);
    assert(!sim_imu_model_take(&model, 1009001u, 13u, &held));
    assert(!sim_imu_model_live(&model, 1009001u));
    sim_imu_model_store(&model, &imu, 1010000u);
    assert(sim_imu_model_live(&model, 1029999u));
    assert(!sim_imu_model_take(&model, 1030000u, 13u, &held));
    assert(!sim_imu_model_live(&model, 1030000u));
    assert(sim_make_baro(&sensor, &context, 2u, 1000000u, &baro));
    assert(fabsf(baro.altitude_m) < 0.01f);
    assert(sim_make_mag(&sensor, &context, 3u, 1000000u, &mag));
    assert(fabsf(mag.field_frd_ut[0] - 32.0f) < 0.01f);

    sensor.fields_updated = MAVLINK_HIL_SENSOR_PRESSURE;
    assert(!sim_make_imu(&sensor, &context, 1u, 1000000u, &imu));
    assert(sim_make_baro(&sensor, &context, 2u, 1000000u, &baro));
    assert(!sim_make_mag(&sensor, &context, 3u, 1000000u, &mag));
    sensor.fields_updated = MAVLINK_HIL_SENSOR_IMU_MASK | MAVLINK_HIL_SENSOR_RESET;
    assert(!sim_make_imu(&sensor, &context, 1u, 1000000u, &imu));

    hil_link_poll_receive(accept_one);
    assert(received == 2u && mavlink_hil_frame_is_sensor(&parsed));
    mavlink_hil_decode_sensor(&parsed, &sensor);
    assert(sensor.sensor_id == 1u);
    assert(!sim_make_imu(&sensor, &context, 1u, 1000000u, &imu));

    hil_link_poll_receive(accept_one);
    assert(received == 3u && mavlink_hil_frame_is_gps(&parsed));
    mavlink_hil_gps_t gps;
    GnssSample sample;
    mavlink_hil_decode_gps(&parsed, &gps);
    assert(sim_make_gnss(&gps, &context, 4u, 1000000u, &sample));
    assert(sample.header.valid_until_us == 1050000u);
    gps.gps_id = 1u;
    assert(!sim_make_gnss(&gps, &context, 4u, 1000000u, &sample));
    assert(hil_link_stats().discarded_bytes == 0u && uart_rx_size == uart_rx_read);

    /* Two pressure-only frames in one serial burst must each reach M2 in order. */
    uart_rx_size = uart_rx_read = 0u;
    wire_u32(sensor_payload + 60u, MAVLINK_HIL_SENSOR_PRESSURE);
    wire_float(sensor_payload + 44u, 1001.0f);
    enqueue(MAVLINK_HIL_MSG_SENSOR, sensor_payload, 64u, 108u);
    wire_float(sensor_payload + 44u, 1002.0f);
    enqueue(MAVLINK_HIL_MSG_SENSOR, sensor_payload, 64u, 108u);
    enqueue(MAVLINK_HIL_MSG_GPS, gps_payload, 39u, 124u);
    hil_link_poll_receive(stage_one);
    assert(staged.pending == SIM_INPUT_BARO && staged.sensor.abs_pressure_hpa == 1001.0f);
    staged.pending = 0u;
    hil_link_poll_receive(stage_one);
    assert(staged.pending == SIM_INPUT_BARO && staged.sensor.abs_pressure_hpa == 1002.0f);
    staged.pending = 0u;
    hil_link_poll_receive(stage_one);
    assert(staged.pending == SIM_INPUT_GNSS && staged.gps.fix_type == 3u);
    assert(hil_link_stats().discarded_bytes == 0u && uart_rx_size == uart_rx_read);

    /* The wire can repeat a complete, valid GPS frame. It retains its old epoch. */
    staged.pending = 0u;
    uart_rx_size = uart_rx_read = 0u;
    staged.last_wire_time_us[SIM_GNSS] = 5000u;
    wire_u64(gps_payload, 5000u);
    enqueue(MAVLINK_HIL_MSG_GPS, gps_payload, 39u, 124u);
    wire_u64(gps_payload, 6000u);
    enqueue(MAVLINK_HIL_MSG_GPS, gps_payload, 39u, 124u);
    hil_link_poll_receive(stage_one);
    assert(repeated[SIM_GNSS] == 1u);
    assert(staged.pending == SIM_INPUT_GNSS && staged.gps.sim_time_us == 6000u);

    staged.pending = 0u;
    uart_rx_size = uart_rx_read = 0u;
    wire_u32(sensor_payload + 60u, MAVLINK_HIL_SENSOR_RESET);
    enqueue(MAVLINK_HIL_MSG_SENSOR, sensor_payload, 64u, 108u);
    enqueue(MAVLINK_HIL_MSG_GPS, gps_payload, 39u, 124u);
    hil_link_poll_receive(stage_one);
    assert(staged.reset_received && staged.pending == 0u);
    hil_link_poll_receive(stage_one);
    assert(staged.pending == 0u && rejected_imu == 0u);

    assert(sim_normalize_thrust(5.0f, 0.0f, 10.0f) == 0.5f);
    ActuatorCommitReceipt receipt = {
        .header = {.message_type = MSG_ACTUATOR_COMMIT_RECEIPT, .boot_id = 7u, .time_epoch = 1u},
        .result_code = ACTUATOR_RECEIPT_COMMITTED, .applied_control_sequence = 5u,
        .permit_epoch = 4u, .output_policy_id = 2u, .committed_demand.valid_mask = 15u,
        .estimated_apply_time_us = 1000000u, .receipt_expires_at_us = 1005000u,
    };
    ActuationPermit permit = {
        .header = {.boot_id = 7u, .time_epoch = 1u},
        .permit_flags = PERMIT_SCOPE_CONTROL_ACTIVE, .permit_epoch = 4u, .output_policy_id = 2u,
        .permit_expires_at_us = 1010000u,
    };
    assert(sim_receipt_valid(&receipt, &permit, 1001000u));
    assert(!sim_receipt_valid(&receipt, &permit, 999999u));
    assert(!sim_receipt_valid(&receipt, &permit, 1005000u));
    ++permit.permit_epoch;
    assert(!sim_receipt_valid(&receipt, &permit, 1001000u));
    --permit.permit_epoch;
    permit.permit_flags = PERMIT_FLAG_REVOKED;
    assert(!sim_receipt_valid(&receipt, &permit, 1001000u));
    puts("MAVLink HIL ordered bursts, extensions and sensor validity: PASS");
    return 0;
}
