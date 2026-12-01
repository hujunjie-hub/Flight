#define FLIGHT_SIM_UNIT_TEST 1
#include "../../applications/tasks/communication/task_sim.c"
#include "sim/hil_link.h"

#include <assert.h>
#include <stdio.h>

static uint8_t uart_rx[256];
static size_t uart_rx_size, uart_rx_read;
static unsigned received;
static mavlink_hil_frame_t parsed;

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

static void enqueue(uint8_t id, const uint8_t *payload, uint8_t length, uint8_t extra)
{
    assert(uart_rx_size + 12u + length <= sizeof(uart_rx));
    uint8_t *wire = uart_rx + uart_rx_size;
    wire[0] = MAVLINK_V2_MAGIC;
    wire[1] = length;
    wire[4] = (uint8_t)received;
    wire[5] = 1u;
    wire[6] = 1u;
    wire[7] = id;
    memcpy(wire + 10u, payload, length);
    uint16_t crc = 0xffffu;
    for (unsigned i = 1; i < 10u + length; ++i)
        crc = mavlink_crc_accumulate(crc, wire[i]);
    crc = mavlink_crc_accumulate(crc, extra);
    wire_u16(wire + 10u + length, crc);
    uart_rx_size += 12u + length;
}

int main(void)
{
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
