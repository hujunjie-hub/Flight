#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <rtdevice.h>
#include "task_comm.h"
#include "runtime_internal.h"
#include "parameter_store.h"
#include "mavlink/fcu_mavlink_layout.h"
#include "telemetry/elrs/elrs.h"
#include "telemetry_link/telemetry_link.h"

static struct rt_device uart;
static uint8_t input_bytes[64];
static size_t input_size;
static uint64_t now_us = 1000000u;
static uint16_t raw[16];
static OperatorInput operator_view;
static CommunicationLinkStatus link_view;
static bool operator_present;
static uint8_t standard_rc_count;
static unsigned standard_rc_reports;

static uint8_t crc8(const uint8_t *bytes, size_t size)
{
    uint8_t crc = 0u;
    for (size_t i = 0u; i < size; ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0u; bit < 8u; ++bit)
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80u) ? 0xd5u : 0u));
    }
    return crc;
}

static void frame(uint8_t type, const uint8_t *payload, size_t size)
{
    assert(!input_size && size + 4u <= sizeof(input_bytes));
    input_bytes[0] = 0xc8u;
    input_bytes[1] = (uint8_t)(size + 2u);
    input_bytes[2] = type;
    memcpy(input_bytes + 3, payload, size);
    input_bytes[3 + size] = crc8(input_bytes + 2, size + 1u);
    input_size = size + 4u;
}

static void statistics(uint8_t lq)
{
    const uint8_t payload[10] = {0u, 0u, lq};
    frame(0x14u, payload, sizeof(payload));
    comm_rc_poll();
}
static void sticks(void)
{
    uint8_t packed[22] = {0};
    for (unsigned i = 0; i < 16u; ++i)
        for (unsigned bit = 0; bit < 11u; ++bit)
            if (raw[i] & (1u << bit)) {
                const unsigned offset = i * 11u + bit;
                packed[offset / 8u] |= (uint8_t)(1u << (offset % 8u));
            }
    frame(0x16u, packed, sizeof(packed));
    comm_rc_poll();
}
static void hold_sticks(unsigned cycles)
{
    for (unsigned i = 0; i < cycles; ++i) {
        now_us += 20000u;
        sticks();
    }
}

rt_device_t rt_device_find(const char *name) { assert(name); return &uart; }
rt_err_t rt_device_control(rt_device_t device, int command, void *arg)
{
    assert(device == &uart && command == RT_SERIAL_CTRL_GET_CONFIG);
    ((struct serial_configure *)arg)->baud_rate = 115200u;
    return RT_EOK;
}
rt_err_t rt_device_open(rt_device_t device, int flags)
{
    assert(device == &uart && flags && !device->ref_count);
    ++device->ref_count;
    return RT_EOK;
}
rt_err_t rt_device_close(rt_device_t device)
{
    assert(device == &uart && device->ref_count == 1u);
    --device->ref_count;
    return RT_EOK;
}
rt_ssize_t rt_device_read(rt_device_t device, int position, void *buffer, size_t capacity)
{
    assert(device == &uart && position == 0 && input_size <= capacity);
    const size_t size = input_size;
    memcpy(buffer, input_bytes, size);
    input_size = 0u;
    return (rt_ssize_t)size;
}
rt_tick_t rt_tick_get(void) { return (rt_tick_t)(now_us / 1000u); }
rt_tick_t rt_tick_from_millisecond(rt_int32_t ms) { return (rt_tick_t)ms; }
Status clock_read(ClockInstant *clock)
{
    *clock = (ClockInstant){.boot_id = 1u, .time_epoch = 1u, .monotonic_us = now_us};
    return STATUS_OK;
}
void sensor_calibration_feed_rc(const uint16_t channels[16], uint64_t time)
{ assert(channels[0] == raw[0] && time == now_us); }
uint32_t telemetry_link_poll_rc_channels(uint16_t channels[16], uint8_t *quality)
{ return elrs_poll_channels(channels, quality); }
int16_t telemetry_link_rc_rssi_dbm(void)
{ return (int16_t)-32768; }
void telemetry_link_send(uint32_t id, unsigned crc_extra, const uint8_t *payload, unsigned length)
{
    (void)crc_extra;
    if (id == RC_CHANNELS) {
        assert(length == 42u);
        standard_rc_count = payload[40];
        ++standard_rc_reports;
    }
}
Status clock_now_us(uint64_t *out)
{
    *out = now_us;
    return STATUS_OK;
}
void runtime_data_publish_native_rc(const OperatorInput *input, const CommunicationLinkStatus *link)
{
    operator_present = input != NULL;
    if (input)
        operator_view = *input;
    link_view = *link;
}

static void set(const char *name, float value)
{
    const int index = parameter_store_find(name);
    assert(index >= 0 && parameter_store_store((unsigned)index, value));
}

int main(void)
{
    const ProductControllerConfigPayload config = {0};
    parameter_store_init(&config);
    set("RC_MODE_CH", 5.0f);
    set("RC_MODE_6", 2.0f);
    for (unsigned i = 0u; i < 16u; ++i)
        raw[i] = 992u;
    raw[2] = 172u;
    raw[4] = 1811u;
    comm_rc_reset();

    statistics(100u);
    assert(elrs_channel_frames() == 0u && !operator_present);
    sticks();
    assert(elrs_channel_frames() == 1u && !operator_present);
    set("RC_CAL_OK", 1.0f);
    set("RC_REV_1", 1.0f);
    raw[0] = 1811u;
    hold_sticks(10u);
    assert(operator_present && operator_view.payload.roll_norm == -1.0f);
    assert(operator_view.payload.throttle_norm == 0.0f);
    assert(operator_view.header.timestamp_quality == TIMESTAMP_QUALITY_RECEIVE_TIME_ESTIMATED);
    assert(!(operator_view.payload.mode_switch_bits & PRODUCT_MODE_TAKEOVER_EDGE));

    raw[4] = 172u;
    hold_sticks(10u);
    statistics(100u);
    raw[4] = 1811u;
    hold_sticks(1u);
    assert(!(operator_view.payload.mode_switch_bits & PRODUCT_MODE_TAKEOVER_EDGE));
    hold_sticks(8u);
    assert(operator_view.payload.mode_switch_bits ==
        (2u | PRODUCT_MODE_SWITCH_MAPPED | PRODUCT_MODE_TAKEOVER_EDGE));

    const uint64_t valid_at = link_view.last_valid_frame_us;
    const uint32_t frames = elrs_channel_frames();
    now_us += 60000u;
    statistics(100u);
    assert(elrs_channel_frames() == frames);
    assert(!operator_present && link_view.link_state == LINK_STATE_LOST &&
           link_view.last_valid_frame_us == valid_at);
    hold_sticks(10u);
    assert(operator_present && !(operator_view.payload.mode_switch_bits & PRODUCT_MODE_TAKEOVER_EDGE));
    uint8_t status[FCU_RC_INPUT_STATUS_LEN] = {0};
    comm_rc_publish_status(status);
    assert(standard_rc_count == 16u && status[FCU_RC_INPUT_STATUS_LINK_STATE] == LINK_STATE_HEALTHY);
    statistics(0u);
    assert(!operator_present);
    comm_rc_publish_status(status);
    assert(standard_rc_count == 0u && status[FCU_RC_INPUT_STATUS_LINK_STATE] == LINK_STATE_LOST &&
           status[FCU_RC_INPUT_STATUS_RECEIVER_FAILSAFE] == 1u);
    sticks();
    assert(!operator_present);
    statistics(100u);
    hold_sticks(26u);
    assert(!operator_present && link_view.link_state == LINK_STATE_LOST);
    statistics(100u);
    assert(elrs_rssi_dbm() != ELRS_RSSI_UNKNOWN);
    sticks();
    comm_rc_publish_status(status);
    assert(standard_rc_count == 16u);
    const unsigned reports_before_restart = standard_rc_reports;
    assert(elrs_close() && uart.ref_count == 0u);
    comm_rc_reset();
    comm_rc_publish_status(status);
    assert(standard_rc_reports == reports_before_restart);
    assert(status[FCU_RC_INPUT_STATUS_LINK_STATE] == LINK_STATE_UNKNOWN);
    assert(elrs_rssi_dbm() == ELRS_RSSI_UNKNOWN && elrs_close());
    assert(elrs_open() && uart.ref_count == 1u);
    uint16_t channels[16];
    uint8_t quality = 100u;
    assert(elrs_poll_channels(channels, &quality) == 0u && quality == 0u && channels[0] == 0u);
    assert(elrs_close() && uart.ref_count == 0u);
    puts("Native RC: calibration, takeover, link loss, and session reopen PASS");
}
