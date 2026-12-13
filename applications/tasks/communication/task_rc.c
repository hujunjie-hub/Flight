#include "task_comm.h"
#include "calibration/sensor_calibration_service.h"
#include "mavlink/fcu_mavlink_layout.h"
#include "mavlink/mavlink_frame.h"
#include "messages/common_messages.h"
#include "messages/message_ids.h"
#include "runtime_internal.h"
#include "parameter_store.h"
#include "telemetry_link/telemetry_link.h"
#include <rtthread.h>
#include <math.h>
#include <string.h>

/* CRSF raw channel range is 172..1811 (11 bit), centre 992. */
enum {
    CRSF_RAW_MIN = 172,
    CRSF_RAW_MAX = 1811,
    CRSF_RAW_CENTER = 992,
    RC_LINK_TIMEOUT_US = 500000,
    RC_CHANNELS_CRC = 118,
};

static uint32_t received_frames;
static uint16_t channels[16];
static uint64_t last_frame_us;
static uint8_t link_quality;
static bool received_frame;
static bool standard_rc_was_fresh;

#ifdef FLIGHT_NATIVE_RC_INPUT
enum { RC_INPUT_TTL_US = 60000, RC_SWITCH_STABLE_US = 150000 };
static struct {
    uint32_t candidate_bits;
    uint32_t stable_bits;
    uint64_t candidate_since_us;
    bool initialized;
    bool neutral_confirmed;
    bool takeover;
} rc_switch;
static uint64_t rc_boot_id;
static uint32_t rc_time_epoch;
static unsigned rc_calibration_ok;
static unsigned rc_axis_limits[4][4];

static bool calibrated_axes(const uint16_t raw[16], float out[4])
{
    if (parameter_store_value(rc_calibration_ok) != 1.0f)
        return false;
    for (unsigned i = 0u; i < 4u; ++i) {
        const float low = parameter_store_value(rc_axis_limits[i][0]);
        const float high = parameter_store_value(rc_axis_limits[i][1]);
        const float trim = parameter_store_value(rc_axis_limits[i][2]);
        const float reverse = parameter_store_value(rc_axis_limits[i][3]);
        if (!isfinite(low) || !isfinite(high) || !isfinite(trim) ||
            low < 0.0f || high > 2047.0f || high - low < 300.0f ||
            (reverse != 0.0f && reverse != 1.0f))
            return false;
        const float value = fminf(high, fmaxf(low, (float)raw[i]));
        if (i == 2u) {
            const float throttle = (value - low) / (high - low);
            out[i] = reverse != 0.0f ? 1.0f - throttle : throttle;
        } else {
            if (trim <= low || trim >= high)
                return false;
            const float axis = (value - trim) / (value < trim ? trim - low : high - trim);
            out[i] = reverse != 0.0f ? -axis : axis;
        }
    }
    return true;
}

static uint32_t stable_mode(uint32_t bits, uint64_t now)
{
    const uint32_t mode = bits & PRODUCT_MODE_SWITCH_MASK;
    if (!rc_switch.initialized || bits != rc_switch.candidate_bits) {
        rc_switch.initialized = true;
        rc_switch.candidate_bits = bits;
        rc_switch.candidate_since_us = now;
    }
    if (bits != rc_switch.stable_bits && now - rc_switch.candidate_since_us >= RC_SWITCH_STABLE_US) {
        rc_switch.stable_bits = bits;
        rc_switch.takeover = false;
        if ((bits & PRODUCT_MODE_SWITCH_MAPPED) == 0u) {
            rc_switch.neutral_confirmed = false;
        } else if (mode == 0u) {
            rc_switch.neutral_confirmed = true;
        } else if (mode <= 4u) {
            rc_switch.takeover = rc_switch.neutral_confirmed;
            rc_switch.neutral_confirmed = false;
        }
    }
    return rc_switch.stable_bits | (rc_switch.takeover ? PRODUCT_MODE_TAKEOVER_EDGE : 0u);
}

static void publish_native_rc(const ClockInstant *clock, uint64_t frame_age, bool new_frame)
{
    const uint64_t now = clock->monotonic_us;
    const bool fresh = frame_age < RC_INPUT_TTL_US && link_quality != 0u;
    float axes[4];
    const bool usable = fresh && calibrated_axes(channels, axes);
    if (!usable)
        memset(&rc_switch, 0, sizeof(rc_switch));
    if (usable && !new_frame)
        return;

    const uint64_t sample = usable ? last_frame_us : now;
    const ContractHeader header = {
        .schema_major = CONTRACT_SCHEMA_MAJOR, .schema_minor = CONTRACT_SCHEMA_MINOR,
        .source_id = SOURCE_RC, .profile_id = PRODUCT_PROFILE_ID,
        .sequence = received_frames, .frame_id = FRAME_LOCAL_NED,
        .boot_id = clock->boot_id, .time_epoch = clock->time_epoch,
        .clock_domain_id = CLOCK_DOMAIN_FCU_MONOTONIC,
        .timestamp_sample_us = sample, .timestamp_publish_us = now,
        .valid_until_us = sample + RC_INPUT_TTL_US,
        .timestamp_quality = TIMESTAMP_QUALITY_RECEIVE_TIME_ESTIMATED,
        .validity_flags = VALIDITY_PAYLOAD_VALID | VALIDITY_TIME_VALID
    };
    CommunicationLinkStatus link = {
        .header = header, .link_kind = LINK_KIND_RC, .link_instance_id = 1u,
        .link_state = usable ? LINK_STATE_HEALTHY :
            (fresh ? LINK_STATE_INITIALIZING : LINK_STATE_LOST),
        .last_valid_frame_us = received_frame ? last_frame_us : 0u,
        .last_rx_us = received_frame ? last_frame_us : 0u,
        .link_quality_permille = (uint16_t)link_quality * 10u,
        .valid_frame_count = received_frames
    };
    link.header.message_type = MSG_COMMUNICATION_LINK_STATUS;
    const int16_t rssi = telemetry_link_rc_rssi_dbm();
    if (rssi != TELEMETRY_LINK_RSSI_UNKNOWN) {
        link.rssi_dbm = rssi;
        link.header.validity_flags |= VALIDITY_RSSI_VALID;
    }
    if (link_quality != 0u) {
        link.header.validity_flags |= VALIDITY_LQ_VALID;
        /* CRSF link quality is the percentage of received frames. */
        link.packet_loss_ppm = (uint32_t)(100u - link_quality) * 10000u;
        link.header.validity_flags |= VALIDITY_LOSS_VALID;
    }
    if (!usable) {
        runtime_data_publish_native_rc(NULL, &link);
        return;
    }

    OperatorInput input = {
        .header = header, .input_layout_id = PRODUCT_OPERATOR_INPUT_LAYOUT_ID,
        .valid_axis_mask = PRODUCT_AXIS_VALID_ROLL | PRODUCT_AXIS_VALID_PITCH |
                           PRODUCT_AXIS_VALID_YAW | PRODUCT_AXIS_VALID_THROTTLE,
        .payload = {.roll_norm = axes[0], .pitch_norm = axes[1],
                    .throttle_norm = axes[2], .yaw_norm = axes[3],
                    .mode_switch_bits = stable_mode(comm_rc_mapped_mode(channels), now)}
    };
    input.header.message_type = MSG_OPERATOR_INPUT;
    runtime_data_publish_native_rc(&input, &link);
}
#endif

void comm_rc_reset(void)
{
    received_frames = 0u;
    last_frame_us = 0u;
    link_quality = 0u;
    received_frame = false;
    standard_rc_was_fresh = false;
#ifdef FLIGHT_NATIVE_RC_INPUT
    static const char *const names[4][4] = {
        {"RC_MIN_1", "RC_MAX_1", "RC_TRIM_1", "RC_REV_1"},
        {"RC_MIN_2", "RC_MAX_2", "RC_TRIM_2", "RC_REV_2"},
        {"RC_MIN_3", "RC_MAX_3", "RC_TRIM_3", "RC_REV_3"},
        {"RC_MIN_4", "RC_MAX_4", "RC_TRIM_4", "RC_REV_4"}
    };
    memset(&rc_switch, 0, sizeof(rc_switch));
    rc_boot_id = 0u;
    rc_time_epoch = 0u;
    rc_calibration_ok = (unsigned)parameter_store_find("RC_CAL_OK");
    for (unsigned axis = 0u; axis < 4u; ++axis)
        for (unsigned limit = 0u; limit < 4u; ++limit)
            rc_axis_limits[axis][limit] = (unsigned)parameter_store_find(names[axis][limit]);
#endif
}

static uint64_t rc_frame_age_us(uint64_t now_us)
{
    if (!received_frame || now_us < last_frame_us)
        return UINT64_MAX;
    return now_us - last_frame_us;
}

void comm_rc_poll(void)
{
    uint16_t latest[16];
    uint8_t quality = 0;
    const uint32_t frames = telemetry_link_poll_rc_channels(latest, &quality);
    ClockInstant clock;
    if (clock_read(&clock) != STATUS_OK)
        return;
    const uint64_t now_us = clock.monotonic_us;
#ifdef FLIGHT_NATIVE_RC_INPUT
    if (clock.boot_id != rc_boot_id || clock.time_epoch != rc_time_epoch) {
        rc_boot_id = clock.boot_id;
        rc_time_epoch = clock.time_epoch;
        received_frame = false;
    }
    if (rc_frame_age_us(now_us) >= RC_INPUT_TTL_US)
        memset(&rc_switch, 0, sizeof(rc_switch));
#endif
    if (frames) {
        memcpy(channels, latest, sizeof(channels));
        last_frame_us = now_us;
        received_frame = true;
        received_frames += frames;
        if (quality != 0u)
            sensor_calibration_feed_rc(channels, now_us);
    }
    link_quality = rc_frame_age_us(now_us) <= RC_LINK_TIMEOUT_US ? quality : 0u;
#ifdef FLIGHT_NATIVE_RC_INPUT
    publish_native_rc(&clock, rc_frame_age_us(now_us), frames != 0u);
#endif
}

int comm_rc_status(uint64_t now_us)
{
    if (!received_frame)
        return 0;
    return rc_frame_age_us(now_us) <= RC_LINK_TIMEOUT_US && link_quality != 0u ? 1 : 2;
}

static uint16_t raw_to_us(uint16_t raw)
{
    if (raw <= CRSF_RAW_MIN)
        return 1000;
    if (raw >= CRSF_RAW_MAX)
        return 2000;
    return (uint16_t)(1000u + ((uint32_t)(raw - CRSF_RAW_MIN) * 1000u) /
                                 (CRSF_RAW_MAX - CRSF_RAW_MIN));
}

/* Convert the configured AUX channel using the same PWM domain as RC_CHANNELS. */
uint32_t comm_rc_mapped_mode(const uint16_t raw[16])
{
    static const char *const slots[] = {
        "RC_MODE_1", "RC_MODE_2", "RC_MODE_3", "RC_MODE_4", "RC_MODE_5", "RC_MODE_6"
    };
    const unsigned channel = (unsigned)parameter_store_value((unsigned)parameter_store_find("RC_MODE_CH"));
    static const char *const auxiliary[] = {
        "RC_AUX_6", "RC_AUX_7", "RC_AUX_8", "RC_AUX_9", "RC_AUX_10", "RC_AUX_11",
        "RC_AUX_12", "RC_AUX_13", "RC_AUX_14", "RC_AUX_15", "RC_AUX_16"
    };
    uint32_t mapped = 0u;
    for (unsigned i = 0; i < sizeof(auxiliary) / sizeof(auxiliary[0]); ++i) {
        const unsigned aux_channel = i + 6u;
        if (aux_channel == channel)
            continue;
        const unsigned mode = (unsigned)parameter_store_value((unsigned)parameter_store_find(auxiliary[i]));
        if (mode == 0u)
            continue;
        mapped = PRODUCT_MODE_SWITCH_MAPPED;
        if (raw_to_us(raw[aux_channel - 1u]) >= 1750u)
            return mapped | mode;
    }
    if (channel < 5u || channel > 16u)
        return mapped;
    const uint16_t pwm = raw_to_us(raw[channel - 1u]);
    const unsigned slot = (pwm > 1230u) + (pwm > 1360u) + (pwm > 1490u) +
                          (pwm > 1620u) + (pwm > 1749u);
    const unsigned mode = (unsigned)parameter_store_value((unsigned)parameter_store_find(slots[slot]));
    return PRODUCT_MODE_SWITCH_MAPPED | mode;
}

static float axis_norm(uint16_t raw)
{
    const float center = (float)CRSF_RAW_CENTER;
    if (raw >= CRSF_RAW_CENTER)
        return ((float)raw - center) / ((float)CRSF_RAW_MAX - center);
    return ((float)raw - center) / (center - (float)CRSF_RAW_MIN);
}

static float throttle_norm(uint16_t raw)
{
    if (raw <= CRSF_RAW_MIN)
        return 0.0f;
    if (raw >= CRSF_RAW_MAX)
        return 1.0f;
    return (float)(raw - CRSF_RAW_MIN) / (float)(CRSF_RAW_MAX - CRSF_RAW_MIN);
}

static void write_standard_rc_channels(uint8_t *payload, uint32_t now_ms,
                                       const uint16_t *raw, uint8_t count, uint8_t quality)
{
    wire_u32(payload, now_ms);
    for (unsigned channel = 0; channel < 18; ++channel)
        wire_u16(payload + 4 + channel * 2u, channel < count ? raw_to_us(raw[channel]) : UINT16_MAX);
    payload[40] = count;
    payload[41] = quality;
}

void comm_rc_publish_status(uint8_t *payload)
{
    const uint64_t now = runtime_now_us();
    const uint64_t age = rc_frame_age_us(now);
    const bool recent = age <= RC_LINK_TIMEOUT_US;
    const bool fresh = recent && link_quality != 0u;

    wire_u32(payload + FCU_RC_INPUT_STATUS_AGE_US, recent ? (uint32_t)age : UINT32_MAX);
    payload[FCU_RC_INPUT_STATUS_RECEIVER_FAILSAFE] = fresh ? 0u : 1u;
    payload[FCU_RC_INPUT_STATUS_LINK_STATE] = fresh ? LINK_STATE_HEALTHY :
        (received_frame ? LINK_STATE_LOST : LINK_STATE_UNKNOWN);
    wire_u32(payload + FCU_RC_INPUT_STATUS_VALID_AXES_MASK, fresh ? 0x0fu : 0u);
    wire_float(payload + FCU_RC_INPUT_STATUS_ROLL_NORM, fresh ? axis_norm(channels[0]) : 0.0f);
    wire_float(payload + FCU_RC_INPUT_STATUS_PITCH_NORM, fresh ? axis_norm(channels[1]) : 0.0f);
    wire_float(payload + FCU_RC_INPUT_STATUS_YAW_NORM, fresh ? axis_norm(channels[3]) : 0.0f);
    wire_float(payload + FCU_RC_INPUT_STATUS_THROTTLE_NORM, fresh ? throttle_norm(channels[2]) : 0.0f);
    telemetry_link_send(FCU_RC_INPUT_STATUS_ID, FCU_RC_INPUT_STATUS_CRC,
                        payload, FCU_RC_INPUT_STATUS_LEN);

    if (!fresh && !standard_rc_was_fresh)
        return;
    standard_rc_was_fresh = fresh;
    /* Standard RC_CHANNELS for the QGC channel monitor.  Values are presented
     * in the 1000..2000 us domain QGC expects; the calibration page works with
     * the raw CRSF counts stored in RC_MIN_n/RC_MAX_n. */
    uint8_t p[42];
    write_standard_rc_channels(p, (uint32_t)(now / 1000u), channels, fresh ? 16u : 0u,
                               fresh ? link_quality : UINT8_MAX);
    telemetry_link_send(RC_CHANNELS, RC_CHANNELS_CRC, p, sizeof(p));
}

void comm_rc_print_diagnostics(void)
{
    const uint64_t age = rc_frame_age_us(runtime_now_us());
    const uint32_t mapping = age <= RC_LINK_TIMEOUT_US ? comm_rc_mapped_mode(channels) : 0u;
    rt_kprintf("RC frames=%u quality=%u last_age_us=%u mode_switch=0x%x\n",
               received_frames, link_quality,
               age < UINT32_MAX ? (uint32_t)age : UINT32_MAX, mapping);
}
