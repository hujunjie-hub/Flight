#include "task_config.h"
#include "runtime_battery_config.h"

#if defined(FLIGHT_INA228) && !defined(FLIGHT_SIM_LINK) && \
    (!defined(FLIGHT_HOST_TEST) || defined(FLIGHT_POWER_TASK_TEST))
#include "runtime_internal.h"
#include "contract_checks/algorithm_checks.h"
#include "fms_contract/fms_contract.h"
#include "ports/power_monitor.h"
#include "sample_acquisition/battery_voltage.h"

enum { POWER_PERIOD_MS = 50u, POWER_LEASE_US = 180000u };

typedef struct {
    PowerMonitorSample power;
    uint8_t energy_state;
} PowerSample;

static PowerSample latest;

static void publish_power_sample(const PowerSample *sample)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    latest = *sample;
    rt_hw_interrupt_enable(level);
}

void runtime_power_telemetry(uint16_t *voltage_mv, int16_t *current_ca, uint8_t *energy_state)
{
    ClockInstant now;
    if (clock_read(&now) != STATUS_OK)
        return;
    rt_base_t level = rt_hw_interrupt_disable();
    const PowerSample sample = latest;
    rt_hw_interrupt_enable(level);
    if (!sample.power.capture.boot_id || sample.power.capture.boot_id != now.boot_id ||
        sample.power.capture.time_epoch != now.time_epoch || now.monotonic_us < sample.power.capture.monotonic_us ||
        now.monotonic_us - sample.power.capture.monotonic_us >= POWER_LEASE_US)
        return;
    if (sample.power.voltage_mv < UINT16_MAX)
        *voltage_mv = (uint16_t)sample.power.voltage_mv;
    const int32_t ca = sample.power.current_ma / 10;
    if (sample.power.current_valid && ca >= INT16_MIN && ca <= INT16_MAX && ca != -1)
        *current_ca = (int16_t)ca;
    *energy_state = sample.energy_state;
}

#if FLIGHT_BATTERY_ARM_MV
static bool armed_for_battery_policy(void)
{
    FmsStateSnapshot fms;
    PreArmCheckResult prearm;
    return runtime_get_fms(&fms, &prearm) == STATUS_OK &&
        runtime_data_header_is_current(&fms.header, runtime_now_us()) &&
        fms.arm_state == ARM_STATE_ARMED;
}

static void publish_energy(const PowerMonitorSample *sample, uint8_t energy, uint32_t sequence)
{
    const ClockInstant *start = &sample->start;
    const uint64_t end = sample->capture.monotonic_us;
    const uint64_t uncertainty = (end - start->monotonic_us + 1u) / 2u;
    const ProductFmsInputExtension observation = {
        .header = {
            .boot_id = start->boot_id, .time_epoch = start->time_epoch, .profile_id = PRODUCT_PROFILE_ID,
            .schema_major = CONTRACT_SCHEMA_MAJOR, .schema_minor = CONTRACT_SCHEMA_MINOR,
            .message_type = MSG_PRODUCT_FMS_INPUT_EXTENSION, .source_id = SOURCE_PLATFORM,
            .clock_domain_id = CLOCK_DOMAIN_FCU_MONOTONIC, .sequence = sequence,
            .timestamp_sample_us = end - uncertainty, .timestamp_publish_us = end,
            .valid_until_us = start->monotonic_us + POWER_LEASE_US,
            .event_time_uncertainty_us = (uint32_t)uncertainty,
            .timestamp_quality = TIMESTAMP_QUALITY_RECEIVE_TIME_ESTIMATED,
            .timestamp_flags = TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED | TIMESTAMP_FLAG_EVENT_BRACKETED,
            .validity_flags = VALIDITY_PAYLOAD_VALID | VALIDITY_TIME_VALID
        },
        .valid_mask = PRODUCT_FMS_EXT_ENERGY_STATE, .energy_state = energy
    };
    (void)runtime_submit_fms_safety_observation(&observation);
}
#endif

static void task_power_entry(void *parameter)
{
    (void)parameter;
    publish_power_sample(&(PowerSample){0});
#if FLIGHT_BATTERY_ARM_MV
    BatteryVoltageDebounce voltage_filter = {0};
    uint32_t sequence = 0;
#endif
    while (runtime_running()) {
        if (!power_monitor_open()) {
            runtime_delay_while_running(1000u);
            continue;
        }
        PowerSample sample = {0};
        if (power_monitor_read(&sample.power)) {
#if FLIGHT_BATTERY_ARM_MV
            /* This task is the only writer. Samples on either side of a
             * missed observation window must not finish the same dwell. */
            const ClockInstant previous = latest.power.capture;
            const ClockInstant capture = sample.power.capture;
            if (previous.boot_id != capture.boot_id || previous.time_epoch != capture.time_epoch ||
                capture.monotonic_us <= previous.monotonic_us ||
                capture.monotonic_us - previous.monotonic_us >= POWER_LEASE_US)
                battery_voltage_note_gap(&voltage_filter);
            sample.energy_state = battery_voltage_update(&voltage_filter, sample.power.voltage_mv,
                armed_for_battery_policy(), FLIGHT_BATTERY_ARM_MV, FLIGHT_BATTERY_LOW_MV,
                FLIGHT_BATTERY_CRITICAL_MV);
            if (sample.energy_state != ENERGY_UNKNOWN)
                publish_energy(&sample.power, sample.energy_state, ++sequence);
#endif
            publish_power_sample(&sample);
        } else {
            publish_power_sample(&(PowerSample){0});
            power_monitor_close();
#if FLIGHT_BATTERY_ARM_MV
            battery_voltage_note_gap(&voltage_filter);
#endif
        }
        runtime_delay_while_running(POWER_PERIOD_MS);
    }
    power_monitor_close();
}

static uint8_t stack[1536] __attribute__((aligned(8)));
const TaskDescriptor task_power = {"power", task_power_entry, stack, sizeof(stack), 23u};
#endif
