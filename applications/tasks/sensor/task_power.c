#include "task_config.h"

#if defined(FLIGHT_INA228) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
#include "runtime_internal.h"
#include "contract_checks/algorithm_checks.h"
#include "fms_contract/fms_contract.h"
#include "pmu/ina228.h"
#include "pmu/pmu.h"
#include "sample_acquisition/battery_voltage.h"

enum { POWER_PERIOD_MS = 50u, POWER_LEASE_US = 180000u };

#if FLIGHT_BATTERY_ARM_MV || FLIGHT_BATTERY_LOW_MV || FLIGHT_BATTERY_CRITICAL_MV
#if !(FLIGHT_BATTERY_ARM_MV > FLIGHT_BATTERY_LOW_MV && \
      FLIGHT_BATTERY_LOW_MV > FLIGHT_BATTERY_CRITICAL_MV && FLIGHT_BATTERY_CRITICAL_MV > 0)
#error "Set all three pack thresholds in ascending order: critical, low, arm"
#endif
#endif

typedef struct {
    ClockInstant capture;
    uint32_t voltage_mv;
    int32_t current_ma;
    uint8_t energy_state;
    bool current_valid;
} PowerSample;

static PowerSample latest;

static bool read_bytes(rt_device_t device, uint8_t reg, uint8_t *bytes, uint16_t count)
{
    struct current_monitor_request req = {FLIGHT_INA228_ADDRESS, reg, count, bytes};
    return rt_device_control(device, CURRENT_MONITOR_CTRL_READ_REGISTERS, &req) == RT_EOK;
}

static bool read_register(rt_device_t device, uint8_t reg, uint16_t *value)
{
    uint8_t bytes[2];
    if (!read_bytes(device, reg, bytes, sizeof(bytes)))
        return false;
    *value = (uint16_t)(((uint16_t)bytes[0] << 8) | bytes[1]);
    return true;
}

static bool write_register(rt_device_t device, uint8_t reg, uint16_t value)
{
    uint8_t bytes[] = {(uint8_t)(value >> 8), (uint8_t)value};
    struct current_monitor_request req = {FLIGHT_INA228_ADDRESS, reg, sizeof(bytes), bytes};
    return rt_device_control(device, CURRENT_MONITOR_CTRL_WRITE_REGISTER, &req) == RT_EOK;
}

static bool sample_power(rt_device_t device, PowerSample *sample, ClockInstant *start)
{
    uint16_t config, diagnostic;
    uint8_t bus[3], shunt[3];
    if (!read_register(device, INA228_CONFIG, &config) || config != INA228_CONFIG_WIDE ||
        clock_read(start) != STATUS_OK || !write_register(device, INA228_ADC_CONFIG, INA228_SINGLE_SHOT))
        return false;
    rt_thread_mdelay(2u);
    if (!read_register(device, INA228_DIAG, &diagnostic) || !ina228_ready(diagnostic) ||
        !read_bytes(device, INA228_VBUS, bus, sizeof(bus)) ||
        !read_bytes(device, INA228_VSHUNT, shunt, sizeof(shunt)) ||
        clock_read(&sample->capture) != STATUS_OK || sample->capture.boot_id != start->boot_id ||
        sample->capture.time_epoch != start->time_epoch || sample->capture.monotonic_us <= start->monotonic_us ||
        sample->capture.monotonic_us - start->monotonic_us > 2u * POWER_BRACKET_MAX_UNCERTAINTY_US ||
        !ina228_voltage_mv(bus, &sample->voltage_mv))
        return false;
    sample->current_valid = ina228_current_ma(shunt, FLIGHT_INA228_SHUNT_UOHM,
#ifdef FLIGHT_INA228_REVERSE
                                               true,
#else
                                               false,
#endif
                                               &sample->current_ma);
    return true;
}

void runtime_power_telemetry(uint16_t *voltage_mv, int16_t *current_ca, uint8_t *energy_state)
{
    ClockInstant now;
    if (clock_read(&now) != STATUS_OK)
        return;
    rt_base_t level = rt_hw_interrupt_disable();
    const PowerSample sample = latest;
    rt_hw_interrupt_enable(level);
    if (!sample.capture.boot_id || sample.capture.boot_id != now.boot_id ||
        sample.capture.time_epoch != now.time_epoch || now.monotonic_us < sample.capture.monotonic_us ||
        now.monotonic_us - sample.capture.monotonic_us >= POWER_LEASE_US)
        return;
    if (sample.voltage_mv < UINT16_MAX)
        *voltage_mv = (uint16_t)sample.voltage_mv;
    const int32_t ca = sample.current_ma / 10;
    if (sample.current_valid && ca >= INT16_MIN && ca <= INT16_MAX && ca != -1)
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

static void publish_energy(const PowerSample *sample, const ClockInstant *start,
                           uint8_t energy, uint32_t sequence)
{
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
    rt_base_t level = rt_hw_interrupt_disable();
    latest = (PowerSample){0};
    rt_hw_interrupt_enable(level);
    rt_device_t device = NULL;
#if FLIGHT_BATTERY_ARM_MV
    BatteryVoltageDebounce voltage_filter = {0};
    uint32_t sequence = 0;
#endif
    while (runtime_running()) {
        if (!device) {
            rt_device_t found = rt_device_find(CURRENT_MONITOR_DEVICE_NAME);
            if (found && rt_device_open(found, RT_DEVICE_OFLAG_RDWR) == RT_EOK) {
                uint16_t vendor, id;
                if (read_register(found, INA228_MANUFACTURER, &vendor) &&
                    read_register(found, INA228_DEVICE, &id) && ina228_identified(vendor, id) &&
                    write_register(found, INA228_CONFIG, INA228_CONFIG_WIDE))
                    device = found;
                else
                    (void)rt_device_close(found);
            }
            if (!device) {
                runtime_delay_while_running(1000u);
                continue;
            }
        }
        PowerSample sample = {0};
        ClockInstant start;
        if (sample_power(device, &sample, &start)) {
#if FLIGHT_BATTERY_ARM_MV
            sample.energy_state = battery_voltage_update(&voltage_filter, sample.voltage_mv,
                armed_for_battery_policy(), FLIGHT_BATTERY_ARM_MV, FLIGHT_BATTERY_LOW_MV,
                FLIGHT_BATTERY_CRITICAL_MV);
            if (sample.energy_state != ENERGY_UNKNOWN)
                publish_energy(&sample, &start, sample.energy_state, ++sequence);
#endif
            level = rt_hw_interrupt_disable();
            latest = sample;
            rt_hw_interrupt_enable(level);
        } else {
            (void)rt_device_close(device);
            device = NULL;
#if FLIGHT_BATTERY_ARM_MV
            voltage_filter = (BatteryVoltageDebounce){0};
#endif
        }
        runtime_delay_while_running(POWER_PERIOD_MS);
    }
    if (device)
        (void)rt_device_close(device);
}

static uint8_t stack[1536] __attribute__((aligned(8)));
const TaskDescriptor task_power = {"power", task_power_entry, stack, sizeof(stack), 23u};
#endif
