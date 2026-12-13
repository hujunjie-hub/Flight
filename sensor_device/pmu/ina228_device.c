#include "ports/power_monitor.h"
#include "ports/port_api.h"
#include "contract_checks/algorithm_checks.h"
#include "pmu.h"
#include "ina228.h"
#include <rtdevice.h>

static rt_device_t current_monitor;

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

static bool sample_power(rt_device_t device, PowerMonitorSample *sample)
{
    ClockInstant *start = &sample->start;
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

bool power_monitor_open(void)
{
    if (current_monitor)
        return true;

    rt_device_t device = rt_device_find(CURRENT_MONITOR_DEVICE_NAME);
    if (!device || rt_device_open(device, RT_DEVICE_OFLAG_RDWR) != RT_EOK)
        return false;

    uint16_t vendor, id;
    if (!read_register(device, INA228_MANUFACTURER, &vendor) ||
        !read_register(device, INA228_DEVICE, &id) || !ina228_identified(vendor, id) ||
        !write_register(device, INA228_CONFIG, INA228_CONFIG_WIDE)) {
        (void)rt_device_close(device);
        return false;
    }
    current_monitor = device;
    return true;
}

bool power_monitor_read(PowerMonitorSample *sample)
{
    return current_monitor && sample && sample_power(current_monitor, sample);
}

void power_monitor_close(void)
{
    if (current_monitor) {
        rt_device_t device = current_monitor;
        current_monitor = RT_NULL;
        (void)rt_device_close(device);
    }
}
