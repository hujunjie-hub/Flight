#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <rtdevice.h>
#include "device_adapter/actuator_device.h"
#include "dshot.h"

static struct rt_device device;
static unsigned device_open, open_calls, close_calls, close_failures;
static unsigned stop_calls, stop_failures, stats_failures;
static struct dshot_stats hardware;

rt_base_t rt_hw_interrupt_disable(void) { return 0; }
void rt_hw_interrupt_enable(rt_base_t level) { (void)level; }

Status clock_now_us(uint64_t *now)
{
    *now = 100u;
    return STATUS_OK;
}

rt_device_t rt_device_find(const char *name)
{
    assert(strcmp(name, DSHOT_DEVICE_NAME) == 0);
    return &device;
}
rt_err_t rt_device_open(rt_device_t dev, int flags)
{
    assert(dev == &device && flags == RT_DEVICE_OFLAG_WRONLY);
    ++open_calls;
    device_open = 1u;
    return RT_EOK;
}
rt_err_t rt_device_close(rt_device_t dev)
{
    assert(dev == &device);
    ++close_calls;
    if (!device_open) return RT_ERROR;
    device_open = 0u;
    if (close_failures) { --close_failures; return RT_EIO; }
    return RT_EOK;
}
rt_err_t rt_device_control(rt_device_t dev, int command, void *argument)
{
    assert(dev == &device);
    if (command == DSHOT_CTRL_STOP)
    {
        ++stop_calls;
        if (stop_failures) { --stop_failures; return RT_EIO; }
        hardware.active = 0u;
        return RT_EOK;
    }
    if (command == DSHOT_CTRL_GET_STATS)
    {
        struct dshot_stats *stats = argument;
        assert(stats);
        if (stats_failures) { --stats_failures; return RT_EIO; }
        *stats = hardware;
        return RT_EOK;
    }
    return RT_EINVAL;
}
rt_ssize_t rt_device_write(rt_device_t dev, int pos, const void *buffer, size_t size)
{
    assert(dev == &device && pos == 0 && buffer && size == 4u * sizeof(uint16_t));
    assert(device_open && !hardware.active);
    ++hardware.frames;
    hardware.active = 1u;
    return (rt_ssize_t)size;
}
rt_ssize_t rt_device_read(rt_device_t dev, int pos, void *buffer, size_t size)
{ (void)dev; (void)pos; (void)buffer; (void)size; return -RT_EIO; }
rt_err_t rt_device_set_rx_indicate(rt_device_t dev, rt_device_rx_indicate_t callback)
{ (void)dev; (void)callback; return RT_EOK; }
rt_err_t rt_device_set_tx_complete(rt_device_t dev, rt_device_tx_complete_t callback)
{ (void)dev; (void)callback; return RT_EOK; }
rt_err_t rt_device_register(rt_device_t dev, const char *name, int flags)
{ (void)dev; (void)name; (void)flags; return RT_EOK; }

static void test_start_inhibit_failure_retains_open_handle(void)
{
    stop_failures = 1u;
    assert(actuator_device_start() == STATUS_NOT_READY);
    assert(device_open && open_calls == 1u);
    /* A second Start must not OPEN the same adapter a second time. */
    assert(actuator_device_start() == STATUS_NOT_READY);
    assert(open_calls == 1u && device_open);

    assert(actuator_device_inhibit_checked() == STATUS_OK);
    assert(actuator_device_close() == STATUS_OK);
    assert(!device_open && close_calls == 1u);
}

static void test_start_stats_failure_retains_open_handle(void)
{
    stats_failures = 1u;
    assert(actuator_device_start() == STATUS_NOT_READY);
    assert(device_open && open_calls == 2u);
    /* GET_STATS failure is not interpreted as a healthy zero-fault snapshot. */
    assert(actuator_device_close() == STATUS_OK);
    assert(!device_open && close_calls == 2u);
}

static void test_stop_is_retryable_and_close_consumes_reference_once(void)
{
    assert(actuator_device_start() == STATUS_OK);
    assert(device_open && open_calls == 3u);

    stop_failures = 1u;
    assert(actuator_device_inhibit_checked() == STATUS_NOT_READY);
    assert(device_open && close_calls == 2u);

    stop_failures = 1u;
    assert(actuator_device_close() == STATUS_NOT_READY);
    assert(device_open && close_calls == 2u);

    assert(actuator_device_inhibit_checked() == STATUS_OK);
    close_failures = 1u;
    assert(actuator_device_close() == STATUS_NOT_READY);
    assert(!device_open && close_calls == 3u);

    /* Inhibit was confirmed before close. A retry must not touch the closed device. */
    assert(actuator_device_inhibit_checked() == STATUS_OK);
    assert(actuator_device_close() == STATUS_OK);
    assert(!device_open && close_calls == 3u);
    assert(actuator_device_start() == STATUS_OK);
    assert(actuator_device_close() == STATUS_OK);
    assert(!device_open && close_calls == 4u);
    assert(actuator_device_close() == STATUS_OK && close_calls == 4u);
}

static void test_restart_after_cancelled_frame(void)
{
    const uint16_t commands[4] = {100u, 101u, 102u, 103u};
    const uint16_t invalid_codes[4] = {100u, 46u, 0u, 2048u};
    uint64_t applied;

    assert(actuator_device_start() == STATUS_OK);
    assert(actuator_device_commit(invalid_codes, &applied) == STATUS_OUT_OF_RANGE);
    assert(hardware.frames == 0u);
    assert(actuator_device_commit(commands, &applied) == STATUS_OK);
    assert(actuator_device_poll_apply(&applied) == STATUS_NOT_READY);
    assert(actuator_device_inhibit_checked() == STATUS_OK);
    assert(hardware.frames == 1u && hardware.completed_frames == 0u);
    assert(actuator_device_poll_apply(&applied) == STATUS_NOT_READY);

    assert(actuator_device_commit(commands, &applied) == STATUS_OK);
    assert(actuator_device_poll_apply(&applied) == STATUS_NOT_READY);
    hardware.active = 0u;
    ++hardware.completed_frames;
    assert(actuator_device_poll_apply(&applied) == STATUS_OK && applied == 100u);
    assert(hardware.frames == 2u && hardware.completed_frames == 1u);
    assert(actuator_device_close() == STATUS_OK);
}

int main(void)
{
    test_start_inhibit_failure_retains_open_handle();
    test_start_stats_failure_retains_open_handle();
    test_stop_is_retryable_and_close_consumes_reference_once();
    test_restart_after_cancelled_frame();
    puts("DShot adapter ownership tests: PASS");
    return 0;
}
