#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <rtdevice.h>
#include "device_adapter/actuator_device.h"
#include "dshot.h"

static struct rt_device device;
static unsigned device_open, open_calls, close_calls, close_failures;
static unsigned stop_calls, stop_failures;

rt_device_t rt_device_find(const char *name)
{
    assert(strcmp(name, DSHOT_DEVICE_NAME) == 0);
    return &device;
}
rt_err_t rt_device_open(rt_device_t dev, rt_uint16_t flags)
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
    if (close_failures) { --close_failures; return RT_EIO; }
    device_open = 0u;
    return RT_EOK;
}
rt_err_t rt_device_control(rt_device_t dev, int command, void *argument)
{
    assert(dev == &device);
    if (command == DSHOT_CTRL_STOP)
    {
        ++stop_calls;
        if (stop_failures) { --stop_failures; return RT_EIO; }
        return RT_EOK;
    }
    if (command == DSHOT_CTRL_GET_STATS)
    {
        struct dshot_stats *stats = argument;
        assert(stats);
        memset(stats, 0, sizeof(*stats));
        return RT_EOK;
    }
    return RT_EINVAL;
}
rt_ssize_t rt_device_write(rt_device_t dev, rt_off_t pos, const void *buffer, rt_size_t size)
{ (void)dev; (void)pos; (void)buffer; (void)size; return -RT_EIO; }
rt_ssize_t rt_device_read(rt_device_t dev, rt_off_t pos, void *buffer, rt_size_t size)
{ (void)dev; (void)pos; (void)buffer; (void)size; return -RT_EIO; }
rt_err_t rt_device_set_rx_indicate(rt_device_t dev, rt_device_rx_indicate_t callback)
{ (void)dev; (void)callback; return RT_EOK; }
rt_err_t rt_device_set_tx_complete(rt_device_t dev, rt_device_tx_complete_t callback)
{ (void)dev; (void)callback; return RT_EOK; }
rt_err_t rt_device_register(rt_device_t dev, const char *name, rt_uint16_t flags)
{ (void)dev; (void)name; (void)flags; return RT_EOK; }

int main(void)
{
    assert(actuator_device_start() == STATUS_OK);
    assert(device_open && open_calls == 1u);

    stop_failures = 1u;
    assert(actuator_device_inhibit_checked() == STATUS_NOT_READY);
    assert(device_open && close_calls == 0u);

    stop_failures = 1u;
    assert(actuator_device_close() == STATUS_NOT_READY);
    assert(device_open && close_calls == 0u);

    assert(actuator_device_inhibit_checked() == STATUS_OK);
    close_failures = 1u;
    assert(actuator_device_close() == STATUS_NOT_READY);
    assert(device_open && close_calls == 1u);

    /* Failed Close leaves the adapter handle owned and usable for another
     * checked inhibit and a later Close retry. */
    assert(actuator_device_inhibit_checked() == STATUS_OK);
    assert(actuator_device_close() == STATUS_OK);
    assert(!device_open && close_calls == 2u);
    assert(actuator_device_close() == STATUS_OK && close_calls == 2u);

    assert(actuator_device_start() == STATUS_OK);
    assert(open_calls == 2u && device_open);
    assert(actuator_device_close() == STATUS_OK);
    assert(close_calls == 3u && !device_open);
    puts("DShot adapter ownership tests: PASS");
    return 0;
}
