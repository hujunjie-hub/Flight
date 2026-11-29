#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <rtdevice.h>
#include "board_device.h"
#include "telemetry/sim/hil_serial.h"

static struct rt_device device;
static unsigned open_calls, close_calls, close_failures, device_open;
static uint32_t configured_baud;

rt_device_t rt_device_find(const char *name)
{
    assert(strcmp(name, TELEMETRY_UART_NAME) == 0);
    return &device;
}
rt_err_t rt_device_control(rt_device_t dev, int command, void *argument)
{
    assert(dev == &device);
    if (command == RT_SERIAL_CTRL_GET_CONFIG)
    {
        ((struct serial_configure *)argument)->baud_rate = configured_baud;
        return RT_EOK;
    }
    if (command == RT_DEVICE_CTRL_CONFIG)
    {
        configured_baud = ((struct serial_configure *)argument)->baud_rate;
        return RT_EOK;
    }
    return RT_EINVAL;
}
rt_err_t rt_device_open(rt_device_t dev, rt_uint16_t flags)
{
    assert(dev == &device);
    assert((flags & RT_DEVICE_OFLAG_RDWR) == RT_DEVICE_OFLAG_RDWR);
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
rt_err_t rt_device_set_rx_indicate(rt_device_t dev, rt_device_rx_indicate_t callback)
{ (void)dev; (void)callback; return RT_EOK; }
rt_err_t rt_device_set_tx_complete(rt_device_t dev, rt_device_tx_complete_t callback)
{ (void)dev; (void)callback; return RT_EOK; }
rt_ssize_t rt_device_read(rt_device_t dev, rt_off_t pos, void *buffer, rt_size_t size)
{ (void)dev; (void)pos; (void)buffer; return device_open ? (rt_ssize_t)size : 0; }
rt_ssize_t rt_device_write(rt_device_t dev, rt_off_t pos, const void *buffer, rt_size_t size)
{ (void)dev; (void)pos; (void)buffer; return device_open ? (rt_ssize_t)size : 0; }
rt_err_t rt_device_register(rt_device_t dev, const char *name, rt_uint16_t flags)
{ (void)dev; (void)name; (void)flags; return RT_EOK; }

int main(void)
{
    uint8_t bytes[4] = {0};
    configured_baud = 115200u;
    assert(!hil_serial_is_open());
    assert(hil_serial_open());
    assert(hil_serial_is_open() && device_open);
    assert(open_calls == 1u && configured_baud == 921600u);
    assert(hil_serial_open() && open_calls == 1u);

    close_failures = 1u;
    assert(!hil_serial_close());
    assert(hil_serial_is_open() && device_open && close_calls == 1u);
    assert(hil_serial_read(bytes, sizeof(bytes)) == sizeof(bytes));
    assert(hil_serial_write(bytes, sizeof(bytes)) == sizeof(bytes));

    assert(hil_serial_close());
    assert(!hil_serial_is_open() && !device_open && close_calls == 2u);
    assert(hil_serial_close() && close_calls == 2u);
    assert(hil_serial_open() && open_calls == 2u);
    assert(hil_serial_close() && !hil_serial_is_open());
    puts("HIL UART ownership tests: PASS");
    return 0;
}
