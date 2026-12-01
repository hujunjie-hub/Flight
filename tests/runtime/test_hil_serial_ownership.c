#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <rtdevice.h>
#include "board_device.h"
#include "telemetry/sim/hil_serial.h"

#ifndef EXPECTED_HIL_BAUD
#define EXPECTED_HIL_BAUD 921600u
#endif

static struct rt_device device;
static unsigned open_calls, close_calls, close_failures, device_open;
static struct serial_configure config;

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
        *(struct serial_configure *)argument = config;
        return RT_EOK;
    }
    if (command == RT_DEVICE_CTRL_CONFIG)
    {
        config = *(struct serial_configure *)argument;
        return RT_EOK;
    }
    return RT_EINVAL;
}
rt_err_t rt_device_open(rt_device_t dev, int flags)
{
    assert(dev == &device);
    assert((flags & RT_DEVICE_OFLAG_RDWR) == RT_DEVICE_OFLAG_RDWR);
    ++open_calls;
    device_open = 1u;
    dev->ref_count = 1u;
    return RT_EOK;
}
rt_err_t rt_device_close(rt_device_t dev)
{
    assert(dev == &device);
    ++close_calls;
    if (close_failures) { --close_failures; return RT_EIO; }
    device_open = 0u;
    dev->ref_count = 0u;
    return RT_EOK;
}
rt_err_t rt_device_set_rx_indicate(rt_device_t dev, rt_device_rx_indicate_t callback)
{ (void)dev; (void)callback; return RT_EOK; }
rt_err_t rt_device_set_tx_complete(rt_device_t dev, rt_device_tx_complete_t callback)
{ (void)dev; (void)callback; return RT_EOK; }
rt_ssize_t rt_device_read(rt_device_t dev, int pos, void *buffer, size_t size)
{ (void)dev; (void)pos; (void)buffer; return device_open ? (rt_ssize_t)size : 0; }
rt_ssize_t rt_device_write(rt_device_t dev, int pos, const void *buffer, size_t size)
{ (void)dev; (void)pos; (void)buffer; return device_open ? (rt_ssize_t)size : 0; }
rt_err_t rt_device_register(rt_device_t dev, const char *name, int flags)
{ (void)dev; (void)name; (void)flags; return RT_EOK; }

int main(void)
{
    uint8_t bytes[4] = {0};
    config = (struct serial_configure){.baud_rate = 115200u, .rx_bufsz = 512u, .tx_bufsz = 0u};
    assert(!hil_serial_is_open());
    device.ref_count = 1u; /* Existing console owner must keep its settings. */
    assert(!hil_serial_open() && open_calls == 0u && config.baud_rate == 115200u);
    device.ref_count = 0u;
    assert(hil_serial_open());
    assert(hil_serial_is_open() && device_open);
    assert(open_calls == 1u && config.baud_rate == EXPECTED_HIL_BAUD);
    assert(config.rx_bufsz == 1024u && config.tx_bufsz == 1024u);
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
