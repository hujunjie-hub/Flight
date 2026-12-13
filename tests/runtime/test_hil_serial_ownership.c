#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <rtdevice.h>
#include "board_device.h"
#include "telemetry/sim/hil_serial.h"

#if defined(RT_USB_DEVICE_CDC)
#include <drivers/usb_cdc_vcom.h>
#define EXPECTED_HIL_DEVICE "vcom"
#define EXPECTED_TX_MODE RT_SERIAL_TX_BLOCKING
#define EXPECTED_TX_SIZE 0u
#else
#define EXPECTED_HIL_DEVICE TELEMETRY_UART_NAME
#define EXPECTED_TX_MODE RT_SERIAL_TX_NON_BLOCKING
#define EXPECTED_TX_SIZE 1024u
#endif
#ifndef EXPECTED_HIL_BAUD
#define EXPECTED_HIL_BAUD 921600u
#endif

static struct rt_device device;
static unsigned open_calls, close_calls, close_failures, device_open;
static struct serial_configure config;
#if defined(RT_USB_DEVICE_CDC)
static unsigned usb_writes;
static bool usb_queue_full;
#endif

rt_device_t rt_device_find(const char *name)
{
    assert(strcmp(name, EXPECTED_HIL_DEVICE) == 0);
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
#if defined(RT_USB_DEVICE_CDC)
    if (command == RT_USBD_CDC_CTRL_TRY_WRITE)
    {
        const struct rt_usbd_cdc_write *write = argument;
        assert(device_open && write->size == 4u && write->data[0] == 0xFDu);
        if (usb_queue_full)
            return RT_EIO;
        ++usb_writes;
        return RT_EOK;
    }
#endif
    return RT_EINVAL;
}
rt_err_t rt_device_open(rt_device_t dev, int flags)
{
    assert(dev == &device);
    assert(flags == (RT_DEVICE_OFLAG_RDWR | RT_SERIAL_RX_NON_BLOCKING | EXPECTED_TX_MODE));
    ++open_calls;
    device_open = 1u;
    dev->ref_count = 1u;
    return RT_EOK;
}
rt_err_t rt_device_close(rt_device_t dev)
{
    assert(dev == &device);
    ++close_calls;
    if (!dev->ref_count) return RT_ERROR;
    --dev->ref_count;
    device_open = 0u;
    if (close_failures) { --close_failures; return RT_EIO; }
    return RT_EOK;
}
rt_err_t rt_device_set_rx_indicate(rt_device_t dev, rt_device_rx_indicate_t callback)
{ (void)dev; (void)callback; return RT_EOK; }
rt_err_t rt_device_set_tx_complete(rt_device_t dev, rt_device_tx_complete_t callback)
{ (void)dev; (void)callback; return RT_EOK; }
rt_ssize_t rt_device_read(rt_device_t dev, int pos, void *buffer, size_t size)
{ (void)dev; (void)pos; (void)buffer; return device_open ? (rt_ssize_t)size : 0; }
rt_ssize_t rt_device_write(rt_device_t dev, int pos, const void *buffer, size_t size)
{
    (void)dev;
    (void)pos;
    (void)buffer;
#if defined(RT_USB_DEVICE_CDC)
    assert(0 && "CDC must not use UART TX");
#endif
    return device_open ? (rt_ssize_t)size : 0;
}
rt_err_t rt_device_register(rt_device_t dev, const char *name, int flags)
{ (void)dev; (void)name; (void)flags; return RT_EOK; }

int main(void)
{
    uint8_t bytes[4] = {0xFDu};
    config = (struct serial_configure){.baud_rate = 115200u, .rx_bufsz = 512u, .tx_bufsz = 0u};
    assert(!hil_serial_is_open());
    device.ref_count = 1u; /* Existing console owner must keep its settings. */
    assert(!hil_serial_open() && open_calls == 0u && config.baud_rate == 115200u);
    device.ref_count = 0u;
    assert(hil_serial_open());
    assert(hil_serial_is_open() && device_open);
    assert(open_calls == 1u && config.baud_rate == EXPECTED_HIL_BAUD);
    assert(config.rx_bufsz == 1024u && config.tx_bufsz == EXPECTED_TX_SIZE);
    assert(hil_serial_open() && open_calls == 1u);

    close_failures = 1u;
    assert(!hil_serial_close());
    assert(!hil_serial_is_open() && !device_open && close_calls == 1u);
    assert(hil_serial_close() && close_calls == 1u);
    assert(hil_serial_open() && open_calls == 2u && device.ref_count == 1u);
    assert(hil_serial_read(bytes, sizeof(bytes)) == sizeof(bytes));
    assert(hil_serial_write(bytes, sizeof(bytes)) == sizeof(bytes));
#if defined(RT_USB_DEVICE_CDC)
    usb_queue_full = true;
    assert(hil_serial_write(bytes, sizeof(bytes)) == 0u && usb_writes == 1u);
    usb_queue_full = false;
    assert(hil_serial_write(bytes, sizeof(bytes)) == sizeof(bytes) && usb_writes == 2u);
#endif

    assert(hil_serial_close());
    assert(!hil_serial_is_open() && !device_open && close_calls == 2u);
    assert(hil_serial_close() && close_calls == 2u);
    assert(hil_serial_open() && open_calls == 3u);
    assert(hil_serial_close() && !hil_serial_is_open());
    puts("HIL " EXPECTED_HIL_DEVICE " ownership tests: PASS");
    return 0;
}
