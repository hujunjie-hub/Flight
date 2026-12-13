#include "hil_serial.h"

#include "board_device.h"
#include <rtdevice.h>
#include <string.h>
#if defined(RT_USB_DEVICE_CDC)
#include <drivers/usb_cdc_vcom.h>
#endif

#ifndef FLIGHT_SIM_LINK_DEVICE
#define FLIGHT_SIM_LINK_DEVICE TELEMETRY_UART_NAME
#endif
#ifndef FLIGHT_SIM_LINK_BAUD
#define FLIGHT_SIM_LINK_BAUD 921600u
#endif
#define HIL_UART_RX_MIN 1024u
#define HIL_UART_TX_MIN 1024u

static rt_device_t serial;
static bool usb_cdc;

const char *hil_serial_device_name(void)
{
    return FLIGHT_SIM_LINK_DEVICE;
}

bool hil_serial_open(void)
{
    if (serial)
        return true;

    /* UART3 and UART4 are wired to the receiver and GNSS in both builds. */
    if (strcmp(hil_serial_device_name(), RC_UART_NAME) == 0 ||
        strcmp(hil_serial_device_name(), GNSS_UART_NAME) == 0)
        return false;

    struct serial_configure config;
    rt_device_t device = rt_device_find(hil_serial_device_name());
    if (!device || device->ref_count != 0u ||
        rt_device_control(device, RT_SERIAL_CTRL_GET_CONFIG, &config) != RT_EOK)
        return false;
#if defined(RT_USB_DEVICE_CDC)
    const bool direct_usb = strcmp(hil_serial_device_name(), "vcom") == 0;
#else
    const bool direct_usb = false;
#endif
    if (config.baud_rate != FLIGHT_SIM_LINK_BAUD || config.rx_bufsz < HIL_UART_RX_MIN ||
        (!direct_usb && config.tx_bufsz < HIL_UART_TX_MIN))
    {
        config.baud_rate = FLIGHT_SIM_LINK_BAUD;
        if (config.rx_bufsz < HIL_UART_RX_MIN)
            config.rx_bufsz = HIL_UART_RX_MIN;
        if (!direct_usb && config.tx_bufsz < HIL_UART_TX_MIN)
            config.tx_bufsz = HIL_UART_TX_MIN;
        if (rt_device_control(device, RT_DEVICE_CTRL_CONFIG, &config) != RT_EOK)
            return false;
    }
    if (rt_device_open(device, RT_DEVICE_OFLAG_RDWR | RT_SERIAL_RX_NON_BLOCKING |
                       (direct_usb ? RT_SERIAL_TX_BLOCKING : RT_SERIAL_TX_NON_BLOCKING)) != RT_EOK)
        return false;
    usb_cdc = direct_usb;
    serial = device;
    return true;
}

bool hil_serial_is_open(void)
{
    return serial != RT_NULL;
}

bool hil_serial_close(void)
{
    if (!serial)
    {
        return true;
    }
    /* Serial v2 and CDC own their transport teardown. Device CLOSE consumes
     * the reference even if that teardown reports an error. */
    rt_device_t device = serial;
    serial = RT_NULL;
    usb_cdc = false;
    const rt_err_t result = rt_device_close(device);
    return result == RT_EOK || result == -RT_ENOSYS;
}

size_t hil_serial_read(uint8_t *buffer, size_t capacity)
{
    if (!serial || !buffer || capacity == 0u)
        return 0u;
    const rt_ssize_t count = rt_device_read(serial, 0, buffer, capacity);
    return count > 0 ? (size_t)count : 0u;
}

size_t hil_serial_write(const uint8_t *data, size_t length)
{
    if (!serial || !data || length == 0u)
        return 0u;
#if defined(RT_USB_DEVICE_CDC)
    if (usb_cdc)
    {
        struct rt_usbd_cdc_write request = {data, length};
        return rt_device_control(serial, RT_USBD_CDC_CTRL_TRY_WRITE, &request) == RT_EOK
                   ? length : 0u;
    }
#endif
    const rt_ssize_t count = rt_device_write(serial, 0, data, length);
    return count > 0 ? (size_t)count : 0u;
}
