#include "data_radio.h"

#include "board_device.h"
#include <rtdevice.h>

static rt_device_t radio;
static uint8_t tx_callback_registered;
static volatile bool tx_busy;

static bool close_reference(void)
{
    rt_device_t device = radio;
    /* The RT-Thread device core consumes this reference before calling the
     * driver. Retrying the driver's final CLOSE through the same handle would
     * fail at ref_count == 0. */
    radio = RT_NULL;
    tx_callback_registered = 0u;
    tx_busy = false;
    const rt_err_t result = rt_device_close(device);
    return result == RT_EOK || result == -RT_ENOSYS;
}

static rt_err_t tx_complete(rt_device_t device, void *buffer)
{
    (void)device;
    (void)buffer;
    tx_busy = false;
    return RT_EOK;
}

bool data_radio_open(void)
{
    struct serial_configure config;
    rt_device_t device;

    /* A live reference can remain after a retryable callback failure. */
    if (radio)
    {
        if (tx_callback_registered)
        {
            return true;
        }
        if (rt_device_set_tx_complete(radio, tx_complete) != RT_EOK)
        {
            return false;
        }
        tx_callback_registered = 1u;
        return true;
    }

    device = rt_device_find(TELEMETRY_UART_NAME);
    if (!device || device->ref_count ||
        rt_device_control(device, RT_SERIAL_CTRL_GET_CONFIG, &config) != RT_EOK)
    {
        return false;
    }
    if (config.baud_rate != 115200u)
    {
        config.baud_rate = 115200u;
        if (rt_device_control(device, RT_DEVICE_CTRL_CONFIG, &config) != RT_EOK)
        {
            return false;
        }
    }
    if (rt_device_open(device, RT_DEVICE_OFLAG_RDWR | RT_SERIAL_RX_NON_BLOCKING |
                       RT_SERIAL_TX_NON_BLOCKING) != RT_EOK)
    {
        return false;
    }

    /* Record ownership before publishing the completion callback. */
    radio = device;
    tx_busy = false;
    if (rt_device_set_tx_complete(radio, tx_complete) != RT_EOK)
    {
        (void)close_reference();
        return false;
    }

    tx_callback_registered = 1u;
    return true;
}

bool data_radio_close(void)
{
    if (!radio)
    {
        tx_callback_registered = 0u;
        tx_busy = false;
        return true;
    }

    /* The serial driver owns an in-flight DMA transfer until its completion
     * callback runs. Do not unregister that callback or close its device while
     * the transfer is outstanding; Runtime remains STOPPING and may retry. */
    if (tx_busy)
    {
        return false;
    }

    if (tx_callback_registered)
    {
        if (rt_device_set_tx_complete(radio, RT_NULL) != RT_EOK)
        {
            return false;
        }
        tx_callback_registered = 0u;
    }

    return close_reference();
}

size_t data_radio_read(uint8_t *buffer, size_t capacity)
{
    if (!radio || !buffer || capacity == 0u)
        return 0u;
    const rt_ssize_t count = rt_device_read(radio, 0, buffer, capacity);
    return count > 0 ? (size_t)count : 0u;
}

bool data_radio_stop(void)
{
    if (radio && tx_busy) {
        if (rt_device_control(radio, FLIGHT_UART_CTRL_ABORT_TX, RT_NULL) != RT_EOK)
            return false;
        tx_busy = false;
    }
    return data_radio_close();
}

bool data_radio_tx_busy(void)
{
    return tx_busy;
}

size_t data_radio_write(const uint8_t *data, size_t length)
{
    if (!radio || !tx_callback_registered || tx_busy || !data || length == 0u)
        return 0u;
    /* Serial V2 copies into the TX FIFO. Wait for completion so each new
     * frame starts with the full FIFO capacity available. */
    tx_busy = true;
    const rt_ssize_t count = rt_device_write(radio, 0, data, length);
    if (count <= 0)
    {
        tx_busy = false;
        return 0u;
    }
    return (size_t)count;
}
