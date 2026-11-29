#include "data_radio.h"

#include "board_device.h"
#include <rtdevice.h>

static rt_device_t radio;
static uint8_t tx_callback_registered;
static volatile bool tx_busy;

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

    /* A previous open may have succeeded while callback registration or the
     * subsequent close failed. Keep that exact handle and retry only the
     * missing ownership transition; never open the same device twice. */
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
    if (!device || rt_device_control(device, RT_SERIAL_CTRL_GET_CONFIG, &config) != RT_EOK)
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

    /* Record device ownership immediately after OPEN. If callback setup fails
     * and CLOSE also fails, a later open/close can still recover this handle. */
    radio = device;
    tx_busy = false;
    if (rt_device_set_tx_complete(radio, tx_complete) != RT_EOK)
    {
        if (rt_device_close(radio) == RT_EOK)
        {
            radio = RT_NULL;
        }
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

    if (rt_device_close(radio) != RT_EOK)
    {
        return false;
    }

    radio = RT_NULL;
    tx_busy = false;
    return true;
}

size_t data_radio_read(uint8_t *buffer, size_t capacity)
{
    if (!radio || !buffer || capacity == 0u)
        return 0u;
    const rt_ssize_t count = rt_device_read(radio, 0, buffer, capacity);
    return count > 0 ? (size_t)count : 0u;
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
