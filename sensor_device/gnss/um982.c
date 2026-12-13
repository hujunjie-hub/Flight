#include "um982.h"
#include "board_device.h"
#include <string.h>
#if defined(BSP_USING_FLIGHT_DRIVERS)
#include <board.h>
#include "drv_usart_dma.h"
#endif

rt_device_t um982_open(void)
{
    struct serial_configure config;
    rt_device_t device = rt_device_find(GNSS_UART_NAME);
    if (!device || device->ref_count ||
        rt_device_control(device, RT_SERIAL_CTRL_GET_CONFIG, &config) != RT_EOK)
    {
        return RT_NULL;
    }
#if defined(BSP_USING_FLIGHT_DRIVERS)
    const rt_size_t tx_buffer_size = 2048u;
    if (config.baud_rate != 460800u || config.tx_bufsz != tx_buffer_size)
#else
    if (config.baud_rate != 460800u)
#endif
    {
        config.baud_rate = 460800u;
#if defined(BSP_USING_FLIGHT_DRIVERS)
        config.tx_bufsz = tx_buffer_size;
#endif
        if (rt_device_control(device, RT_DEVICE_CTRL_CONFIG, &config) != RT_EOK)
        {
            return RT_NULL;
        }
    }
#if defined(BSP_USING_FLIGHT_DRIVERS)
    const rt_uint16_t tx_mode = RT_SERIAL_TX_NON_BLOCKING;
#else
    const rt_uint16_t tx_mode = RT_SERIAL_TX_BLOCKING;
#endif
    return rt_device_open(device, RT_DEVICE_OFLAG_RDWR | RT_SERIAL_RX_NON_BLOCKING |
                          tx_mode) == RT_EOK ? device : RT_NULL;
}

bool um982_request_navigation_logs(rt_device_t device, const char *port, rt_size_t *offset)
{
    static char command[64];
    static rt_size_t command_length;
    if (!device || !port || !offset)
    {
        return false;
    }
    if (*offset == 0u)
    {
        static const char prefix[] = "BESTNAVA ";
        static const char middle[] = " 0.1\r\nRECTIMEA ";
        static const char suffix[] = " 1\r\nCONFIG\r\n";
        const rt_size_t port_length = strlen(port);
        const rt_size_t total = (sizeof(prefix) - 1u) + port_length + (sizeof(middle) - 1u) +
                                port_length + (sizeof(suffix) - 1u);
        if (port_length == 0u || port_length > 8u || total >= sizeof(command))
        {
            return false;
        }
        rt_size_t cursor = 0u;
        memcpy(&command[cursor], prefix, sizeof(prefix) - 1u);
        cursor += sizeof(prefix) - 1u;
        memcpy(&command[cursor], port, port_length);
        cursor += port_length;
        memcpy(&command[cursor], middle, sizeof(middle) - 1u);
        cursor += sizeof(middle) - 1u;
        memcpy(&command[cursor], port, port_length);
        cursor += port_length;
        memcpy(&command[cursor], suffix, sizeof(suffix) - 1u);
        cursor += sizeof(suffix) - 1u;
        command[cursor] = '\0';
        command_length = cursor;
    }
    if (*offset >= command_length)
    {
        return false;
    }
    const rt_size_t remaining = command_length - *offset;
    const rt_ssize_t written = rt_device_write(device, 0, command + *offset, remaining);
    if (written == (rt_ssize_t)remaining)
    {
        *offset = 0;
        return true;
    }
    if (written > 0 && (rt_size_t)written < remaining)
    {
        *offset += (rt_size_t)written;
    }
    return false;
}

bool um982_rx_losses(uint32_t *overwritten, uint32_t *errors)
{
#if defined(BSP_USING_FLIGHT_DRIVERS)
    UartStats stats;
    rt_base_t level = rt_hw_interrupt_disable();
    const int result = uart_get_stats(UART4, &stats);
    rt_hw_interrupt_enable(level);
    if (result == RT_EOK)
    {
        *overwritten = stats.overwritten_bytes;
        *errors = stats.error_events;
        return true;
    }
#else
    (void)overwritten;
    (void)errors;
#endif
    return false;
}

#if defined(BSP_USING_FLIGHT_DRIVERS)
/* Fixed board connections: PC1 supply enable and PC0 module status. */
static int gnss_power_init(void)
{
    rt_pin_mode(GNSS_POWER_PIN, PIN_MODE_OUTPUT);
    rt_pin_write(GNSS_POWER_PIN, PIN_HIGH);
    rt_pin_mode(GNSS_STATUS_PIN, PIN_MODE_INPUT);
    return RT_EOK;
}
INIT_DEVICE_EXPORT(gnss_power_init);
#endif
