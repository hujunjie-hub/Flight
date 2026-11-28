/* Host transport double for the GNSS adapter tests (see gnss_host_stubs.h).
 * The rt_device signatures are the ones declared by tests/runtime/stubs. */
#include "gnss_host_stubs.h"

#include <rtthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define GNSS_HOST_RX_CAPACITY 16384u

static uint8_t g_rx[GNSS_HOST_RX_CAPACITY];
static size_t g_rx_length;
static size_t g_rx_offset;
static unsigned g_writes;
static int g_config_ok = 1;

void gnss_host_uart_reset(void)
{
    g_rx_length = 0u;
    g_rx_offset = 0u;
    g_writes = 0u;
    g_config_ok = 1;
}

void gnss_host_uart_push(const char *frame)
{
    const size_t length = frame ? strlen(frame) : 0u;
    if (length == 0u) {
        return;
    }
    if (length > GNSS_HOST_RX_CAPACITY - g_rx_length) {
        fprintf(stderr, "gnss_host_uart_push: queue overflow\n");
        exit(2);
    }
    memcpy(g_rx + g_rx_length, frame, length);
    g_rx_length += length;
}

unsigned gnss_host_uart_writes(void)
{
    return g_writes;
}

void gnss_host_uart_set_config_ok(int ok)
{
    g_config_ok = ok;
}

rt_device_t rt_device_find(const char *name)
{
    (void)name;
    /* Opaque non-NULL handle: the stubs below never dereference it. */
    return (rt_device_t)(uintptr_t)1u;
}

rt_err_t rt_device_open(rt_device_t device, rt_uint16_t flags)
{
    (void)device;
    (void)flags;
    return g_config_ok ? RT_EOK : -RT_ERROR;
}

rt_err_t rt_device_close(rt_device_t device)
{
    (void)device;
    return RT_EOK;
}

rt_err_t rt_device_control(rt_device_t device, int command, void *argument)
{
    (void)device;
    if (command == RT_SERIAL_CTRL_GET_CONFIG && argument != NULL && g_config_ok) {
        struct serial_configure *config = (struct serial_configure *)argument;
        memset(config, 0, sizeof(*config));
        config->baud_rate = 460800u;
        return RT_EOK;
    }
    return -RT_ERROR;
}

rt_ssize_t rt_device_read(rt_device_t device, int position, void *buffer, size_t length)
{
    (void)device;
    (void)position;
    const size_t pending = g_rx_length - g_rx_offset;
    size_t count = pending < length ? pending : length;
    if (count == 0u) {
        g_rx_length = 0u;
        g_rx_offset = 0u;
        return 0;
    }
    memcpy(buffer, g_rx + g_rx_offset, count);
    g_rx_offset += count;
    if (g_rx_offset >= g_rx_length) {
        g_rx_length = 0u;
        g_rx_offset = 0u;
    }
    return (rt_ssize_t)count;
}

rt_ssize_t rt_device_write(rt_device_t device, int position, const void *buffer, size_t length)
{
    (void)device;
    (void)position;
    (void)buffer;
    ++g_writes;
    return (rt_ssize_t)length;
}

rt_base_t rt_hw_interrupt_disable(void)
{
    return 0;
}

void rt_hw_interrupt_enable(rt_base_t level)
{
    (void)level;
}
