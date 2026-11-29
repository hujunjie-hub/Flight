#ifndef TEST_RTDEVICE_H
#define TEST_RTDEVICE_H

#include <stddef.h>
#include <stdint.h>

typedef int rt_err_t;
typedef long rt_ssize_t;
typedef struct rt_device *rt_device_t;
typedef rt_err_t (*rt_device_tx_complete_t)(rt_device_t device, void *buffer);

#define RT_EOK 0
#define RT_NULL ((void *)0)
#define RT_DEVICE_OFLAG_RDWR 0x03
#define RT_SERIAL_RX_NON_BLOCKING 0x10
#define RT_SERIAL_TX_NON_BLOCKING 0x20
#define RT_SERIAL_CTRL_GET_CONFIG 1
#define RT_DEVICE_CTRL_CONFIG 2

struct serial_configure {
    uint32_t baud_rate;
};

struct rt_device {
    unsigned marker;
};

rt_device_t rt_device_find(const char *name);
rt_err_t rt_device_control(rt_device_t device, int command, void *argument);
rt_err_t rt_device_open(rt_device_t device, int flags);
rt_err_t rt_device_close(rt_device_t device);
rt_err_t rt_device_set_tx_complete(rt_device_t device, rt_device_tx_complete_t callback);
rt_ssize_t rt_device_read(rt_device_t device, int position, void *buffer, size_t size);
rt_ssize_t rt_device_write(rt_device_t device, int position, const void *buffer, size_t size);

#endif
