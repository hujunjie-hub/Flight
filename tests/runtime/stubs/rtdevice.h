#ifndef TEST_RTDEVICE_H
#define TEST_RTDEVICE_H

#include <stddef.h>
#include <stdint.h>
#include <rtthread.h>

struct rt_device;
typedef struct rt_device *rt_device_t;
typedef rt_err_t (*rt_device_tx_complete_t)(rt_device_t device, void *buffer);
typedef rt_err_t (*rt_device_rx_indicate_t)(rt_device_t device, rt_size_t size);

struct rt_device {
    unsigned marker;
    rt_device_rx_indicate_t rx_indicate;
    uint8_t ref_count;
    unsigned type;
};

#define RT_DEVICE_OFLAG_RDONLY 0x01
#define RT_DEVICE_OFLAG_WRONLY 0x02
#define RT_DEVICE_OFLAG_RDWR 0x03
#define RT_DEVICE_FLAG_RDONLY 0x01
#define RT_DEVICE_FLAG_WRONLY 0x02
#define RT_DEVICE_FLAG_STANDALONE 0x04
#define RT_Device_Class_Sensor 1u
#define RT_Device_Class_Miscellaneous 2u
#define RT_Device_Class_MTD 3u
#define RT_DEVICE_CTRL_BASE(type) 0x1000u
#define RT_SERIAL_RX_NON_BLOCKING 0x10
#define RT_SERIAL_TX_NON_BLOCKING 0x20
#define RT_SERIAL_TX_BLOCKING 0x40
#define RT_SERIAL_CTRL_GET_CONFIG 1
#define RT_DEVICE_CTRL_CONFIG 2

struct serial_configure {
    uint32_t baud_rate;
    uint16_t rx_bufsz;
    uint16_t tx_bufsz;
};

rt_device_t rt_device_find(const char *name);
rt_err_t rt_device_control(rt_device_t device, int command, void *argument);
rt_err_t rt_device_open(rt_device_t device, int flags);
rt_err_t rt_device_close(rt_device_t device);
rt_err_t rt_device_set_rx_indicate(rt_device_t device, rt_device_rx_indicate_t callback);
rt_err_t rt_device_set_tx_complete(rt_device_t device, rt_device_tx_complete_t callback);
rt_ssize_t rt_device_read(rt_device_t device, int position, void *buffer, size_t size);
rt_ssize_t rt_device_write(rt_device_t device, int position, const void *buffer, size_t size);
rt_err_t rt_device_register(rt_device_t device, const char *name, int flags);

#endif
