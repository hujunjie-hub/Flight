#ifndef TEST_RTDEVICE_H
#define TEST_RTDEVICE_H
#include <rtthread.h>
struct rt_device;
typedef struct rt_device *rt_device_t;
typedef rt_err_t (*rt_device_tx_complete_t)(rt_device_t device, void *buffer);
typedef rt_err_t (*rt_device_rx_indicate_t)(rt_device_t device, rt_size_t size);
struct rt_device_ops {
    rt_err_t (*init)(rt_device_t dev);
    rt_err_t (*open)(rt_device_t dev, rt_uint16_t oflag);
    rt_err_t (*close)(rt_device_t dev);
    rt_ssize_t (*read)(rt_device_t dev, rt_off_t pos, void *buffer, rt_size_t size);
    rt_ssize_t (*write)(rt_device_t dev, rt_off_t pos, const void *buffer, rt_size_t size);
    rt_err_t (*control)(rt_device_t dev, int cmd, void *args);
};
struct rt_device {
    unsigned marker;
    rt_uint16_t ref_count;
    rt_uint16_t type;
    const struct rt_device_ops *ops;
    rt_device_rx_indicate_t rx_indicate;
};
#define RT_DEVICE_OFLAG_RDONLY 0x01u
#define RT_DEVICE_OFLAG_WRONLY 0x02u
#define RT_DEVICE_OFLAG_RDWR 0x03u
#define RT_DEVICE_FLAG_RDONLY 0x01u
#define RT_DEVICE_FLAG_WRONLY 0x02u
#define RT_DEVICE_FLAG_STANDALONE 0x04u
#define RT_Device_Class_Sensor 1u
#define RT_Device_Class_Miscellaneous 2u
#define RT_DEVICE_CTRL_BASE(type) 0x1000u
#define RT_SERIAL_RX_NON_BLOCKING 0x10u
#define RT_SERIAL_TX_NON_BLOCKING 0x20u
#define RT_SERIAL_CTRL_GET_CONFIG 1
#define RT_DEVICE_CTRL_CONFIG 2
struct serial_configure { uint32_t baud_rate; };
rt_device_t rt_device_find(const char *name);
rt_err_t rt_device_control(rt_device_t device, int command, void *argument);
rt_err_t rt_device_open(rt_device_t device, rt_uint16_t flags);
rt_err_t rt_device_close(rt_device_t device);
rt_err_t rt_device_set_rx_indicate(rt_device_t device, rt_device_rx_indicate_t callback);
rt_err_t rt_device_set_tx_complete(rt_device_t device, rt_device_tx_complete_t callback);
rt_ssize_t rt_device_read(rt_device_t device, rt_off_t position, void *buffer, rt_size_t size);
rt_ssize_t rt_device_write(rt_device_t device, rt_off_t position, const void *buffer, rt_size_t size);
rt_err_t rt_device_register(rt_device_t device, const char *name, rt_uint16_t flags);
#define INIT_DEVICE_EXPORT(fn) \
    static int (* const __init_export_##fn)(void) __attribute__((used)) = fn
#endif
