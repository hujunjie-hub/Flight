#include "pg7_led.h"
#include <board.h>
#include <rtdevice.h>

static struct rt_device pg7_led_device;

static rt_err_t pg7_led_init(rt_device_t dev)
{
    (void)dev;
    /* LED2's anode is fed from 3.3 V through R10, and PG7 sinks its current.
     * Preload the inactive high level before enabling the output. */
    rt_pin_write(PG7_LED_PIN, PIN_HIGH);
    rt_pin_mode(PG7_LED_PIN, PIN_MODE_OUTPUT);
    return RT_EOK;
}

static rt_err_t pg7_led_open(rt_device_t dev, rt_uint16_t oflag)
{
    if ((oflag & RT_DEVICE_OFLAG_RDWR) != RT_DEVICE_OFLAG_WRONLY)
        return -RT_EINVAL;
    dev->open_flag = RT_DEVICE_OFLAG_WRONLY;
    return RT_EOK;
}

static rt_err_t pg7_led_close(rt_device_t dev)
{
    (void)dev;
    rt_pin_write(PG7_LED_PIN, PIN_HIGH);
    return RT_EOK;
}

static rt_ssize_t pg7_led_write(rt_device_t dev, rt_off_t pos, const void *buffer, rt_size_t size)
{
    (void)dev;
    if (pos != 0 || !buffer || size != sizeof(rt_uint8_t))
        return -RT_EINVAL;
    const rt_uint8_t lit = *(const rt_uint8_t *)buffer;
    if (lit > 1u)
        return -RT_EINVAL;
    rt_pin_write(PG7_LED_PIN, lit ? PIN_LOW : PIN_HIGH);
    return sizeof(lit);
}

static const struct rt_device_ops pg7_led_ops = {
    .init = pg7_led_init,
    .open = pg7_led_open,
    .close = pg7_led_close,
    .write = pg7_led_write,
};

static int pg7_led_register(void)
{
    pg7_led_device.type = RT_Device_Class_Miscellaneous;
    pg7_led_device.ops = &pg7_led_ops;
    return rt_device_register(&pg7_led_device, PG7_LED_DEVICE_NAME,
                              RT_DEVICE_FLAG_WRONLY | RT_DEVICE_FLAG_STANDALONE);
}
INIT_DEVICE_EXPORT(pg7_led_register);
