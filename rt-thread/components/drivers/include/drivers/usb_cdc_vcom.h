#ifndef RT_USB_CDC_VCOM_H
#define RT_USB_CDC_VCOM_H

#include <rtdevice.h>

/* Queue the entire binary record, or return an error without queuing bytes. */
#define RT_USBD_CDC_CTRL_TRY_WRITE (RT_DEVICE_CTRL_BASE(USBDevice) + 1)

struct rt_usbd_cdc_write
{
    const rt_uint8_t *data;
    rt_size_t size;
};

#endif
