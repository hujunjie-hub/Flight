/* FinSH diagnostics and console selection for this board. */
#include "adis16505.h"
#include "bmm350.h"
#include "bmp585.h"
#include "dshot.h"
#include "timer_capture.h"
#include "board_identity.h"
#include "drv_usart_dma.h"
#include <stdlib.h>

#ifdef RT_USING_FINSH
#include <finsh.h>

static void driver_status(void)
{
    rt_device_t dev;
    struct imu_stats imu;
    struct mag_stats mag;
    struct barometer_stats baro;
    struct timebase_stats tb;
    struct dshot_stats dshot;
    UartStats radio;
    UartStats rc;
    UartStats gnss;

    rt_kprintf("Flight driver devices (boot=%08x%08x)\n",
               (uint32_t)(board_boot_id() >> 32), (uint32_t)board_boot_id());

    dev = rt_device_find(TIMEBASE_DEVICE_NAME);
    if (dev && rt_device_control(dev, TIMEBASE_CTRL_GET_STATS, &tb) == RT_EOK)
    {
        rt_kprintf("timebase: tick=%u Hz lost=%u imu_capture=%u\n",
                   tb.tick_hz, tb.capture_lost, tb.imu_capture_enabled);
    }
    else
    {
        rt_kprintf("timebase: not available\n");
    }

    dev = rt_device_find(IMU_DEVICE_NAME);
    if (dev && rt_device_control(dev, IMU_CTRL_GET_STATS, &imu) == RT_EOK)
    {
        rt_kprintf("imu: received=%u dropped=%u errors=%u checksum=%u ring_drop=%u\n",
                   imu.received, imu.dropped, imu.errors, imu.checksum_errors,
                   imu.raw_dropped);
    }
    else
    {
        rt_kprintf("imu: not available\n");
    }

    dev = rt_device_find(MAG_DEVICE_NAME);
    if (dev && rt_device_control(dev, MAG_CTRL_GET_STATS, &mag) == RT_EOK)
    {
        rt_kprintf("mag_sensor: samples=%u errors=%u\n", mag.samples, mag.errors);
    }
    else
    {
        rt_kprintf("mag_sensor: not available\n");
    }

    dev = rt_device_find(BAROMETER_DEVICE_NAME);
    if (dev && rt_device_control(dev, BAROMETER_CTRL_GET_STATS, &baro) == RT_EOK)
    {
        rt_kprintf("barometer: samples=%u errors=%u drdy=%u missed=%u\n", baro.samples,
                   baro.errors, baro.drdy_captures, baro.drdy_missed);
    }
    else
    {
        rt_kprintf("barometer: not available\n");
    }

    dev = rt_device_find(DSHOT_DEVICE_NAME);
    if (dev && rt_device_control(dev, DSHOT_CTRL_GET_STATS, &dshot) == RT_EOK)
    {
        rt_kprintf("dshot: frames=%u faults=%u arr=%u active=%u pending=%u\n",
                   dshot.frames, dshot.faults, dshot.arr, dshot.active, dshot.pending);
    }
    else
    {
        rt_kprintf("dshot: not available\n");
    }

    if (uart_get_stats(USART2, &radio) == RT_EOK &&
        uart_get_stats(USART3, &rc) == RT_EOK &&
        uart_get_stats(UART4, &gnss) == RT_EOK)
    {
        rt_kprintf("uart2 rx=%u lost=%u err=%u; uart3 rx=%u lost=%u err=%u; uart4 rx=%u lost=%u err=%u\n",
                   radio.rx_bytes, radio.overwritten_bytes, radio.error_events,
                   rc.rx_bytes, rc.overwritten_bytes, rc.error_events,
                   gnss.rx_bytes, gnss.overwritten_bytes, gnss.error_events);
    }
}
MSH_CMD_EXPORT(driver_status, Show Flight driver status);

/* Read real samples from the three slow/fast sensors and print the decoded
 * physical values. Together with driver_status this separates "the driver
 * counts samples" from "the driver emits plausible measurements": a static
 * board must show |accel| ~ 9.8 m/s^2, near-zero gyro, a few tens of uT of
 * field and an indoor pressure around 100 kPa. */
/* rt_kprintf has no floating point / long long support, so physical values are
 * printed in fixed-point integer units (m°, mm/s^2, 0.01 °C, 0.01 uT). */
static int diag_scaled(double value, double scale)
{
    return (int)((value >= 0.0) ? (value * scale + 0.5) : (value * scale - 0.5));
}

static int driver_sample(int argc, char **argv)
{
    const int count = (argc > 1) ? atoi(argv[1]) : 1;
    rt_device_t imu = rt_device_find(IMU_DEVICE_NAME);
    rt_device_t baro = rt_device_find(BAROMETER_DEVICE_NAME);
    rt_device_t mag = rt_device_find(MAG_DEVICE_NAME);
    const Adis16505Encoding encoding = adis16505_default_encoding();
    const int loops = (count < 1) ? 1 : ((count > 200) ? 200 : count);

    for (int index = 0; index < loops; ++index)
    {
        struct imu_raw_sample imu_raw;
        struct barometer_raw_sample baro_raw;
        struct magnetometer_compensated mag_value;
        ImuReading imu_reading;
        BarometerReading baro_reading;
        bool imu_ok = false;
        bool baro_ok = false;
        bool mag_ok = false;

        /* The runtime tasks consume the same device queues, so a single poll can
         * legitimately find them empty; retry briefly instead of reporting a
         * driver failure. */
        for (unsigned attempt = 0; imu && !imu_ok && attempt < 10u; ++attempt)
        {
            if (rt_device_read(imu, 0, &imu_raw, sizeof(imu_raw)) == (rt_ssize_t)sizeof(imu_raw))
            {
                imu_ok = adis16505_decode_payload(&encoding, imu_raw.data, imu_raw.length,
                                                  &imu_reading) == SENSOR_OK;
            }
            if (!imu_ok)
            {
                rt_thread_mdelay(1);
            }
        }
        for (unsigned attempt = 0; baro && !baro_ok && attempt < 100u; ++attempt)
        {
            if (rt_device_read(baro, 0, &baro_raw, sizeof(baro_raw)) == (rt_ssize_t)sizeof(baro_raw))
            {
                baro_ok = bmp585_decode_payload(baro_raw.data, &baro_reading) == SENSOR_OK;
            }
            if (!baro_ok)
            {
                rt_thread_mdelay(1);
            }
        }
        for (unsigned attempt = 0; mag && !mag_ok && attempt < 100u; ++attempt)
        {
            mag_ok = rt_device_control(mag, MAG_CTRL_READ_COMPENSATED, &mag_value) == RT_EOK;
            if (!mag_ok)
            {
                rt_thread_mdelay(1);
            }
        }

        if (imu_ok)
        {
            rt_kprintf("imu tick=%u gyro_mdps=%d,%d,%d accel_mmps2=%d,%d,%d temp_cc=%d seq=%u\n",
                       (unsigned)(uint32_t)imu_raw.capture_tick,
                       diag_scaled(imu_reading.gyro_dps[0], 1000.0),
                       diag_scaled(imu_reading.gyro_dps[1], 1000.0),
                       diag_scaled(imu_reading.gyro_dps[2], 1000.0),
                       diag_scaled(imu_reading.accel_mps2[0], 1000.0),
                       diag_scaled(imu_reading.accel_mps2[1], 1000.0),
                       diag_scaled(imu_reading.accel_mps2[2], 1000.0),
                       diag_scaled((double)imu_reading.temperature_c, 100.0),
                       (unsigned)imu_raw.sequence);
        }
        else
        {
            rt_kprintf("imu sample unavailable\n");
        }
        if (baro_ok)
        {
            rt_kprintf("baro tick=%u pressure_pa=%d temp_cc=%d drdy=%u seq=%u\n",
                       (unsigned)(uint32_t)baro_raw.capture_tick,
                       diag_scaled(baro_reading.pressure_pa, 1.0),
                       diag_scaled(baro_reading.temperature_c, 100.0),
                       (unsigned)(baro_raw.flags & 1u), (unsigned)baro_raw.sequence);
        }
        else
        {
            rt_kprintf("baro sample unavailable\n");
        }
        if (mag_ok)
        {
            rt_kprintf("mag ut_cu=%d,%d,%d temp_cc=%d\n",
                       diag_scaled((double)mag_value.xyz_ut[0], 100.0),
                       diag_scaled((double)mag_value.xyz_ut[1], 100.0),
                       diag_scaled((double)mag_value.xyz_ut[2], 100.0),
                       diag_scaled((double)mag_value.temperature_c, 100.0));
        }
        else
        {
            rt_kprintf("mag sample unavailable\n");
        }
        if (index + 1 < loops)
        {
            rt_thread_mdelay(20);
        }
    }
    return RT_EOK;
}
MSH_CMD_EXPORT(driver_sample, Print decoded IMU/barometer/magnetometer samples);

#if defined(BSP_USING_USBD) && defined(RT_USB_DEVICE_CDC)
#include <rtdevice.h>
#include <shell.h>
#include <string.h>

static int flight_console(int argc, char **argv)
{
    const char *name;
    if (argc == 2 && strcmp(argv[1], "usb") == 0)
    {
        rt_device_t usb = rt_device_find("vcom");
        rt_bool_t connected = RT_FALSE;
        if (!usb || rt_device_control(usb, RT_USBD_CLASS_CTRL_CONNECTED, &connected) != RT_EOK ||
            !connected)
        {
            rt_kprintf("Open the USB virtual serial port first.\n");
            return -RT_ERROR;
        }
        name = "vcom";
    }
    else if (argc == 2 && strcmp(argv[1], "uart") == 0)
    {
        name = RT_CONSOLE_DEVICE_NAME;
    }
    else
    {
        rt_kprintf("flight_console usb|uart\n");
        return -RT_EINVAL;
    }
    finsh_set_device(name);
    const char *active = finsh_get_device();
    if (active && strcmp(active, name) == 0)
    {
        rt_console_set_device(name);
        rt_kprintf("Flight console on %s\n", name);
        return RT_EOK;
    }
    return -RT_EIO;
}
MSH_CMD_EXPORT(flight_console, Select the USB or UART maintenance console);
#endif
#endif
