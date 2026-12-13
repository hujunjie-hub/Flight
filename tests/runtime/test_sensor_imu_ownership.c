#include <assert.h>
#include <stdio.h>
#include <string.h>
#include <rtdevice.h>
#include "sample_acquisition/sensor_input.h"
#include "adis16505.h"

static struct rt_device device;
static unsigned device_open, open_calls, close_calls, close_failures;
static unsigned capture_stop_failures;
static unsigned rx_register_failures, rx_unregister_calls, rx_unregister_failures;
static unsigned mq_init_calls, mq_init_failures, mq_detach_calls, mq_detach_failures;
static unsigned notify_calls;

rt_device_t rt_device_find(const char *name)
{
    assert(strcmp(name, IMU_DEVICE_NAME) == 0);
    return &device;
}
rt_err_t rt_device_open(rt_device_t dev, int flags)
{
    assert(dev == &device && flags == (RT_DEVICE_OFLAG_RDONLY | IMU_OFLAG_DEFER_CAPTURE));
    ++open_calls;
    device_open = 1u;
    return RT_EOK;
}
rt_err_t rt_device_close(rt_device_t dev)
{
    assert(dev == &device);
    ++close_calls;
    if (!device_open) return RT_ERROR;
    device_open = 0u;
    if (close_failures) { --close_failures; return RT_EIO; }
    return RT_EOK;
}
rt_err_t rt_device_set_rx_indicate(rt_device_t dev, rt_device_rx_indicate_t callback)
{
    assert(dev == &device);
    if (!callback)
    {
        ++rx_unregister_calls;
        if (rx_unregister_failures) { --rx_unregister_failures; return RT_EIO; }
    }
    else if (rx_register_failures)
    {
        --rx_register_failures;
        return RT_EIO;
    }
    dev->rx_indicate = callback;
    return RT_EOK;
}
rt_err_t rt_device_control(rt_device_t dev, int command, void *argument)
{
    assert(dev == &device && device_open && command == IMU_CTRL_STOP_CAPTURE && argument == RT_NULL);
    if (capture_stop_failures) { --capture_stop_failures; return RT_EIO; }
    return RT_EOK;
}
rt_ssize_t rt_device_read(rt_device_t dev, int pos, void *buffer, size_t size)
{ (void)dev; (void)pos; (void)buffer; (void)size; return 0; }
rt_ssize_t rt_device_write(rt_device_t dev, int pos, const void *buffer, size_t size)
{ (void)dev; (void)pos; (void)buffer; (void)size; return 0; }
rt_err_t rt_device_register(rt_device_t dev, const char *name, int flags)
{ (void)dev; (void)name; (void)flags; return RT_EOK; }
rt_err_t rt_device_set_tx_complete(rt_device_t dev, rt_device_tx_complete_t callback)
{ (void)dev; (void)callback; return RT_EOK; }

rt_err_t rt_mq_init(struct rt_messagequeue *mq, const char *name, void *pool,
                    rt_size_t msg_size, rt_size_t pool_size, unsigned flag)
{
    (void)pool; (void)msg_size; (void)pool_size; (void)flag;
    ++mq_init_calls;
    if (mq_init_failures) { --mq_init_failures; return RT_EIO; }
    mq->name = name;
    mq->initialized = 1;
    return RT_EOK;
}
rt_err_t rt_mq_detach(struct rt_messagequeue *mq)
{
    assert(mq && mq->initialized);
    ++mq_detach_calls;
    if (mq_detach_failures) { --mq_detach_failures; return RT_EIO; }
    mq->initialized = 0;
    return RT_EOK;
}

static void notified(void) { ++notify_calls; }
static void reset_counters(void)
{
    assert(!device_open && device.rx_indicate == RT_NULL);
    open_calls = close_calls = close_failures = 0u;
    capture_stop_failures = 0u;
    rx_register_failures = rx_unregister_calls = rx_unregister_failures = 0u;
    mq_init_calls = mq_init_failures = mq_detach_calls = mq_detach_failures = 0u;
    notify_calls = 0u;
}

static void test_queue_init_failure_rolls_back_device_open(void)
{
    reset_counters();
    mq_init_failures = 1u;
    capture_stop_failures = 1u;

    assert(sensor_imu_start(notified) == STATUS_NOT_READY);
    assert(open_calls == 1u && device_open);
    assert(mq_init_calls == 1u && mq_detach_calls == 0u);
    assert(rx_unregister_calls == 0u && device.rx_indicate == RT_NULL);
    assert(close_calls == 0u && device_open);

    /* A failed capture stop retains the open reference for rollback. */
    assert(sensor_imu_start(notified) == STATUS_NOT_READY);
    assert(open_calls == 1u);
    assert(sensor_imu_stop() == STATUS_OK);
    assert(!device_open && close_calls == 1u);
}

static void test_rx_registration_failure_retains_queue_for_retry(void)
{
    reset_counters();
    rx_register_failures = 1u;
    mq_detach_failures = 1u;

    assert(sensor_imu_start(notified) == STATUS_NOT_READY);
    assert(open_calls == 1u && device_open);
    assert(device.rx_indicate == RT_NULL);
    assert(mq_init_calls == 1u && mq_detach_calls == 1u);
    assert(rx_unregister_calls == 0u && close_calls == 0u);

    /* The failed queue Detach is still owned; a second Start is forbidden. */
    assert(sensor_imu_start(notified) == STATUS_NOT_READY);
    assert(open_calls == 1u);
    assert(sensor_imu_stop() == STATUS_OK);
    assert(mq_detach_calls == 2u);
    assert(rx_unregister_calls == 1u && close_calls == 1u);
    assert(!device_open && device.rx_indicate == RT_NULL);
}

static void test_rx_unregister_failure_retains_callback_owner(void)
{
    reset_counters();
    assert(sensor_imu_start(notified) == STATUS_OK);
    assert(device_open && device.rx_indicate);
    device.rx_indicate(&device, 1u);
    assert(notify_calls == 1u);

    rx_unregister_failures = 1u;
    assert(sensor_imu_stop() == STATUS_NOT_READY);
    assert(device.rx_indicate != RT_NULL);
    assert(device_open && close_calls == 0u && mq_detach_calls == 1u);
    /* The device callback remains installed, but the owner callback has already
     * been revoked, so a late RX indication cannot reach Runtime. */
    device.rx_indicate(&device, 1u);
    assert(notify_calls == 1u);
    assert(sensor_imu_start(notified) == STATUS_NOT_READY);

    assert(sensor_imu_stop() == STATUS_OK);
    assert(device.rx_indicate == RT_NULL && !device_open && close_calls == 1u);
    assert(sensor_imu_stop() == STATUS_OK && close_calls == 1u);
}

static void test_queue_detach_failure_blocks_callback_and_close(void)
{
    reset_counters();
    assert(sensor_imu_start(notified) == STATUS_OK);
    mq_detach_failures = 1u;
    assert(sensor_imu_stop() == STATUS_NOT_READY);
    assert(device.rx_indicate != RT_NULL);
    assert(device_open && rx_unregister_calls == 0u && close_calls == 0u);

    assert(sensor_imu_stop() == STATUS_OK);
    assert(device.rx_indicate == RT_NULL);
    assert(!device_open && rx_unregister_calls == 1u && close_calls == 1u);
}

static void test_device_close_failure_consumes_reference_once(void)
{
    reset_counters();
    assert(sensor_imu_start(notified) == STATUS_OK);
    close_failures = 1u;
    assert(sensor_imu_stop() == STATUS_NOT_READY);
    assert(device.rx_indicate == RT_NULL && !device_open && close_calls == 1u);
    assert(sensor_imu_stop() == STATUS_OK);
    assert(!device_open && close_calls == 1u);
    assert(sensor_imu_start(notified) == STATUS_OK);
    assert(sensor_imu_stop() == STATUS_OK);
    assert(!device_open && close_calls == 2u);
    assert(sensor_imu_stop() == STATUS_OK && close_calls == 2u);
}

int main(void)
{
    test_queue_init_failure_rolls_back_device_open();
    test_rx_registration_failure_retains_queue_for_retry();
    test_rx_unregister_failure_retains_callback_owner();
    test_queue_detach_failure_blocks_callback_and_close();
    test_device_close_failure_consumes_reference_once();
    puts("IMU RX ownership tests: PASS");
    return 0;
}
