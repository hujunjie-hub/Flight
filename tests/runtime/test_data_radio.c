#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "data_radio.h"
#include "board_device.h"
#include <rtdevice.h>

static struct rt_device device;
static struct serial_configure device_config;
static rt_device_tx_complete_t registered_callback;
static unsigned find_calls;
static unsigned open_calls;
static unsigned close_calls;
static unsigned register_calls;
static unsigned unregister_calls;
static unsigned fail_open;
static unsigned fail_close;
static unsigned fail_register;
static unsigned fail_unregister;
static unsigned fail_get_config;
static unsigned fail_set_config;
static unsigned fail_abort, abort_calls;

static void reset_mocks(void)
{
    assert(data_radio_close());
    memset(&device, 0, sizeof(device));
    device_config.baud_rate = 57600u;
    registered_callback = RT_NULL;
    find_calls = 0u;
    open_calls = 0u;
    close_calls = 0u;
    register_calls = 0u;
    unregister_calls = 0u;
    fail_open = 0u;
    fail_close = 0u;
    fail_register = 0u;
    fail_unregister = 0u;
    fail_get_config = 0u;
    fail_set_config = 0u;
    fail_abort = abort_calls = 0u;
}

rt_device_t rt_device_find(const char *name)
{
    assert(name && strcmp(name, "uart_telemetry_test") == 0);
    ++find_calls;
    return &device;
}

rt_err_t rt_device_control(rt_device_t target, int command, void *argument)
{
    assert(target == &device);
    if (command == FLIGHT_UART_CTRL_ABORT_TX) {
        assert(!argument && target->ref_count && registered_callback);
        ++abort_calls;
        if (fail_abort) {
            --fail_abort;
            return RT_ERROR;
        }
        return RT_EOK;
    }
    if (command == RT_SERIAL_CTRL_GET_CONFIG)
    {
        if (fail_get_config)
        {
            --fail_get_config;
            return -1;
        }
        *(struct serial_configure *)argument = device_config;
        return RT_EOK;
    }
    if (command == RT_DEVICE_CTRL_CONFIG)
    {
        if (fail_set_config)
        {
            --fail_set_config;
            return -1;
        }
        device_config = *(struct serial_configure *)argument;
        return RT_EOK;
    }
    return -1;
}

rt_err_t rt_device_open(rt_device_t target, int flags)
{
    assert(target == &device);
    assert((flags & RT_DEVICE_OFLAG_RDWR) == RT_DEVICE_OFLAG_RDWR);
    ++open_calls;
    if (fail_open)
    {
        --fail_open;
        return -1;
    }
    ++target->ref_count;
    return RT_EOK;
}

rt_err_t rt_device_close(rt_device_t target)
{
    assert(target == &device);
    ++close_calls;
    if (!target->ref_count)
        return RT_ERROR;
    --target->ref_count;
    if (fail_close)
    {
        --fail_close;
        return -1;
    }
    return RT_EOK;
}

rt_err_t rt_device_set_tx_complete(rt_device_t target, rt_device_tx_complete_t callback)
{
    assert(target == &device);
    if (callback)
    {
        ++register_calls;
        if (fail_register)
        {
            --fail_register;
            return -1;
        }
        registered_callback = callback;
        return RT_EOK;
    }

    ++unregister_calls;
    if (fail_unregister)
    {
        --fail_unregister;
        return -1;
    }
    registered_callback = RT_NULL;
    return RT_EOK;
}

rt_ssize_t rt_device_read(rt_device_t target, int position, void *buffer, size_t size)
{
    (void)target;
    (void)position;
    (void)buffer;
    (void)size;
    return 0;
}

rt_ssize_t rt_device_write(rt_device_t target, int position, const void *buffer, size_t size)
{
    assert(target == &device);
    (void)position;
    assert(buffer && size != 0u);
    return (rt_ssize_t)size;
}

static void test_normal_open_close_is_idempotent(void)
{
    reset_mocks();
    assert(data_radio_open());
    assert(open_calls == 1u && register_calls == 1u);
    assert(registered_callback != RT_NULL);
    assert(device_config.baud_rate == 115200u);
    assert(data_radio_close());
    assert(unregister_calls == 1u && close_calls == 1u);
    assert(registered_callback == RT_NULL);
    assert(data_radio_close());
    assert(unregister_calls == 1u && close_calls == 1u);
}

static void test_unregister_failure_retains_callback_and_handle(void)
{
    reset_mocks();
    assert(data_radio_open());
    fail_unregister = 1u;
    assert(!data_radio_close());
    assert(unregister_calls == 1u && close_calls == 0u);
    assert(registered_callback != RT_NULL);

    assert(data_radio_close());
    assert(unregister_calls == 2u && close_calls == 1u);
    assert(registered_callback == RT_NULL);
}

static void test_close_error_consumes_reference_without_retry(void)
{
    reset_mocks();
    assert(data_radio_open());
    fail_close = 1u;
    assert(!data_radio_close());
    assert(unregister_calls == 1u && close_calls == 1u);
    assert(registered_callback == RT_NULL && device.ref_count == 0u);

    assert(data_radio_close());
    assert(unregister_calls == 1u && close_calls == 1u);
    assert(data_radio_open() && open_calls == 2u && device.ref_count == 1u);
    assert(data_radio_close());
}

static void test_failed_callback_and_close_can_reopen(void)
{
    reset_mocks();
    fail_register = 1u;
    fail_close = 1u;
    assert(!data_radio_open());
    assert(open_calls == 1u && register_calls == 1u && close_calls == 1u);
    assert(registered_callback == RT_NULL && device.ref_count == 0u);

    /* The failed final close consumed the reference. Acquire a new one. */
    assert(data_radio_open());
    assert(open_calls == 2u && register_calls == 2u && device.ref_count == 1u);
    assert(data_radio_close());
}

static void test_failed_callback_setup_and_successful_close_can_reopen(void)
{
    reset_mocks();
    fail_register = 1u;
    assert(!data_radio_open());
    assert(open_calls == 1u && close_calls == 1u);
    assert(data_radio_open());
    assert(open_calls == 2u && register_calls == 2u);
    assert(data_radio_close());
}

static void test_inflight_tx_blocks_close_until_callback(void)
{
    const uint8_t frame[] = {1u, 2u, 3u};

    reset_mocks();
    assert(data_radio_open());
    assert(data_radio_write(frame, sizeof(frame)) == sizeof(frame));
    assert(data_radio_tx_busy());
    assert(!data_radio_close());
    assert(unregister_calls == 0u && close_calls == 0u);

    assert(registered_callback != RT_NULL);
    assert(registered_callback(&device, RT_NULL) == RT_EOK);
    assert(!data_radio_tx_busy());
    assert(data_radio_close());
    assert(unregister_calls == 1u && close_calls == 1u);
}

static void test_open_failures_do_not_claim_device(void)
{
    reset_mocks();
    fail_get_config = 1u;
    assert(!data_radio_open());
    assert(open_calls == 0u && close_calls == 0u);

    reset_mocks();
    fail_set_config = 1u;
    assert(!data_radio_open());
    assert(open_calls == 0u && close_calls == 0u);

    reset_mocks();
    fail_open = 1u;
    assert(!data_radio_open());
    assert(open_calls == 1u && close_calls == 0u);
}

static void test_stop_aborts_tx_and_retries_without_releasing_dma_early(void)
{
    const uint8_t frame[] = {1u, 2u};
    reset_mocks();
    assert(data_radio_open());
    assert(data_radio_write(frame, sizeof(frame)) == sizeof(frame));
    fail_abort = 1u;
    assert(!data_radio_stop());
    assert(abort_calls == 1u && unregister_calls == 0u && close_calls == 0u);
    assert(data_radio_stop());
    assert(abort_calls == 2u && unregister_calls == 1u && close_calls == 1u);
    assert(data_radio_open());
    assert(data_radio_stop());
    assert(open_calls == 2u && abort_calls == 2u && close_calls == 2u);
}

int main(void)
{
    test_normal_open_close_is_idempotent();
    test_unregister_failure_retains_callback_and_handle();
    test_close_error_consumes_reference_without_retry();
    test_failed_callback_and_close_can_reopen();
    test_failed_callback_setup_and_successful_close_can_reopen();
    test_inflight_tx_blocks_close_until_callback();
    test_open_failures_do_not_claim_device();
    test_stop_aborts_tx_and_retries_without_releasing_dma_early();
    puts("data radio ownership tests: PASS");
    return 0;
}
