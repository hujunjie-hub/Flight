#include <assert.h>
#include <stdio.h>

#include "runtime_internal.h"
#include "runtime_service.h"

static int shutdown_pending;
static unsigned init_failures;
static unsigned sleep_ms;
static unsigned wakes;
static rt_int32_t wait_ticks;

int runtime_shutdown_pending(void)
{
    return shutdown_pending;
}

rt_err_t rt_sem_init(struct rt_semaphore *sem, const char *name, unsigned count, unsigned flag)
{
    (void)name;
    (void)flag;
    if (init_failures) {
        --init_failures;
        return RT_ERROR;
    }
    sem->count = count;
    sem->initialized = 1;
    return RT_EOK;
}
rt_err_t rt_sem_release(struct rt_semaphore *sem)
{
    assert(sem->initialized);
    ++sem->count;
    return RT_EOK;
}
rt_err_t rt_sem_take(struct rt_semaphore *sem, rt_int32_t ticks)
{
    assert(sem->initialized);
    wait_ticks = ticks;
    if (sem->count) {
        --sem->count;
        ++wakes;
    }
    return RT_EOK;
}
rt_tick_t rt_tick_from_millisecond(rt_int32_t milliseconds) { return (rt_tick_t)milliseconds; }
rt_err_t rt_thread_mdelay(rt_int32_t milliseconds) { sleep_ms = (unsigned)milliseconds; return RT_EOK; }

static void test_boot_owned_notification_and_retry_delay(void)
{
    shutdown_pending = 0;
    runtime_service_notify();
    runtime_service_wait(0u);
    assert(sleep_ms == 1000u);
    init_failures = 1u;
    assert(runtime_service_init() == RT_ERROR);
    shutdown_pending = 1;
    runtime_service_wait(0u);
    assert(sleep_ms == 100u);
    shutdown_pending = 0;
    assert(runtime_service_init() == RT_EOK);
    runtime_service_notify();
    assert(runtime_service_init() == RT_EOK);
    runtime_service_wait(0u);
    assert(wakes == 1u && wait_ticks == RT_WAITING_FOREVER);
    shutdown_pending = 1;
    runtime_service_wait(0u);
    assert(wakes == 1u && wait_ticks == 100);
    runtime_service_wait(0u);
    assert(wait_ticks == 200);
    runtime_service_wait(0u);
    runtime_service_wait(0u);
    runtime_service_wait(0u);
    runtime_service_wait(0u);
    assert(wait_ticks == 1000);
    runtime_service_wait(20u);
    assert(wait_ticks == 20);
    shutdown_pending = 0;
    runtime_service_wait(1000u);
    assert(wait_ticks == 1000);
    shutdown_pending = 1;
    runtime_service_wait(0u);
    assert(wait_ticks == 100);
}

int main(void)
{
    test_boot_owned_notification_and_retry_delay();
    puts("Runtime service wake and retry cadence tests: PASS");
    return 0;
}
