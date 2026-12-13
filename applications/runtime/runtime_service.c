#include <runtime_internal.h>
#include "runtime_service.h"
#include <stdbool.h>

/* This semaphore belongs to the main thread across Runtime start/stop cycles. */
static struct rt_semaphore stop_event;
static volatile bool stop_event_ready;
enum { RETRY_FIRST_MS = 100u, RETRY_MAX_MS = 1000u };

int runtime_service_init(void)
{
    if (stop_event_ready)
        return RT_EOK;
    const int status = rt_sem_init(&stop_event, "flt_stop", 0, RT_IPC_FLAG_PRIO);
    if (status == RT_EOK)
        stop_event_ready = true;
    return status;
}

void runtime_service_notify(void)
{
    if (stop_event_ready)
        (void)rt_sem_release(&stop_event);
}

void runtime_service_wait(unsigned poll_ms)
{
    static unsigned retry_ms = RETRY_FIRST_MS;
    unsigned delay = poll_ms;
    if (runtime_shutdown_pending()) {
        if (!delay || delay > retry_ms)
            delay = retry_ms;
        const unsigned next = retry_ms * 2u;
        retry_ms = next < RETRY_MAX_MS ? next : RETRY_MAX_MS;
    } else {
        retry_ms = RETRY_FIRST_MS;
    }
    if (stop_event_ready) {
        const rt_int32_t ticks = delay ? (rt_int32_t)rt_tick_from_millisecond(delay) : RT_WAITING_FOREVER;
        (void)rt_sem_take(&stop_event, ticks);
    } else {
        rt_thread_mdelay(delay ? delay : 1000u);
    }
}
