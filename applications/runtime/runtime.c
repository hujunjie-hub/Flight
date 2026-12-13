#include "runtime_internal.h"
#include "runtime_resources.h"
#include "runtime_service.h"

#define LOG_TAG "runtime"
#include <ulog.h>

typedef enum {
    RUNTIME_LIFECYCLE_STOPPED = 0u,
    RUNTIME_LIFECYCLE_INITIALIZING = 1u,
    RUNTIME_LIFECYCLE_RUNNING = 2u,
    RUNTIME_LIFECYCLE_STOPPING = 3u
} RuntimeLifecycle;

static RuntimeLifecycle runtime_lifecycle;
static bool running;
static bool shutdown_in_progress;
static bool shutdown_requested;

#ifdef FLIGHT_RUNTIME_SHUTDOWN_TEST
void runtime_test_prepare_shutdown(void)
{
    rt_base_t level = rt_hw_interrupt_disable();

    runtime_lifecycle = RUNTIME_LIFECYCLE_RUNNING;
    running = true;
    shutdown_in_progress = false;
    shutdown_requested = false;
    runtime_test_seed_resources();
    runtime_stats.started = 1u;

    rt_hw_interrupt_enable(level);
}
#endif

void runtime_signal_imu_ready(void)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    if (running)
    {
        (void)rt_sem_release(&runtime_data.imu_event);
    }
    rt_hw_interrupt_enable(level);
}

int runtime_running(void)
{
    int is_running;
    rt_base_t level = rt_hw_interrupt_disable();

    is_running = running;
    rt_hw_interrupt_enable(level);
    return is_running;
}

int runtime_shutdown_pending(void)
{
    int pending;
    rt_base_t level = rt_hw_interrupt_disable();

    pending = runtime_lifecycle == RUNTIME_LIFECYCLE_STOPPING;
    rt_hw_interrupt_enable(level);
    return pending;
}

int runtime_prepare_start(void)
{
    rt_base_t level = rt_hw_interrupt_disable();

    if (runtime_lifecycle != RUNTIME_LIFECYCLE_STOPPED || shutdown_in_progress)
    {
        rt_hw_interrupt_enable(level);
        return -RT_EBUSY;
    }

    runtime_lifecycle = RUNTIME_LIFECYCLE_INITIALIZING;
    running = false;
    runtime_stats.started = 0u;
    runtime_stats.last_error = STATUS_OK;
    shutdown_requested = false;
    rt_hw_interrupt_enable(level);
    return RT_EOK;
}

void runtime_cancel_start(void)
{
    rt_base_t level = rt_hw_interrupt_disable();

    /* Called only if the Task Manager could not reserve STARTING. No Runtime
     * resource initialization has begun in that case. */
    if (runtime_lifecycle == RUNTIME_LIFECYCLE_INITIALIZING && !running)
    {
        runtime_lifecycle = RUNTIME_LIFECYCLE_STOPPED;
        shutdown_requested = false;
    }
    rt_hw_interrupt_enable(level);
}

int runtime_start_cancelled(void)
{
    int cancelled;
    rt_base_t level = rt_hw_interrupt_disable();

    cancelled = shutdown_requested ||
                runtime_lifecycle != RUNTIME_LIFECYCLE_INITIALIZING;
    rt_hw_interrupt_enable(level);
    return cancelled;
}

int runtime_mark_running(void)
{
    rt_base_t level = rt_hw_interrupt_disable();

    if (runtime_lifecycle != RUNTIME_LIFECYCLE_INITIALIZING ||
        shutdown_requested || !running)
    {
        rt_hw_interrupt_enable(level);
        return -RT_EBUSY;
    }

    runtime_lifecycle = RUNTIME_LIFECYCLE_RUNNING;
    runtime_stats.started = 1u;
    rt_hw_interrupt_enable(level);
    return RT_EOK;
}

void runtime_request_stop(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    const bool notify = runtime_lifecycle == RUNTIME_LIFECYCLE_RUNNING;

    running = false;
    runtime_stats.started = 0u;
    if (notify)
        runtime_lifecycle = RUNTIME_LIFECYCLE_STOPPING;
    else if (runtime_lifecycle == RUNTIME_LIFECYCLE_INITIALIZING)
        shutdown_requested = true;
    rt_hw_interrupt_enable(level);
    if (notify)
        runtime_service_notify();
}

bool runtime_publish_initialized(void)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    const bool ready = runtime_lifecycle == RUNTIME_LIFECYCLE_INITIALIZING && !shutdown_requested;
    if (ready)
        running = true;
    rt_hw_interrupt_enable(level);
    return ready;
}

typedef enum {
    SHUTDOWN_STOP,
    SHUTDOWN_ROLLBACK,
    SHUTDOWN_SERVICE
} ShutdownCaller;

static Status runtime_shutdown_run(ShutdownCaller caller)
{
    rt_base_t level = rt_hw_interrupt_disable();

    /* Check the lifecycle and claim the teardown together. A service caller
     * that was descheduled across a restart must never stop the new run. */
    if (caller == SHUTDOWN_SERVICE && runtime_lifecycle != RUNTIME_LIFECYCLE_STOPPING)
    {
        rt_hw_interrupt_enable(level);
        return STATUS_OK;
    }
    if (rt_interrupt_get_nest() != 0u)
    {
        rt_hw_interrupt_enable(level);
        return STATUS_NOT_PERMITTED;
    }
    if (shutdown_in_progress)
    {
        rt_hw_interrupt_enable(level);
        return STATUS_NOT_READY;
    }
    if (runtime_lifecycle == RUNTIME_LIFECYCLE_STOPPED)
    {
        rt_hw_interrupt_enable(level);
        return STATUS_OK;
    }
    if (caller == SHUTDOWN_ROLLBACK &&
        (runtime_lifecycle != RUNTIME_LIFECYCLE_INITIALIZING || !shutdown_requested))
    {
        rt_hw_interrupt_enable(level);
        return STATUS_NOT_READY;
    }
    if (caller == SHUTDOWN_STOP && runtime_lifecycle == RUNTIME_LIFECYCLE_INITIALIZING)
    {
        shutdown_requested = true;
        running = false;
        runtime_stats.started = 0u;
        rt_hw_interrupt_enable(level);
        return STATUS_NOT_READY;
    }

    shutdown_in_progress = true;
    runtime_lifecycle = RUNTIME_LIFECYCLE_STOPPING;
    running = false;
    runtime_stats.started = 0u;
    rt_hw_interrupt_enable(level);

    const Status status = runtime_release_resources();
    if (status != STATUS_OK)
    {
        runtime_stats.last_error = status;
        LOG_E("Runtime shutdown deferred; resources retained (status=%d)", status);
    }

    level = rt_hw_interrupt_disable();
    if (status == STATUS_OK)
    {
        runtime_lifecycle = RUNTIME_LIFECYCLE_STOPPED;
        shutdown_requested = false;
    }
    shutdown_in_progress = false;
    rt_hw_interrupt_enable(level);

    if (status != STATUS_OK && caller != SHUTDOWN_SERVICE)
        runtime_service_notify();
    return status;
}

Status runtime_stop(void)
{
    return runtime_shutdown_run(SHUTDOWN_STOP);
}

Status runtime_rollback_start(void)
{
    return runtime_shutdown_run(SHUTDOWN_ROLLBACK);
}

Status runtime_service(void)
{
    return runtime_shutdown_run(SHUTDOWN_SERVICE);
}
