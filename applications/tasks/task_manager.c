/* Application task manager.
 *
 * Static RT-Thread objects and stacks remain owned by this manager until the
 * kernel has completed each thread's deferred cleanup callback. */
#include <rtthread.h>
#include <string.h>
#include "task_config.h"
#include "runtime_internal.h"

static const TaskDescriptor *const g_tasks[] = {
    &task_sensor,
    &task_mission,
    &task_mpc,
    &task_actuator,
#ifdef FLIGHT_SIM_LINK
    &task_sim,
#endif
    &task_communication,
#if !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
    &task_barometer,
    &task_magnetometer,
#endif
    &task_supervisor,
#ifdef FLIGHT_LOGGER_ENABLE
    &task_logger,
#endif
#ifdef FLIGHT_NOR_LOG_ENABLE
    &task_flash,
#endif
};

#define TASK_COUNT ((unsigned)(sizeof(g_tasks) / sizeof(g_tasks[0])))
#define TASK_STOP_TIMEOUT_MS 5000u

static struct rt_thread g_threads[TASK_COUNT];
static struct rt_semaphore g_cleanup_sem;
static uint8_t g_thread_initialized[TASK_COUNT];
static uint8_t g_thread_started[TASK_COUNT];
static uint8_t g_thread_detach_requested[TASK_COUNT];
static volatile unsigned g_initialized_count;
static volatile unsigned g_cleanup_count;
static volatile uint8_t g_cleanup_sem_ready;
static volatile uint8_t g_stop_in_progress;

static void task_thread_cleanup(struct rt_thread *thread)
{
    (void)thread;

    /* Keep the count and wakeup atomic with respect to the waiting manager.
     * RT-Thread invokes this callback from its deferred defunct cleanup path. */
    (void)rt_enter_critical();
    ++g_cleanup_count;
    if (g_cleanup_sem_ready)
    {
        (void)rt_sem_release(&g_cleanup_sem);
    }
    rt_exit_critical();
}

int task_manager_can_start(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    const int ready = !g_cleanup_sem_ready && !g_stop_in_progress &&
                      g_initialized_count == 0u;
    rt_hw_interrupt_enable(level);
    return ready;
}

Status task_manager_stop(void)
{
    unsigned i;
    unsigned expected;
    Status status = STATUS_OK;
    rt_base_t level;
    rt_thread_t self;

    if (!g_cleanup_sem_ready)
    {
        return g_initialized_count == 0u ? STATUS_OK : STATUS_NOT_READY;
    }

    level = rt_hw_interrupt_disable();
    if (g_stop_in_progress)
    {
        rt_hw_interrupt_enable(level);
        return STATUS_NOT_READY;
    }
    g_stop_in_progress = 1u;
    expected = g_initialized_count;
    rt_hw_interrupt_enable(level);

    if (expected == 0u)
    {
        goto cleanup_complete;
    }

    /* A task cannot join itself. Leave all shared resources intact; a later
     * shutdown request from a non-owner context can finish the teardown. */
    self = rt_thread_self();
    for (i = 0; i < TASK_COUNT; ++i)
    {
        if (g_thread_started[i] && self == &g_threads[i])
        {
            status = STATUS_NOT_PERMITTED;
            goto stop_deferred;
        }
    }

    /* Tasks that never reached STARTUP cannot observe the stop request and
     * must be detached explicitly. Started tasks exit cooperatively after
     * runtime_running() becomes false. */
    rt_enter_critical();
    for (i = 0; i < TASK_COUNT; ++i)
    {
        if (g_thread_initialized[i] && !g_thread_started[i] &&
            !g_thread_detach_requested[i])
        {
            if (rt_thread_detach(&g_threads[i]) != RT_EOK)
            {
                status = STATUS_NOT_READY;
                break;
            }
            g_thread_detach_requested[i] = 1u;
        }
    }
    rt_exit_critical();

    if (status != STATUS_OK)
    {
        goto stop_deferred;
    }

    /* Wake the two event-driven owners. Periodic owners leave on their next
     * bounded delay; the data objects remain alive until every cleanup ack. */
    (void)rt_sem_release(&runtime_data.imu_event);
    (void)rt_sem_release(&runtime_data.plan_event);

    {
        const rt_tick_t wait_start = rt_tick_get();
        const rt_tick_t wait_budget = rt_tick_from_millisecond(TASK_STOP_TIMEOUT_MS);

        while (g_cleanup_count < expected)
        {
            const rt_tick_t elapsed = rt_tick_get() - wait_start;
            rt_tick_t remaining;

            if (elapsed >= wait_budget)
            {
                status = STATUS_DEADLINE_MISSED;
                goto stop_deferred;
            }
            remaining = wait_budget - elapsed;
            if (rt_sem_take(&g_cleanup_sem, (rt_int32_t)remaining) != RT_EOK &&
                g_cleanup_count < expected)
            {
                status = (rt_tick_get() - wait_start) >= wait_budget
                    ? STATUS_DEADLINE_MISSED : STATUS_NOT_READY;
                goto stop_deferred;
            }
        }
    }

cleanup_complete:
    if (rt_sem_detach(&g_cleanup_sem) != RT_EOK)
    {
        status = STATUS_NOT_READY;
        goto stop_deferred;
    }

    memset(g_thread_initialized, 0, sizeof(g_thread_initialized));
    memset(g_thread_started, 0, sizeof(g_thread_started));
    memset(g_thread_detach_requested, 0, sizeof(g_thread_detach_requested));
    g_initialized_count = 0u;
    g_cleanup_count = 0u;
    g_cleanup_sem_ready = 0u;

    level = rt_hw_interrupt_disable();
    g_stop_in_progress = 0u;
    rt_hw_interrupt_enable(level);
    return STATUS_OK;

stop_deferred:
    level = rt_hw_interrupt_disable();
    g_stop_in_progress = 0u;
    rt_hw_interrupt_enable(level);
    return status;
}

int runtime_start(void)
{
    unsigned i;
    int result;

    if (!task_manager_can_start())
    {
        return -RT_EBUSY;
    }

    result = runtime_initialize();
    if (result != RT_EOK)
    {
        return result;
    }

    result = rt_sem_init(&g_cleanup_sem, "flight_exit", 0, RT_IPC_FLAG_FIFO);
    if (result != RT_EOK)
    {
        runtime_shutdown();
        return result;
    }

    memset(g_thread_initialized, 0, sizeof(g_thread_initialized));
    memset(g_thread_started, 0, sizeof(g_thread_started));
    memset(g_thread_detach_requested, 0, sizeof(g_thread_detach_requested));
    g_initialized_count = 0u;
    g_cleanup_count = 0u;
    g_cleanup_sem_ready = 1u;

    for (i = 0; i < TASK_COUNT; ++i)
    {
        const TaskDescriptor *task = g_tasks[i];
        result = rt_thread_init(&g_threads[i], task->name, task->entry, 0, task->stack,
                                task->stack_size, task->priority, 1);
        if (result != RT_EOK)
        {
            runtime_request_stop();
            runtime_shutdown();
            return result;
        }

        g_threads[i].cleanup = task_thread_cleanup;
        g_thread_initialized[i] = 1u;
        ++g_initialized_count;
    }

    /* All owners are initialized before any can run. If a startup operation
     * fails, publish STOP before leaving the critical section so a partially
     * released task cannot enter its work loop during rollback. */
    rt_enter_critical();
    for (i = 0; i < TASK_COUNT; ++i)
    {
        result = rt_thread_startup(&g_threads[i]);
        if (result != RT_EOK)
        {
            runtime_request_stop();
            break;
        }
        g_thread_started[i] = 1u;
    }
    rt_exit_critical();

    if (result != RT_EOK)
    {
        runtime_shutdown();
        return result;
    }

    return RT_EOK;
}
