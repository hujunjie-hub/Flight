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
    &task_gnss,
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

enum {
    TASK_MANAGER_STOPPED = 0u,
    TASK_MANAGER_STARTING = 1u,
    TASK_MANAGER_RUNNING = 2u,
    TASK_MANAGER_STOPPING = 3u
};

static struct rt_thread g_threads[TASK_COUNT];
static struct rt_semaphore g_cleanup_sem;
static uint8_t g_thread_initialized[TASK_COUNT];
static uint8_t g_thread_started[TASK_COUNT];
static uint8_t g_thread_detach_requested[TASK_COUNT];
static uint8_t g_thread_cleanup_done[TASK_COUNT];
static volatile unsigned g_initialized_count;
static volatile unsigned g_cleanup_count;
static volatile uint8_t g_cleanup_sem_ready;
static volatile uint8_t g_stop_in_progress;
static volatile uint8_t g_manager_state;
static volatile uint8_t g_unexpected_exit;
#ifdef FLIGHT_RUNTIME_TARGET_VALIDATION
static volatile rt_uint32_t g_target_cleanup_total;
static volatile rt_uint32_t g_target_cleanup_idle;
static volatile rt_uint32_t g_target_cleanup_non_idle;
#endif

static int task_manager_begin_start(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    const int ready = g_manager_state == TASK_MANAGER_STOPPED &&
                      !g_cleanup_sem_ready && !g_stop_in_progress &&
                      g_initialized_count == 0u && g_cleanup_count == 0u;

    if (ready)
    {
        g_manager_state = TASK_MANAGER_STARTING;
        g_unexpected_exit = 0u;
    }
    rt_hw_interrupt_enable(level);
    return ready;
}

static void task_manager_abort_start(void)
{
    rt_base_t level = rt_hw_interrupt_disable();

    if (g_manager_state == TASK_MANAGER_STARTING ||
        g_manager_state == TASK_MANAGER_RUNNING)
    {
        g_manager_state = TASK_MANAGER_STOPPING;
    }
    rt_hw_interrupt_enable(level);
}

static int task_manager_mark_running(void)
{
    unsigned i;
    int ready;
    rt_base_t level = rt_hw_interrupt_disable();

    ready = g_manager_state == TASK_MANAGER_STARTING &&
            g_cleanup_sem_ready && g_initialized_count == TASK_COUNT &&
            g_cleanup_count == 0u;
    for (i = 0; ready && i < TASK_COUNT; ++i)
    {
        ready = g_thread_initialized[i] && g_thread_started[i] &&
                !g_thread_cleanup_done[i];
    }

    if (ready)
    {
        g_manager_state = TASK_MANAGER_RUNNING;
    }
    rt_hw_interrupt_enable(level);
    return ready ? RT_EOK : -RT_EBUSY;
}

static void task_thread_cleanup(struct rt_thread *thread)
{
    unsigned i;
    if (!thread)
    {
        return;
    }

    /* A cleanup acknowledgement belongs to one exact TCB. Ignore unknown or
     * duplicate callbacks: an aggregate counter alone could let one repeated
     * callback satisfy the join while another task still owns shared data. */
    rt_enter_critical();
    for (i = 0; i < TASK_COUNT; ++i)
    {
        if (thread == &g_threads[i])
        {
            if (g_thread_initialized[i] && !g_thread_cleanup_done[i])
            {
#ifdef FLIGHT_RUNTIME_TARGET_VALIDATION
                ++g_target_cleanup_total;
                if (rt_thread_is_idle_thread(rt_thread_self()))
                {
                    ++g_target_cleanup_idle;
                }
                else
                {
                    ++g_target_cleanup_non_idle;
                }
#endif
                /* A started task disappearing while the manager and Runtime
                 * are RUNNING is a fault, not a normal join acknowledgement.
                 * The output owner/supervisor consume this latch in task context. */
                if (g_manager_state == TASK_MANAGER_RUNNING &&
                    g_thread_started[i] && runtime_running())
                {
                    g_unexpected_exit = 1u;
                }
                g_thread_cleanup_done[i] = 1u;
                ++g_cleanup_count;
                if (g_cleanup_sem_ready)
                {
                    (void)rt_sem_release(&g_cleanup_sem);
                }
            }
            break;
        }
    }
    rt_exit_critical();
}

#ifdef FLIGHT_RUNTIME_TARGET_VALIDATION
void task_manager_target_validation_reset(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    g_target_cleanup_total = 0u;
    g_target_cleanup_idle = 0u;
    g_target_cleanup_non_idle = 0u;
    rt_hw_interrupt_enable(level);
}

void task_manager_target_validation_get(rt_uint32_t *total,
                                        rt_uint32_t *idle,
                                        rt_uint32_t *non_idle,
                                        rt_uint32_t *expected)
{
    rt_base_t level = rt_hw_interrupt_disable();
    if (total) *total = g_target_cleanup_total;
    if (idle) *idle = g_target_cleanup_idle;
    if (non_idle) *non_idle = g_target_cleanup_non_idle;
    if (expected) *expected = TASK_COUNT;
    rt_hw_interrupt_enable(level);
}
#endif

int task_manager_unexpected_exit(void)
{
    int unexpected;
    rt_base_t level = rt_hw_interrupt_disable();

    unexpected = g_unexpected_exit != 0u;
    rt_hw_interrupt_enable(level);
    return unexpected;
}

int task_manager_can_start(void)
{
    rt_base_t level = rt_hw_interrupt_disable();
    const int ready = g_manager_state == TASK_MANAGER_STOPPED &&
                      !g_cleanup_sem_ready && !g_stop_in_progress &&
                      g_initialized_count == 0u && g_cleanup_count == 0u;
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
    uint8_t sem_ready;

    /* Joining, waiting, or detaching is never legal from interrupt context. */
    if (rt_interrupt_get_nest() != 0u)
    {
        return STATUS_NOT_PERMITTED;
    }

    level = rt_hw_interrupt_disable();
    if (g_stop_in_progress)
    {
        rt_hw_interrupt_enable(level);
        return STATUS_NOT_READY;
    }
    if (g_manager_state == TASK_MANAGER_STARTING)
    {
        rt_hw_interrupt_enable(level);
        return STATUS_NOT_READY;
    }
    if (g_manager_state == TASK_MANAGER_STOPPED &&
        !g_cleanup_sem_ready && g_initialized_count == 0u)
    {
        rt_hw_interrupt_enable(level);
        return STATUS_OK;
    }

    g_manager_state = TASK_MANAGER_STOPPING;
    g_stop_in_progress = 1u;
    expected = g_initialized_count;
    sem_ready = g_cleanup_sem_ready;
    rt_hw_interrupt_enable(level);

    if (!sem_ready)
    {
        if (expected == 0u)
        {
            goto cleanup_complete;
        }
        status = STATUS_NOT_READY;
        goto stop_deferred;
    }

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

    /* Wake event-driven owners. Periodic owners leave on their next
     * bounded delay; shared data stays alive until every per-thread ack. */
    (void)rt_sem_release(&runtime_data.imu_event);
    (void)rt_sem_release(&runtime_data.plan_event);
    (void)rt_sem_release(&runtime_data.mpc_event);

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
    if (sem_ready && rt_sem_detach(&g_cleanup_sem) != RT_EOK)
    {
        status = STATUS_NOT_READY;
        goto stop_deferred;
    }

    memset(g_thread_initialized, 0, sizeof(g_thread_initialized));
    memset(g_thread_started, 0, sizeof(g_thread_started));
    memset(g_thread_detach_requested, 0, sizeof(g_thread_detach_requested));
    memset(g_thread_cleanup_done, 0, sizeof(g_thread_cleanup_done));
    g_initialized_count = 0u;
    g_cleanup_count = 0u;
    g_cleanup_sem_ready = 0u;

    level = rt_hw_interrupt_disable();
    g_unexpected_exit = 0u;
    g_manager_state = TASK_MANAGER_STOPPED;
    g_stop_in_progress = 0u;
    rt_hw_interrupt_enable(level);
    return STATUS_OK;

stop_deferred:
    level = rt_hw_interrupt_disable();
    g_manager_state = TASK_MANAGER_STOPPING;
    g_stop_in_progress = 0u;
    rt_hw_interrupt_enable(level);
    return status;
}

static int task_manager_rollback_start(int result)
{
    Status shutdown_status;

    runtime_request_stop();
    task_manager_abort_start();
    /* Preserve the first Runtime initialization error. If module initialization
     * succeeded but RT-Thread semaphore/TCB/thread startup failed, publish a
     * lifecycle error instead of leaving last_error at STATUS_OK. */
    if (runtime_stats.last_error == STATUS_OK)
    {
        runtime_stats.last_error = STATUS_NOT_READY;
    }
    shutdown_status = runtime_shutdown();

    /* A failed rollback is itself a startup failure: keep the caller from
     * mistaking a retained TCB/device/IPC owner for a cleanly stopped runtime. */
    return shutdown_status == STATUS_OK ? result : -RT_EBUSY;
}

int runtime_start(void)
{
    unsigned i;
    int result;

    result = runtime_prepare_start();
    if (result != RT_EOK)
    {
        return result;
    }
    if (!task_manager_begin_start())
    {
        runtime_cancel_start();
        return -RT_EBUSY;
    }

    /* Stop may be requested after Runtime reserves INITIALIZING but before
     * the Task Manager reserves STARTING. Roll back the empty transaction
     * without acquiring sensors, IPCs, or algorithm modules. */
    if (runtime_start_cancelled())
    {
        return task_manager_rollback_start(-RT_EBUSY);
    }

    result = runtime_initialize();
    if (result != RT_EOK)
    {
        return task_manager_rollback_start(result);
    }
    if (runtime_start_cancelled())
    {
        return task_manager_rollback_start(-RT_EBUSY);
    }

    result = rt_sem_init(&g_cleanup_sem, "flight_exit", 0, RT_IPC_FLAG_FIFO);
    if (result != RT_EOK)
    {
        return task_manager_rollback_start(result);
    }
    memset(g_thread_initialized, 0, sizeof(g_thread_initialized));
    memset(g_thread_started, 0, sizeof(g_thread_started));
    memset(g_thread_detach_requested, 0, sizeof(g_thread_detach_requested));
    memset(g_thread_cleanup_done, 0, sizeof(g_thread_cleanup_done));
    g_initialized_count = 0u;
    g_cleanup_count = 0u;
    g_cleanup_sem_ready = 1u;

    if (runtime_start_cancelled())
    {
        return task_manager_rollback_start(-RT_EBUSY);
    }

    for (i = 0; i < TASK_COUNT; ++i)
    {
        const TaskDescriptor *task = g_tasks[i];

        if (runtime_start_cancelled())
        {
            return task_manager_rollback_start(-RT_EBUSY);
        }

        result = rt_thread_init(&g_threads[i], task->name, task->entry, 0, task->stack,
                                task->stack_size, task->priority, 1);
        if (result != RT_EOK)
        {
            return task_manager_rollback_start(result);
        }

        g_threads[i].cleanup = task_thread_cleanup;
        g_thread_initialized[i] = 1u;
        ++g_initialized_count;

        /* A stop request may arrive while the RTOS initializes a static TCB.
         * Stop acquiring more thread objects and roll back the exact prefix. */
        if (runtime_start_cancelled())
        {
            return task_manager_rollback_start(-RT_EBUSY);
        }
    }

    if (runtime_start_cancelled())
    {
        return task_manager_rollback_start(-RT_EBUSY);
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
        if (runtime_start_cancelled())
        {
            result = -RT_EBUSY;
            break;
        }
    }

    if (result == RT_EOK)
    {
        result = runtime_mark_running();
    }
    if (result == RT_EOK)
    {
        result = task_manager_mark_running();
    }
    if (result != RT_EOK)
    {
        runtime_request_stop();
    }
    rt_exit_critical();

    if (result != RT_EOK)
    {
        return task_manager_rollback_start(result);
    }

    return RT_EOK;
}
