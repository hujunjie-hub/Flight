#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "task_config.h"
#include "runtime_internal.h"

RuntimeData runtime_data;
RuntimeStats runtime_stats;

static struct rt_thread *threads[16];
static unsigned detach_attempts[16];
static unsigned thread_count;
static unsigned startup_calls;
static unsigned detach_calls;
static unsigned cleanup_calls;
static unsigned cleanup_sem_detaches;
static unsigned fail_start_at;
static unsigned fail_detach_at;
static unsigned timeout_once;
static unsigned fail_sem_init;
static unsigned fail_cleanup_sem_detach;
static unsigned fail_runtime_init;
static unsigned critical_depth;
static unsigned fake_tick;
static int running;
static rt_thread_t self_thread;
static unsigned shutdown_calls;
static Status shutdown_result;
static unsigned shutdown_pending;
static unsigned cleanup_sem_releases;
static unsigned hold_deferred_cleanup;
static unsigned interrupt_nest;
static unsigned reenter_start;
static int nested_start_result;
static unsigned cancel_start_after_prepare;
static unsigned cancel_during_runtime_init;
static unsigned cancel_during_startup_at;
static unsigned runtime_initialize_calls;
static unsigned reenter_stop;
static Status nested_stop_result;
static unsigned cancel_start_after_init;
static unsigned cancel_during_thread_init_at;

int runtime_start(void);

#if defined(FLIGHT_SIM_LINK)
#define BASE_TASK_COUNT 7u
#elif defined(FLIGHT_HOST_TEST)
#define BASE_TASK_COUNT 6u
#else
#define BASE_TASK_COUNT 9u
#endif
#if defined(FLIGHT_LOGGER_ENABLE)
#define LOGGER_TASK_COUNT 1u
#else
#define LOGGER_TASK_COUNT 0u
#endif
#if defined(FLIGHT_NOR_LOG_ENABLE)
#define FLASH_TASK_COUNT 1u
#else
#define FLASH_TASK_COUNT 0u
#endif
#define EXPECTED_TASK_COUNT (BASE_TASK_COUNT + LOGGER_TASK_COUNT + FLASH_TASK_COUNT)

static void dummy_entry(void *parameter) { (void)parameter; }

#define DEFINE_TASK(symbol, label, prio) \
    static rt_uint8_t symbol##_stack[32]; \
    const TaskDescriptor symbol = {label, dummy_entry, symbol##_stack, \
                                   sizeof(symbol##_stack), prio}

DEFINE_TASK(task_sensor, "sensor", 6u);
DEFINE_TASK(task_mission, "mission", 12u);
DEFINE_TASK(task_mpc, "mpc", 13u);
DEFINE_TASK(task_actuator, "actuator", 6u);
DEFINE_TASK(task_sim, "sim", 17u);
DEFINE_TASK(task_communication, "telemetry", 18u);
DEFINE_TASK(task_barometer, "baro", 10u);
DEFINE_TASK(task_magnetometer, "mag", 10u);
DEFINE_TASK(task_gnss, "gnss", 9u);
DEFINE_TASK(task_supervisor, "supervisor", 20u);
DEFINE_TASK(task_logger, "logger", 24u);
DEFINE_TASK(task_flash, "flash", 25u);

int runtime_running(void)
{
    return running;
}

int runtime_prepare_start(void)
{
    runtime_stats.last_error = STATUS_OK;
    return RT_EOK;
}

void runtime_cancel_start(void)
{
}

int runtime_start_cancelled(void)
{
    return cancel_start_after_init != 0u ||
           cancel_start_after_prepare != 0u;
}

int runtime_mark_running(void)
{
    assert(critical_depth > 0u);
    return RT_EOK;
}

int runtime_initialize(void)
{
    ++runtime_initialize_calls;
    if (reenter_start)
    {
        reenter_start = 0u;
        nested_start_result = runtime_start();
    }
    running = 1;
    thread_count = 0u;
    startup_calls = 0u;
    detach_calls = 0u;
    cleanup_calls = 0u;
    cleanup_sem_detaches = 0u;
    cleanup_sem_releases = 0u;
    shutdown_pending = 0u;
    hold_deferred_cleanup = 0u;
    critical_depth = 0u;
    fake_tick = 0u;
    if (cancel_during_runtime_init)
    {
        cancel_start_after_init = 1u;
    }
    memset(threads, 0, sizeof(threads));
    memset(detach_attempts, 0, sizeof(detach_attempts));
    runtime_data.imu_event.initialized = 1;
    runtime_data.plan_event.initialized = 1;
    runtime_data.mpc_event.initialized = 1;
    runtime_data.imu_event.count = 0u;
    runtime_data.plan_event.count = 0u;
    runtime_data.mpc_event.count = 0u;
    if (fail_runtime_init)
    {
        running = 0;
        return -1;
    }
    return RT_EOK;
}

void runtime_request_stop(void)
{
    running = 0;
}

int runtime_shutdown_pending(void)
{
    return shutdown_pending != 0u;
}

Status runtime_rollback_start(void)
{
    ++shutdown_calls;
    shutdown_pending = 1u;
    runtime_request_stop();
    shutdown_result = task_manager_stop();
    if (shutdown_result == STATUS_OK)
    {
        shutdown_pending = 0u;
    }
    return shutdown_result;
}

Status runtime_service(void)
{
    return shutdown_pending ? runtime_rollback_start() : STATUS_OK;
}

rt_err_t rt_sem_init(struct rt_semaphore *sem, const char *name,
                     unsigned value, unsigned flag)
{
    (void)flag;
    if (fail_sem_init)
    {
        return -1;
    }
    sem->name = name;
    sem->count = value;
    sem->initialized = 1;
    return RT_EOK;
}

rt_err_t rt_sem_release(struct rt_semaphore *sem)
{
    if (!sem || !sem->initialized)
    {
        return -1;
    }
    ++sem->count;
    if (sem->name && strcmp(sem->name, "flight_exit") == 0)
    {
        ++cleanup_sem_releases;
    }
    return RT_EOK;
}

static void process_deferred_cleanup(void)
{
    unsigned i;
    for (i = 0; i < thread_count; ++i)
    {
        struct rt_thread *thread = threads[i];
        if (!hold_deferred_cleanup && thread && !thread->cleanup_done &&
            (thread->detached || (thread->started && !running)))
        {
            thread->cleanup_done = 1;
            ++cleanup_calls;
            if (thread->cleanup)
            {
                thread->cleanup(thread);
            }
        }
    }
}

rt_err_t rt_sem_take(struct rt_semaphore *sem, rt_int32_t wait)
{
    if (timeout_once)
    {
        --timeout_once;
        fake_tick += (unsigned)wait;
        return -1;
    }

    if (reenter_stop)
    {
        reenter_stop = 0u;
        nested_stop_result = task_manager_stop();
    }
    process_deferred_cleanup();
    if (sem && sem->initialized && sem->count)
    {
        --sem->count;
        return RT_EOK;
    }
    return -1;
}

rt_err_t rt_sem_detach(struct rt_semaphore *sem)
{
    if (!sem || !sem->initialized)
    {
        return -1;
    }
    if (sem->name && strcmp(sem->name, "flight_exit") == 0)
    {
        ++cleanup_sem_detaches;
        if (fail_cleanup_sem_detach)
        {
            --fail_cleanup_sem_detach;
            return -1;
        }
    }
    sem->initialized = 0;
    return RT_EOK;
}

rt_err_t rt_thread_init(struct rt_thread *thread, const char *name,
                        void (*entry)(void *), void *parameter, void *stack,
                        rt_uint32_t stack_size, rt_uint8_t priority, rt_uint32_t tick)
{
    (void)entry;
    (void)parameter;
    (void)stack;
    (void)stack_size;
    (void)priority;
    (void)tick;
    memset(thread, 0, sizeof(*thread));
    thread->name = name;
    thread->initialized = 1;
    threads[thread_count++] = thread;
    if (cancel_during_thread_init_at &&
        thread_count == cancel_during_thread_init_at)
    {
        cancel_start_after_init = 1u;
    }
    return RT_EOK;
}

rt_err_t rt_thread_startup(rt_thread_t thread)
{
    assert(critical_depth > 0u);
    ++startup_calls;
    if (fail_start_at && startup_calls == fail_start_at)
    {
        return -1;
    }
    thread->started = 1;
    if (cancel_during_startup_at &&
        startup_calls == cancel_during_startup_at)
    {
        cancel_start_after_init = 1u;
    }
    return RT_EOK;
}

rt_err_t rt_thread_detach(rt_thread_t thread)
{
    unsigned i;
    assert(critical_depth > 0u);
    ++detach_calls;
    for (i = 0; i < thread_count; ++i)
    {
        if (threads[i] == thread)
        {
            ++detach_attempts[i];
            break;
        }
    }
    assert(i < thread_count);
    if (fail_detach_at && detach_calls == fail_detach_at)
    {
        return -1;
    }
    thread->detached = 1;
    return RT_EOK;
}

rt_thread_t rt_thread_self(void) { return self_thread; }
rt_uint8_t rt_interrupt_get_nest(void) { return (rt_uint8_t)interrupt_nest; }
rt_base_t rt_enter_critical(void) { return (rt_base_t)critical_depth++; }
void rt_exit_critical(void) { assert(critical_depth > 0u); --critical_depth; }
rt_base_t rt_hw_interrupt_disable(void) { return 0; }
void rt_hw_interrupt_enable(rt_base_t level) { (void)level; }
rt_tick_t rt_tick_from_millisecond(rt_int32_t ms) { return (rt_tick_t)ms; }
rt_tick_t rt_tick_get(void) { return fake_tick; }

static void test_normal_stop_and_restart(void)
{
    assert(task_manager_can_start());
    assert(runtime_start() == RT_EOK);
    assert(startup_calls == EXPECTED_TASK_COUNT && cleanup_calls == 0u);

    runtime_request_stop();
    assert(task_manager_stop() == STATUS_OK);
    assert(cleanup_calls == EXPECTED_TASK_COUNT && detach_calls == 0u);
    assert(cleanup_sem_detaches == 1u && task_manager_can_start());
    assert(runtime_data.imu_event.initialized && runtime_data.plan_event.initialized);
    assert(!task_manager_unexpected_exit());

    assert(runtime_start() == RT_EOK);
    runtime_request_stop();
    assert(task_manager_stop() == STATUS_OK);
    assert(cleanup_calls == EXPECTED_TASK_COUNT && task_manager_can_start());
}

static void test_sensor_mpc_and_actuator_exits_latch_fault_until_shutdown(void)
{
    /* g_tasks order is part of the Task Manager owner table:
     * sensor=0, mission=1, MPC=2, actuator=3. Exercise each critical owner
     * through its real registered TCB cleanup callback. */
    static const unsigned unexpected_exit_indices[] = {0u, 2u, 3u};

    for (unsigned owner = 0u;
         owner < sizeof(unexpected_exit_indices) / sizeof(unexpected_exit_indices[0]);
         ++owner)
    {
        const unsigned index = unexpected_exit_indices[owner];

        assert(runtime_start() == RT_EOK);
        assert(!task_manager_unexpected_exit());
        assert(threads[index] && threads[index]->started && threads[index]->cleanup);

        /* A started Sensor, MPC, or Actuator task disappearing while RUNNING
         * is an abnormal exit, not the normal deferred join acknowledgement. */
        threads[index]->cleanup(threads[index]);
        assert(task_manager_unexpected_exit());

        runtime_request_stop();
        assert(task_manager_stop() == STATUS_OK);
        assert(!task_manager_unexpected_exit());
        assert(task_manager_can_start());
    }
}

static void test_partial_start_rollback(void)
{
    const unsigned shutdown_before = shutdown_calls;

    fail_start_at = 3u;
    assert(runtime_start() != RT_EOK);
    assert(!running);
    assert(shutdown_calls == shutdown_before + 1u);
    assert(shutdown_result == STATUS_OK);
    assert(startup_calls == 3u);
    assert(detach_calls == EXPECTED_TASK_COUNT - 2u);
    assert(cleanup_calls == EXPECTED_TASK_COUNT);
    assert(critical_depth == 0u && task_manager_can_start());
    fail_start_at = 0u;
}

static void test_timeout_retains_resources_then_retries(void)
{
    assert(runtime_start() == RT_EOK);
    runtime_request_stop();
    timeout_once = 1u;
    assert(task_manager_stop() == STATUS_DEADLINE_MISSED);
    assert(!task_manager_can_start() && cleanup_sem_detaches == 0u);
    assert(runtime_data.imu_event.initialized && runtime_data.plan_event.initialized);
    assert(task_manager_stop() == STATUS_OK);
    assert(task_manager_can_start() && cleanup_sem_detaches == 1u);
}

static void test_owner_cannot_join_itself(void)
{
    assert(runtime_start() == RT_EOK);
    runtime_request_stop();
    self_thread = threads[0];

    /* A task may request fail-closed shutdown, but the Runtime must retain all
     * owners when Task Manager rejects self-join. The main-thread service then
     * retries the same shutdown transaction from a non-owner context. */
    assert(runtime_rollback_start() == STATUS_NOT_PERMITTED);
    assert(runtime_shutdown_pending());
    assert(cleanup_calls == 0u && cleanup_sem_detaches == 0u);
    self_thread = RT_NULL;

    /* Simulate the Runtime coordinator retry after the task exits. */
    assert(runtime_service() == STATUS_OK);
    assert(!runtime_shutdown_pending());
    assert(task_manager_can_start());
}

static void test_detach_failure_is_retryable(void)
{
    fail_start_at = 2u;
    fail_detach_at = 1u;
    assert(runtime_start() != RT_EOK);
    assert(shutdown_result == STATUS_NOT_READY && !task_manager_can_start());
    fail_start_at = 0u;
    fail_detach_at = 0u;
    assert(runtime_service() == STATUS_OK);
    assert(!runtime_shutdown_pending());
    assert(task_manager_can_start());
}

static void test_partial_detach_failure_retries_only_unreleased_suffix(void)
{
    fail_start_at = 2u;
    fail_detach_at = 2u;

    assert(runtime_start() != RT_EOK);
    assert(shutdown_result == STATUS_NOT_READY);
    assert(detach_calls == 2u);
    assert(threads[1]->detached);
    assert(!threads[2]->detached);
    assert(!task_manager_can_start());

    fail_start_at = 0u;
    fail_detach_at = 0u;
    assert(runtime_service() == STATUS_OK);
    assert(!runtime_shutdown_pending());
    assert(detach_calls == EXPECTED_TASK_COUNT);
    assert(detach_attempts[1] == 1u);
    assert(detach_attempts[2] == 2u);
    for (unsigned i = 3u; i < EXPECTED_TASK_COUNT; ++i)
    {
        assert(threads[i]->detached);
        assert(detach_attempts[i] == 1u);
    }
    assert(task_manager_can_start());

    assert(runtime_start() == RT_EOK);
    runtime_request_stop();
    assert(task_manager_stop() == STATUS_OK);
}

static void test_cleanup_semaphore_detach_failure_is_retryable(void)
{
    assert(runtime_start() == RT_EOK);
    runtime_request_stop();
    fail_cleanup_sem_detach = 1u;

    assert(task_manager_stop() == STATUS_NOT_READY);
    assert(cleanup_calls == EXPECTED_TASK_COUNT);
    assert(cleanup_sem_detaches == 1u);
    assert(!task_manager_can_start());

    /* Every TCB has already acknowledged cleanup. The failed IPC detach must
     * be retried without rerunning cleanup or making the manager startable. */
    assert(task_manager_stop() == STATUS_OK);
    assert(cleanup_calls == EXPECTED_TASK_COUNT);
    assert(cleanup_sem_detaches == 2u);
    assert(task_manager_can_start());
    fail_cleanup_sem_detach = 0u;

    assert(runtime_start() == RT_EOK);
    runtime_request_stop();
    assert(task_manager_stop() == STATUS_OK);
    assert(task_manager_can_start());
}

static void test_init_failures_leave_manager_reusable(void)
{
    fail_runtime_init = 1u;
    assert(runtime_start() != RT_EOK);
    assert(task_manager_can_start());
    fail_runtime_init = 0u;

    fail_sem_init = 1u;
    assert(runtime_start() != RT_EOK);
    assert(shutdown_result == STATUS_OK && task_manager_can_start());
    fail_sem_init = 0u;
}

static void test_stop_between_prepare_and_initialize_skips_resource_acquisition(void)
{
    const unsigned init_before = runtime_initialize_calls;
    const unsigned shutdown_before = shutdown_calls;
    const unsigned startup_before = startup_calls;
    const unsigned thread_before = thread_count;

    cancel_start_after_prepare = 1u;
    assert(runtime_start() != RT_EOK);
    assert(runtime_initialize_calls == init_before);
    assert(startup_calls == startup_before && thread_count == thread_before);
    assert(shutdown_calls == shutdown_before + 1u);
    assert(shutdown_result == STATUS_OK);
    assert(task_manager_can_start());

    cancel_start_after_prepare = 0u;
    assert(runtime_start() == RT_EOK);
    runtime_request_stop();
    assert(task_manager_stop() == STATUS_OK);
}

static void test_stop_request_during_initialization_rolls_back(void)
{
    const unsigned shutdown_before = shutdown_calls;

    cancel_start_after_init = 0u;
    cancel_during_runtime_init = 1u;
    assert(runtime_start() != RT_EOK);
    assert(startup_calls == 0u && detach_calls == 0u && cleanup_calls == 0u);
    assert(shutdown_calls == shutdown_before + 1u);
    assert(shutdown_result == STATUS_OK);
    assert(task_manager_can_start());

    cancel_start_after_init = 0u;
    cancel_during_runtime_init = 0u;
    assert(runtime_start() == RT_EOK);
    runtime_request_stop();
    assert(task_manager_stop() == STATUS_OK);
}

static void test_stop_request_during_thread_initialization_stops_acquisition(void)
{
    cancel_start_after_init = 0u;
    cancel_during_thread_init_at = 2u;

    assert(runtime_start() != RT_EOK);
    assert(thread_count == 2u);
    assert(startup_calls == 0u);
    assert(detach_calls == 2u && cleanup_calls == 2u);
    assert(cleanup_sem_detaches == 1u);
    assert(task_manager_can_start());

    cancel_during_thread_init_at = 0u;
    cancel_start_after_init = 0u;
}

static void test_stop_request_during_thread_startup_stops_starting_suffix(void)
{
    const unsigned shutdown_before = shutdown_calls;

    cancel_start_after_init = 0u;
    cancel_during_startup_at = 2u;
    assert(runtime_start() != RT_EOK);
    assert(startup_calls == 2u);
    assert(detach_calls == EXPECTED_TASK_COUNT - 2u);
    assert(cleanup_calls == EXPECTED_TASK_COUNT);
    assert(shutdown_calls == shutdown_before + 1u);
    assert(shutdown_result == STATUS_OK);
    assert(task_manager_can_start());

    cancel_during_startup_at = 0u;
    cancel_start_after_init = 0u;
    assert(runtime_start() == RT_EOK);
    runtime_request_stop();
    assert(task_manager_stop() == STATUS_OK);
}

static void test_reentrant_start_is_rejected(void)
{
    reenter_start = 1u;
    assert(runtime_start() == RT_EOK);
    assert(nested_start_result == -RT_EBUSY);
    assert(startup_calls == EXPECTED_TASK_COUNT);
    runtime_request_stop();
    assert(task_manager_stop() == STATUS_OK);
    assert(task_manager_can_start());
}

static void test_concurrent_stop_is_serialized(void)
{
    assert(runtime_start() == RT_EOK);
    runtime_request_stop();
    reenter_stop = 1u;
    assert(task_manager_stop() == STATUS_OK);
    assert(nested_stop_result == STATUS_NOT_READY);
    assert(task_manager_can_start());
}

static void test_stop_from_interrupt_is_rejected(void)
{
    assert(runtime_start() == RT_EOK);
    runtime_request_stop();
    interrupt_nest = 1u;
    assert(task_manager_stop() == STATUS_NOT_PERMITTED);
    assert(cleanup_calls == 0u && cleanup_sem_detaches == 0u);
    assert(!task_manager_can_start());
    interrupt_nest = 0u;
    assert(task_manager_stop() == STATUS_OK);
    assert(task_manager_can_start());
}

static void test_cleanup_ack_is_per_thread_and_idempotent(void)
{
    assert(runtime_start() == RT_EOK);
    runtime_request_stop();
    hold_deferred_cleanup = 1u;

    assert(threads[0] && threads[0]->cleanup);
    threads[0]->cleanup(threads[0]);
    threads[0]->cleanup(threads[0]);
    {
        struct rt_thread unknown_thread;
        memset(&unknown_thread, 0, sizeof(unknown_thread));
        threads[0]->cleanup(&unknown_thread);
    }
    assert(cleanup_sem_releases == 1u);

    timeout_once = 1u;
    assert(task_manager_stop() == STATUS_DEADLINE_MISSED);
    assert(cleanup_sem_detaches == 0u && !task_manager_can_start());

    hold_deferred_cleanup = 0u;
    assert(task_manager_stop() == STATUS_OK);
    assert(cleanup_calls == EXPECTED_TASK_COUNT);
    assert(cleanup_sem_releases == EXPECTED_TASK_COUNT);
    assert(task_manager_can_start());
}

int main(void)
{
    test_normal_stop_and_restart();
    test_sensor_mpc_and_actuator_exits_latch_fault_until_shutdown();
    test_reentrant_start_is_rejected();
    test_concurrent_stop_is_serialized();
    test_partial_start_rollback();
    test_stop_between_prepare_and_initialize_skips_resource_acquisition();
    test_stop_request_during_initialization_rolls_back();
    test_stop_request_during_thread_initialization_stops_acquisition();
    test_stop_request_during_thread_startup_stops_starting_suffix();
    test_timeout_retains_resources_then_retries();
    test_owner_cannot_join_itself();
    test_detach_failure_is_retryable();
    test_partial_detach_failure_retries_only_unreleased_suffix();
    test_cleanup_semaphore_detach_failure_is_retryable();
    test_stop_from_interrupt_is_rejected();
    test_cleanup_ack_is_per_thread_and_idempotent();
    test_init_failures_leave_manager_reusable();
    puts("task manager lifecycle tests: PASS");
    return 0;
}
