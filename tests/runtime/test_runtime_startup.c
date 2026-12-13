#define _POSIX_C_SOURCE 200809L
#include <assert.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "runtime_internal.h"
#include "task_config.h"
#include "sample_acquisition/sensor_input.h"
#include "device_adapter/actuator_device.h"
#include "output_guard/actuator_guard.h"
#include "ins_interface.h"
#include "control_interface.h"
#include "fms_interface.h"
#include "guidance_update/guidance.h"
#include "telemetry_link/telemetry_link.h"
#include "sim/hil_link.h"

RuntimeData runtime_data;
RuntimeStats runtime_stats;

typedef enum {
    STEP_NONE = 0,
    STEP_CLOCK_READ,
    STEP_PARAMETERS,
    STEP_CALIBRATION,
    STEP_RUNTIME_DATA,
    STEP_TELEMETRY_RELEASE,
    STEP_DSHOT_START,
    STEP_IMU_START,
    STEP_GUARD_DRIVER,
    STEP_ESTIMATOR_VALIDATE,
    STEP_CONTROLLER_VALIDATE,
    STEP_FMS_VALIDATE,
    STEP_GUIDANCE_VALIDATE,
    STEP_ACTUATOR_VALIDATE,
    STEP_ESTIMATOR_INIT,
    STEP_CONTROLLER_INIT,
    STEP_FMS_INIT,
    STEP_GUIDANCE_INIT,
    STEP_ACTUATOR_INIT,
    STEP_SENSOR_PREPARE,
    STEP_COUNT
} StartupStep;

static StartupStep fail_at;
static StartupStep cancel_at;
static unsigned data_deinit_failures;
static bool data_user_active;
static unsigned imu_stop_failures;
static unsigned radio_reclaim_failures;
static unsigned dshot_close_failures;
static unsigned inhibit_failures;
static unsigned estimator_stop_failures;
static unsigned controller_stop_failures;
static unsigned fms_stop_failures;
static unsigned guidance_stop_failures;
static unsigned actuator_stop_failures;
static uint32_t estimator_profile_hash;
static float controller_mass_kg;

static unsigned data_owned;
static unsigned radio_open;
static unsigned radio_released;
static unsigned dshot_open;
static unsigned dshot_inhibited;
static unsigned imu_open;
static unsigned estimator_active;
static unsigned controller_active;
static unsigned fms_active;
static unsigned guidance_active;
static unsigned actuator_active;
static unsigned guard_driver_installed;

static unsigned calls[STEP_COUNT];
static unsigned stop_calls[5];
static struct rt_thread *rt_threads[16];
static unsigned rt_thread_count;
static __thread unsigned rt_critical_depth;
static __thread bool pause_after_shutdown_claim;
static unsigned rt_fake_tick;
static unsigned rt_sem_init_failures;
static unsigned rt_sem_active;
static unsigned rt_sem_detach_failures;
static unsigned rt_thread_init_fail_at;
static unsigned rt_thread_start_fail_at;
static unsigned rt_thread_detach_failures;
static unsigned rt_thread_init_calls;
static unsigned rt_thread_start_calls;

/* Host-side RT-Thread critical-section model. Recursive locking is required
 * because production paths nest interrupt masking inside scheduler critical
 * sections (and cleanup callbacks query Runtime state while joining). */
static pthread_mutex_t rt_kernel_mutex;

static void rt_kernel_mutex_init(void)
{
    pthread_mutexattr_t attr;
    assert(pthread_mutexattr_init(&attr) == 0);
    assert(pthread_mutexattr_settype(&attr, PTHREAD_MUTEX_RECURSIVE) == 0);
    assert(pthread_mutex_init(&rt_kernel_mutex, &attr) == 0);
    assert(pthread_mutexattr_destroy(&attr) == 0);
}

static void rt_kernel_lock(void)
{
    assert(pthread_mutex_lock(&rt_kernel_mutex) == 0);
}

static void rt_kernel_unlock(void)
{
    assert(pthread_mutex_unlock(&rt_kernel_mutex) == 0);
}

typedef struct {
    pthread_mutex_t mutex;
    pthread_cond_t condition;
    int armed;
    int entered;
    int released;
} TestPause;

static TestPause parameters_pause = {
    PTHREAD_MUTEX_INITIALIZER, PTHREAD_COND_INITIALIZER, 0, 0, 0
};
static TestPause inhibit_pause = {
    PTHREAD_MUTEX_INITIALIZER, PTHREAD_COND_INITIALIZER, 0, 0, 0
};
static TestPause shutdown_claim_pause = {
    PTHREAD_MUTEX_INITIALIZER, PTHREAD_COND_INITIALIZER, 0, 0, 0
};

static void pause_reset(TestPause *pause)
{
    assert(pthread_mutex_lock(&pause->mutex) == 0);
    pause->armed = 0;
    pause->entered = 0;
    pause->released = 1;
    assert(pthread_cond_broadcast(&pause->condition) == 0);
    assert(pthread_mutex_unlock(&pause->mutex) == 0);
}

static void pause_arm(TestPause *pause)
{
    assert(pthread_mutex_lock(&pause->mutex) == 0);
    pause->armed = 1;
    pause->entered = 0;
    pause->released = 0;
    assert(pthread_mutex_unlock(&pause->mutex) == 0);
}

static void pause_wait(TestPause *pause)
{
    assert(pthread_mutex_lock(&pause->mutex) == 0);
    if (pause->armed)
    {
        pause->entered = 1;
        assert(pthread_cond_broadcast(&pause->condition) == 0);
        while (!pause->released)
        {
            assert(pthread_cond_wait(&pause->condition, &pause->mutex) == 0);
        }
        pause->armed = 0;
    }
    assert(pthread_mutex_unlock(&pause->mutex) == 0);
}

static void pause_wait_entered(TestPause *pause)
{
    struct timespec deadline;
    assert(clock_gettime(CLOCK_REALTIME, &deadline) == 0);
    deadline.tv_sec += 5;
    assert(pthread_mutex_lock(&pause->mutex) == 0);
    while (!pause->entered)
    {
        assert(pthread_cond_timedwait(&pause->condition, &pause->mutex,
                                      &deadline) == 0);
    }
    assert(pthread_mutex_unlock(&pause->mutex) == 0);
}

static void pause_release(TestPause *pause)
{
    assert(pthread_mutex_lock(&pause->mutex) == 0);
    pause->released = 1;
    assert(pthread_cond_broadcast(&pause->condition) == 0);
    assert(pthread_mutex_unlock(&pause->mutex) == 0);
}

static void dummy_task(void *parameter) { (void)parameter; }
#define DEFINE_TASK(symbol, label, prio) \
    static rt_uint8_t symbol##_stack[64]; \
    const TaskDescriptor symbol = {label, dummy_task, symbol##_stack, \
                                   sizeof(symbol##_stack), prio}
DEFINE_TASK(task_sensor, "sensor", TASK_SENSOR_PRIORITY);
DEFINE_TASK(task_mission, "mission", TASK_MISSION_PRIORITY);
DEFINE_TASK(task_mpc, "mpc", TASK_MPC_PRIORITY);
DEFINE_TASK(task_actuator, "actuator", TASK_ACTUATOR_PRIORITY);
DEFINE_TASK(task_sim, "sim", TASK_SIM_PRIORITY);
DEFINE_TASK(task_communication, "telemetry", TASK_COMMUNICATION_PRIORITY);
DEFINE_TASK(task_supervisor, "supervisor", TASK_SUPERVISOR_PRIORITY);

static int should_fail(StartupStep step)
{
    return fail_at == step;
}

static void maybe_cancel(StartupStep step)
{
    if (cancel_at == step)
    {
        cancel_at = STEP_NONE;
        assert(runtime_stop() == STATUS_NOT_READY);
    }
}

static Status step_status(StartupStep step)
{
    ++calls[step];
    maybe_cancel(step);
    return should_fail(step) ? STATUS_NOT_READY : STATUS_OK;
}

static void reset_fixture(void)
{
    pause_reset(&parameters_pause);
    pause_reset(&inhibit_pause);
    pause_reset(&shutdown_claim_pause);
    fail_at = STEP_NONE;
    cancel_at = STEP_NONE;
    data_deinit_failures = 0u;
    data_user_active = false;
    imu_stop_failures = 0u;
    radio_reclaim_failures = 0u;
    dshot_close_failures = 0u;
    inhibit_failures = 0u;
    estimator_stop_failures = 0u;
    controller_stop_failures = 0u;
    fms_stop_failures = 0u;
    guidance_stop_failures = 0u;
    actuator_stop_failures = 0u;

    data_owned = 0u;
    estimator_profile_hash = PRODUCT_PROFILE_ID;
    controller_mass_kg = 1.0f;
    radio_open = 0u;
    radio_released = 0u;
    dshot_open = 0u;
    dshot_inhibited = 0u;
    imu_open = 0u;
    estimator_active = 0u;
    controller_active = 0u;
    fms_active = 0u;
    guidance_active = 0u;
    actuator_active = 0u;
    guard_driver_installed = 0u;

    memset(calls, 0, sizeof(calls));
    memset(stop_calls, 0, sizeof(stop_calls));
    memset(&runtime_data, 0, sizeof(runtime_data));
    memset(&runtime_stats, 0, sizeof(runtime_stats));
    memset(rt_threads, 0, sizeof(rt_threads));
    rt_thread_count = 0u;
    rt_critical_depth = 0u;
    rt_fake_tick = 0u;
    rt_sem_init_failures = 0u;
    rt_sem_active = 0u;
    rt_sem_detach_failures = 0u;
    rt_thread_init_fail_at = 0u;
    rt_thread_start_fail_at = 0u;
    rt_thread_detach_failures = 0u;
    rt_thread_init_calls = 0u;
    rt_thread_start_calls = 0u;
}

static void assert_all_released(void)
{
    assert(rt_thread_count == 0u);
    assert(rt_sem_active == 0u);
    assert(runtime_data.imu_event.initialized == 0);
    assert(runtime_data.plan_event.initialized == 0);
    assert(runtime_data.mpc_event.initialized == 0);
    assert(data_owned == 0u);
    assert(radio_open == 0u);
    assert(dshot_open == 0u);
    assert(imu_open == 0u);
    assert(estimator_active == 0u);
    assert(controller_active == 0u);
    assert(fms_active == 0u);
    assert(guidance_active == 0u);
    assert(actuator_active == 0u);
}

/* Platform/configuration stubs. */
Status clock_read(ClockInstant *out)
{
    if (should_fail(STEP_CLOCK_READ))
    {
        return STATUS_NOT_READY;
    }
    memset(out, 0, sizeof(*out));
    out->monotonic_us = 1000u;
    out->boot_id = 7u;
    out->time_epoch = 1u;
    maybe_cancel(STEP_CLOCK_READ);
    return STATUS_OK;
}

Status clock_now_us(uint64_t *mono_us)
{
    if (!mono_us) return STATUS_INVALID_ARGUMENT;
    *mono_us = 1000u;
    return STATUS_OK;
}

void ins_sim_config(ProductEstimatorConfig *config)
{
    memset(config, 0, sizeof(*config));
    config->profile_hash = estimator_profile_hash;
    config->config_version = 1u;
}

void control_sim_config(ProductControllerConfig *config)
{
    memset(config, 0, sizeof(*config));
    config->profile_hash = PRODUCT_PROFILE_ID;
    config->config_version = 1u;
    config->payload.mass_kg = controller_mass_kg;
}

uint32_t fms_selected_policy_id(void) { return 1u; }

void fms_default_config(ProductFmsConfig *config)
{
    memset(config, 0, sizeof(*config));
    config->profile_hash = PRODUCT_PROFILE_ID;
    config->config_version = 1u;
}

void runtime_apply_ground_safety(ProductFmsConfigPayload *payload)
{
    (void)payload;
}

void guidance_default_config(ProductGuidanceConfig *config)
{
    memset(config, 0, sizeof(*config));
    config->profile_hash = PRODUCT_PROFILE_ID;
    config->config_version = 1u;
}

void sensor_imu_default_encoding(sensor_imu_config_t *config)
{
    memset(config, 0, sizeof(*config));
}

/* Early runtime services. They intentionally record partial acquisition before
 * returning a failure so rollback must reclaim the acquired owner. */
Status runtime_parameters_init(const ProductControllerConfigPayload *defaults)
{
    (void)defaults;
    pause_wait(&parameters_pause);
    return step_status(STEP_PARAMETERS);
}

Status runtime_calibration_init(sensor_imu_config_t *imu)
{
    (void)imu;
    return step_status(STEP_CALIBRATION);
}

bool runtime_calibration_mag_ready(void) { return false; }

int runtime_data_init(uint64_t start_us)
{
    (void)start_us;
    data_owned = 1u;
    runtime_data.imu_event.initialized = 1;
    runtime_data.plan_event.initialized = 1;
    runtime_data.mpc_event.initialized = 1;
    ++calls[STEP_RUNTIME_DATA];
    maybe_cancel(STEP_RUNTIME_DATA);
    return should_fail(STEP_RUNTIME_DATA) ? RT_EIO : RT_EOK;
}

Status runtime_data_deinit(void)
{
    if (!data_owned) return STATUS_OK;
    if (data_deinit_failures)
    {
        --data_deinit_failures;
        return STATUS_NOT_READY;
    }
    data_owned = 0u;
    runtime_data.imu_event.initialized = 0;
    runtime_data.plan_event.initialized = 0;
    runtime_data.mpc_event.initialized = 0;
    return STATUS_OK;
}

bool runtime_data_quiesce(void) { return !data_user_active; }

void runtime_data_record_event(unsigned source, unsigned ns, unsigned reason,
                               unsigned severity, uint64_t now)
{
    (void)source; (void)ns; (void)reason; (void)severity; (void)now;
}

/* Peripheral owners. */
Status telemetry_link_release_radio(void)
{
    radio_open = 0u;
    radio_released = 1u;
    return step_status(STEP_TELEMETRY_RELEASE);
}

Status telemetry_link_stop(void)
{
    radio_released = 1u;
    if (radio_reclaim_failures)
    {
        --radio_reclaim_failures;
        return STATUS_NOT_READY;
    }
    radio_open = 0u;
    return STATUS_OK;
}

Status hil_link_close(void) { return STATUS_OK; }

Status actuator_device_start(void)
{
    dshot_open = 1u;
    dshot_inhibited = 0u;
    return step_status(STEP_DSHOT_START);
}

Status actuator_device_inhibit_checked(void)
{
    pause_wait(&inhibit_pause);
    if (!dshot_open) return STATUS_OK;
    if (inhibit_failures)
    {
        --inhibit_failures;
        return STATUS_NOT_READY;
    }
    dshot_inhibited = 1u;
    return STATUS_OK;
}

Status actuator_device_close(void)
{
    if (!dshot_open) return STATUS_OK;
    assert(dshot_inhibited);
    if (dshot_close_failures)
    {
        --dshot_close_failures;
        return STATUS_NOT_READY;
    }
    dshot_open = 0u;
    return STATUS_OK;
}

void actuator_device_inhibit(void)
{
    (void)actuator_device_inhibit_checked();
}

uint32_t actuator_device_faults(void) { return 0u; }

Status actuator_device_commit(const uint16_t commands[4], uint64_t *actual_apply_us)
{
    (void)commands; (void)actual_apply_us;
    return STATUS_NOT_READY;
}

Status actuator_device_poll_apply(uint64_t *actual_apply_us)
{
    (void)actual_apply_us;
    return STATUS_NOT_READY;
}

Status sensor_imu_start(void (*notify)(void))
{
    (void)notify;
    imu_open = 1u;
    return step_status(STEP_IMU_START);
}

Status sensor_imu_stop(void)
{
    if (!imu_open) return STATUS_OK;
    if (imu_stop_failures)
    {
        --imu_stop_failures;
        return STATUS_NOT_READY;
    }
    imu_open = 0u;
    return STATUS_OK;
}

Status actuator_guard_set_driver(const ActuatorDriver *driver)
{
    if (!driver) return STATUS_INVALID_ARGUMENT;
    if (should_fail(STEP_GUARD_DRIVER))
    {
        ++calls[STEP_GUARD_DRIVER];
        maybe_cancel(STEP_GUARD_DRIVER);
        return STATUS_NOT_READY;
    }
    guard_driver_installed = 1u;
    return step_status(STEP_GUARD_DRIVER);
}

/* Port validation and initialization stubs. Each Init deliberately marks its
 * owner acquired before a possible failure, matching partial-init semantics. */
Status estimator_validate(const ProductProfile *profile)
{
    (void)profile;
    return step_status(STEP_ESTIMATOR_VALIDATE);
}

Status controller_validate(const ProductProfile *profile)
{
    (void)profile;
    return step_status(STEP_CONTROLLER_VALIDATE);
}

Status fms_policy_validate(const ProductProfile *profile)
{
    (void)profile;
    return step_status(STEP_FMS_VALIDATE);
}

Status guidance_validate(const ProductProfile *profile)
{
    (void)profile;
    return step_status(STEP_GUIDANCE_VALIDATE);
}

Status actuator_validate(const ProductProfile *profile)
{
    (void)profile;
    return step_status(STEP_ACTUATOR_VALIDATE);
}

Status estimator_init(const ProductEstimatorConfig *config)
{
    (void)config;
    estimator_active = 1u;
    return step_status(STEP_ESTIMATOR_INIT);
}

Status controller_init(const ProductControllerConfig *config)
{
    (void)config;
    controller_active = 1u;
    return step_status(STEP_CONTROLLER_INIT);
}

Status fms_policy_init(const ProductFmsConfig *config)
{
    (void)config;
    fms_active = 1u;
    return step_status(STEP_FMS_INIT);
}

Status guidance_init(const ProductGuidanceConfig *config)
{
    (void)config;
    guidance_active = 1u;
    return step_status(STEP_GUIDANCE_INIT);
}

Status actuator_init(const ProductActuatorConfig *config)
{
    (void)config;
    actuator_active = 1u;
    return step_status(STEP_ACTUATOR_INIT);
}

Status task_sensor_prepare(const sensor_imu_config_t *imu,
                           const ProductEstimatorConfigPayload *estimator,
                           const ClockInstant *clock)
{
    (void)imu; (void)estimator; (void)clock;
    return step_status(STEP_SENSOR_PREPARE);
}

/* Snapshot publication is reached only after all Init stages succeeded. */
Status estimator_get_snapshot(NavigationSnapshot *output)
{
    memset(output, 0, sizeof(*output));
    return STATUS_OK;
}

Status estimator_get_capability(NavigationCapability *output)
{
    memset(output, 0, sizeof(*output));
    return STATUS_OK;
}

Status actuator_poll(uint64_t evaluation_time_us, ActuatorStatus *status)
{
    (void)evaluation_time_us;
    memset(status, 0, sizeof(*status));
    return STATUS_OK;
}

Status actuator_get_capability(ActuatorCapability *output)
{
    memset(output, 0, sizeof(*output));
    return STATUS_OK;
}

/* Stop owners retain their state when the injected Stop fails. */
Status actuator_stop(void)
{
    ++stop_calls[0];
    if (actuator_stop_failures)
    {
        --actuator_stop_failures;
        return STATUS_NOT_READY;
    }
    actuator_active = 0u;
    return STATUS_OK;
}

Status guidance_stop(void)
{
    ++stop_calls[1];
    if (guidance_stop_failures)
    {
        --guidance_stop_failures;
        return STATUS_NOT_READY;
    }
    guidance_active = 0u;
    return STATUS_OK;
}

Status fms_policy_stop(void)
{
    ++stop_calls[2];
    if (fms_stop_failures)
    {
        --fms_stop_failures;
        return STATUS_NOT_READY;
    }
    fms_active = 0u;
    return STATUS_OK;
}

Status controller_stop(void)
{
    ++stop_calls[3];
    if (controller_stop_failures)
    {
        --controller_stop_failures;
        return STATUS_NOT_READY;
    }
    controller_active = 0u;
    return STATUS_OK;
}

Status estimator_stop(void)
{
    ++stop_calls[4];
    if (estimator_stop_failures)
    {
        --estimator_stop_failures;
        return STATUS_NOT_READY;
    }
    estimator_active = 0u;
    return STATUS_OK;
}

/* Minimal RT-Thread model: the Task Manager uses the real production code;
 * the test kernel delivers deferred cleanup callbacks when the main owner
 * waits on the cleanup semaphore. */
static void process_deferred_cleanup(void)
{
    for (unsigned i = 0u; i < rt_thread_count; ++i)
    {
        struct rt_thread *thread = rt_threads[i];
        if (thread && !thread->cleanup_done &&
            (thread->detached || (thread->started && !runtime_running())))
        {
            thread->cleanup_done = 1;
            if (thread->cleanup) thread->cleanup(thread);
        }
    }
}

rt_err_t rt_sem_init(struct rt_semaphore *sem, const char *name,
                     unsigned value, unsigned flag)
{
    (void)flag;
    if (!sem) return RT_EINVAL;
    if (rt_sem_init_failures)
    {
        --rt_sem_init_failures;
        return RT_ERROR;
    }
    sem->name = name;
    sem->count = value;
    sem->initialized = 1;
    ++rt_sem_active;
    return RT_EOK;
}

rt_err_t rt_sem_release(struct rt_semaphore *sem)
{
    if (!sem || !sem->initialized) return RT_EINVAL;
    ++sem->count;
    return RT_EOK;
}

rt_err_t rt_sem_take(struct rt_semaphore *sem, rt_int32_t wait)
{
    (void)wait;
    if (!sem || !sem->initialized) return RT_EINVAL;
    if (sem->name && strcmp(sem->name, "flight_exit") == 0)
        process_deferred_cleanup();
    if (sem->count)
    {
        --sem->count;
        return RT_EOK;
    }
    return RT_ERROR;
}

rt_err_t rt_sem_detach(struct rt_semaphore *sem)
{
    if (!sem || !sem->initialized) return RT_EINVAL;
    if (sem->name && strcmp(sem->name, "flight_exit") == 0 &&
        rt_sem_detach_failures)
    {
        --rt_sem_detach_failures;
        return RT_ERROR;
    }
    sem->initialized = 0;
    assert(rt_sem_active > 0u);
    --rt_sem_active;
    if (sem->name && strcmp(sem->name, "flight_exit") == 0)
        rt_thread_count = 0u;
    return RT_EOK;
}

rt_err_t rt_thread_init(struct rt_thread *thread, const char *name,
                        void (*entry)(void *), void *parameter, void *stack,
                        rt_uint32_t stack_size, rt_uint8_t priority, rt_uint32_t tick)
{
    (void)entry; (void)parameter; (void)stack; (void)stack_size;
    (void)priority; (void)tick;
    ++rt_thread_init_calls;
    if (rt_thread_init_fail_at &&
        rt_thread_init_calls == rt_thread_init_fail_at)
        return RT_ERROR;
    if (!thread || rt_thread_count >= sizeof(rt_threads) / sizeof(rt_threads[0]))
        return RT_EINVAL;
    memset(thread, 0, sizeof(*thread));
    thread->name = name;
    thread->initialized = 1;
    rt_threads[rt_thread_count++] = thread;
    return RT_EOK;
}

rt_err_t rt_thread_startup(rt_thread_t thread)
{
    ++rt_thread_start_calls;
    if (!thread || rt_critical_depth == 0u) return RT_EINVAL;
    if (rt_thread_start_fail_at &&
        rt_thread_start_calls == rt_thread_start_fail_at)
        return RT_ERROR;
    thread->started = 1;
    return RT_EOK;
}

rt_err_t rt_thread_detach(rt_thread_t thread)
{
    if (!thread || rt_critical_depth == 0u) return RT_EINVAL;
    if (rt_thread_detach_failures)
    {
        --rt_thread_detach_failures;
        return RT_ERROR;
    }
    thread->detached = 1;
    process_deferred_cleanup();
    return RT_EOK;
}

rt_thread_t rt_thread_self(void) { return RT_NULL; }
rt_uint8_t rt_interrupt_get_nest(void) { return 0u; }
rt_base_t rt_enter_critical(void)
{
    rt_kernel_lock();
    ++rt_critical_depth;
    return (rt_base_t)rt_critical_depth;
}
void rt_exit_critical(void)
{
    assert(rt_critical_depth);
    --rt_critical_depth;
    rt_kernel_unlock();
}
rt_base_t rt_hw_interrupt_disable(void)
{
    rt_kernel_lock();
    return 0;
}
void rt_hw_interrupt_enable(rt_base_t level)
{
    (void)level;
    rt_kernel_unlock();
    if (pause_after_shutdown_claim) {
        pause_after_shutdown_claim = false;
        pause_wait(&shutdown_claim_pause);
    }
}
rt_tick_t rt_tick_from_millisecond(rt_int32_t ms) { return (rt_tick_t)ms; }
rt_tick_t rt_tick_get(void) { return rt_fake_tick; }

static void rollback_failed_startup(void)
{
    assert(runtime_start() != RT_EOK);
    assert(!runtime_running());
    if (runtime_shutdown_pending())
        assert(runtime_service() == STATUS_OK);
    assert(!runtime_shutdown_pending());
    assert(task_manager_can_start());
    assert(runtime_stats.last_error != STATUS_OK);
    assert_all_released();
}

static void test_every_startup_stage_rolls_back_and_restarts(void)
{
    static const StartupStep failures[] = {
        STEP_CLOCK_READ,
        STEP_PARAMETERS,
        STEP_CALIBRATION,
        STEP_RUNTIME_DATA,
        STEP_TELEMETRY_RELEASE,
        STEP_DSHOT_START,
        STEP_IMU_START,
        STEP_GUARD_DRIVER,
        STEP_ESTIMATOR_VALIDATE,
        STEP_CONTROLLER_VALIDATE,
        STEP_FMS_VALIDATE,
        STEP_GUIDANCE_VALIDATE,
        STEP_ACTUATOR_VALIDATE,
        STEP_ESTIMATOR_INIT,
        STEP_CONTROLLER_INIT,
        STEP_FMS_INIT,
        STEP_GUIDANCE_INIT,
        STEP_ACTUATOR_INIT,
        STEP_SENSOR_PREPARE
    };

    for (unsigned i = 0u; i < sizeof(failures) / sizeof(failures[0]); ++i)
    {
        reset_fixture();
        fail_at = failures[i];
        rollback_failed_startup();
        if (failures[i] == STEP_GUIDANCE_INIT)
            assert(calls[STEP_DSHOT_START] == 0u);

        /* A fresh generation must be accepted only after all owners from the
         * failed generation have actually completed their release. */
        fail_at = STEP_NONE;
        assert(runtime_start() == RT_EOK);
        assert(runtime_running());
        assert(runtime_stop() == STATUS_OK);
        assert_all_released();
    }
}

static void test_invalid_configuration_rejected_before_starting_owners(void)
{
    reset_fixture();
    estimator_profile_hash ^= 1u;
    rollback_failed_startup();
    assert(runtime_stats.last_error == STATUS_PROFILE_MISMATCH);
    assert(calls[STEP_PARAMETERS] == 0u && calls[STEP_DSHOT_START] == 0u);

    reset_fixture();
    controller_mass_kg = INFINITY;
    rollback_failed_startup();
    assert(runtime_stats.last_error == STATUS_PROFILE_MISMATCH);
    assert(calls[STEP_PARAMETERS] == 0u && calls[STEP_DSHOT_START] == 0u);
}

static void test_stop_request_at_resource_boundaries_rolls_back(void)
{
    static const StartupStep cancellations[] = {
        STEP_RUNTIME_DATA,
        STEP_DSHOT_START,
        STEP_ESTIMATOR_INIT,
        STEP_SENSOR_PREPARE
    };

    for (unsigned i = 0u; i < sizeof(cancellations) / sizeof(cancellations[0]); ++i)
    {
        reset_fixture();
        cancel_at = cancellations[i];
        rollback_failed_startup();
    }
}

static void test_partial_startup_cleanup_failure_blocks_restart_until_retry(void)
{
    reset_fixture();
    fail_at = STEP_SENSOR_PREPARE;
    data_deinit_failures = 1u;

    assert(runtime_start() != RT_EOK);
    assert(runtime_shutdown_pending());
    assert(data_owned == 1u);
    assert(runtime_prepare_start() == -RT_EBUSY);

    assert(runtime_service() == STATUS_OK);
    assert(!runtime_shutdown_pending());
    assert_all_released();

    fail_at = STEP_NONE;
    assert(runtime_start() == RT_EOK);
    assert(runtime_stop() == STATUS_OK);
}

static void test_imu_stop_failure_retains_later_startup_owners(void)
{
    reset_fixture();
    fail_at = STEP_IMU_START;
    imu_stop_failures = 1u;

    assert(runtime_start() != RT_EOK);
    assert(runtime_shutdown_pending());
    assert(imu_open == 1u);
    assert(dshot_open == 1u);
    assert(data_owned == 1u);
    assert(estimator_active == 1u && controller_active == 1u);
    assert(runtime_prepare_start() == -RT_EBUSY);

    assert(runtime_service() == STATUS_OK);
    assert_all_released();

    fail_at = STEP_NONE;
    assert(runtime_start() == RT_EOK);
    assert(runtime_stop() == STATUS_OK);
}

static void test_algorithm_stop_failure_retains_output_and_ipc_owners(void)
{
    reset_fixture();
    fail_at = STEP_SENSOR_PREPARE;
    estimator_stop_failures = 1u;

    assert(runtime_start() != RT_EOK);
    assert(runtime_shutdown_pending());
    assert(estimator_active == 1u);
    assert(dshot_open == 1u);
    assert(data_owned == 1u);
    assert(runtime_prepare_start() == -RT_EBUSY);

    assert(runtime_service() == STATUS_OK);
    assert_all_released();

    fail_at = STEP_NONE;
    assert(runtime_start() == RT_EOK);
    assert(runtime_stop() == STATUS_OK);
}

static void test_output_guard_stop_failure_retains_all_downstream_owners(void)
{
    reset_fixture();
    fail_at = STEP_SENSOR_PREPARE;
    actuator_stop_failures = 2u;

    assert(runtime_start() != RT_EOK);
    assert(runtime_shutdown_pending());
    assert(dshot_open == 1u && data_owned == 1u);
    assert(estimator_active == 1u && actuator_active == 1u);
    assert(runtime_prepare_start() == -RT_EBUSY);

    assert(runtime_service() == STATUS_OK);
    assert_all_released();

    fail_at = STEP_NONE;
    assert(runtime_start() == RT_EOK);
    assert(runtime_stop() == STATUS_OK);
}

static void test_dshot_inhibit_and_close_failures_are_retryable(void)
{
    reset_fixture();
    fail_at = STEP_SENSOR_PREPARE;
    inhibit_failures = 2u;
    dshot_close_failures = 1u;

    assert(runtime_start() != RT_EOK);
    assert(runtime_shutdown_pending());
    assert(dshot_open == 1u && data_owned == 1u);
    assert(runtime_prepare_start() == -RT_EBUSY);

    /* The first service retry confirms inhibit, releases modules, then the
     * injected device Close failure must retain the DShot handle and IPCs. */
    assert(runtime_service() == STATUS_NOT_READY);
    assert(dshot_open == 1u && dshot_inhibited == 1u);
    assert(data_owned == 1u);
    assert(runtime_prepare_start() == -RT_EBUSY);

    assert(runtime_service() == STATUS_OK);
    assert_all_released();

    fail_at = STEP_NONE;
    assert(runtime_start() == RT_EOK);
    assert(runtime_stop() == STATUS_OK);
}

static void test_async_stop_is_completed_by_service(void)
{
    reset_fixture();
    assert(runtime_start() == RT_EOK);
    dshot_close_failures = 1u;

    runtime_request_stop();
    assert(!runtime_running() && runtime_shutdown_pending());
    assert(dshot_open == 1u && imu_open == 1u && data_owned == 1u);
    assert(runtime_prepare_start() == -RT_EBUSY);

    assert(runtime_service() == STATUS_NOT_READY);
    assert(runtime_shutdown_pending() && !runtime_running());
    assert(dshot_open == 1u && dshot_inhibited == 1u && data_owned == 1u);
    assert(runtime_prepare_start() == -RT_EBUSY);

    assert(runtime_service() == STATUS_OK);
    assert(!runtime_shutdown_pending() && task_manager_can_start());
    assert_all_released();
    assert(runtime_start() == RT_EOK);
    assert(runtime_stop() == STATUS_OK);
}

static void test_radio_reclaim_failure_preserves_remaining_owners(void)
{
    reset_fixture();
    fail_at = STEP_IMU_START;
    radio_reclaim_failures = 1u;

    assert(runtime_start() != RT_EOK);
    assert(runtime_shutdown_pending());
    assert(radio_released == 1u && radio_open == 0u);
    assert(imu_open == 1u && dshot_open == 1u && data_owned == 1u);

    assert(runtime_service() == STATUS_OK);
    assert_all_released();

    fail_at = STEP_NONE;
    assert(runtime_start() == RT_EOK);
    assert(runtime_stop() == STATUS_OK);
}

static void test_chained_startup_rollback_failures_recover_in_owner_order(void)
{
    reset_fixture();
    fail_at = STEP_IMU_START;
    inhibit_failures = 2u;
    radio_reclaim_failures = 1u;
    imu_stop_failures = 1u;
    guidance_stop_failures = 1u;
    fms_stop_failures = 1u;
    controller_stop_failures = 1u;
    estimator_stop_failures = 1u;
    dshot_close_failures = 1u;
    data_deinit_failures = 1u;

    assert(runtime_start() != RT_EOK);
    assert(runtime_shutdown_pending());
    assert(runtime_prepare_start() == -RT_EBUSY);

    for (unsigned retry = 0u; retry < 16u && runtime_shutdown_pending(); ++retry)
    {
        (void)runtime_service();
        if (runtime_shutdown_pending())
        {
            assert(runtime_prepare_start() == -RT_EBUSY);
        }
    }
    assert(!runtime_shutdown_pending());
    assert_all_released();

    fail_at = STEP_NONE;
    assert(runtime_start() == RT_EOK);
    assert(runtime_stop() == STATUS_OK);
}

static void test_cleanup_semaphore_init_failure_rolls_back_modules(void)
{
    reset_fixture();
    rt_sem_init_failures = 1u;

    assert(runtime_start() != RT_EOK);
    assert(runtime_stats.last_error == STATUS_NOT_READY);
    assert(task_manager_can_start());
    assert(rt_thread_init_calls == 0u);
    assert_all_released();
}

static void test_partial_tcb_init_failure_rolls_back_initialized_prefix(void)
{
    reset_fixture();
    rt_thread_init_fail_at = 3u;

    assert(runtime_start() != RT_EOK);
    assert(runtime_stats.last_error == STATUS_NOT_READY);
    assert(rt_thread_init_calls == 3u);
    assert(rt_thread_count == 0u);
    assert(task_manager_can_start());
    assert_all_released();
}

static void test_partial_thread_start_failure_joins_started_prefix_and_detaches_suffix(void)
{
    reset_fixture();
    rt_thread_start_fail_at = 3u;

    assert(runtime_start() != RT_EOK);
    assert(runtime_stats.last_error == STATUS_NOT_READY);
    assert(rt_thread_init_calls == 7u);
    assert(rt_thread_start_calls == 3u);
    assert(rt_thread_count == 0u);
    assert(task_manager_can_start());
    assert_all_released();
}

static void test_successful_initialization_has_one_complete_release(void)
{
    reset_fixture();
    assert(runtime_start() == RT_EOK);
    assert(runtime_running());
    assert(runtime_stop() == STATUS_OK);
    assert_all_released();
    assert(runtime_stop() == STATUS_OK);
    assert_all_released();
}

static void test_repeated_lifecycle_fault_stress_has_no_owner_leaks(void)
{
    enum { STRESS_CYCLES = 128 };

    for (unsigned cycle = 0u; cycle < STRESS_CYCLES; ++cycle)
    {
        reset_fixture();

        switch (cycle % 5u)
        {
        case 0u:
            /* Clean Start/Stop generation. */
            assert(runtime_start() == RT_EOK);
            assert(rt_thread_count > 0u && rt_sem_active == 1u);
            assert(runtime_stop() == STATUS_OK);
            break;

        case 1u:
            /* RuntimeData Deinit fails once during startup rollback. */
            fail_at = STEP_SENSOR_PREPARE;
            data_deinit_failures = 1u;
            assert(runtime_start() != RT_EOK);
            assert(runtime_shutdown_pending());
            assert(runtime_service() == STATUS_OK);
            break;

        case 2u:
            /* Partial thread startup plus a failed static-TCB Detach. */
            rt_thread_start_fail_at = 3u;
            rt_thread_detach_failures = 1u;
            assert(runtime_start() != RT_EOK);
            assert(runtime_shutdown_pending());
            assert(rt_thread_count > 0u && rt_sem_active == 1u);
            assert(runtime_prepare_start() == -RT_EBUSY);
            assert(runtime_service() == STATUS_OK);
            break;

        case 3u:
            /* All task cleanup acknowledgements arrive, but semaphore Detach
             * fails. The semaphore and TCB generation must remain owned until
             * the next Runtime Service retry succeeds. */
            assert(runtime_start() == RT_EOK);
            rt_sem_detach_failures = 1u;
            assert(runtime_stop() == STATUS_NOT_READY);
            assert(runtime_shutdown_pending());
            assert(rt_thread_count > 0u && rt_sem_active == 1u);
            assert(runtime_prepare_start() == -RT_EBUSY);
            assert(runtime_service() == STATUS_OK);
            break;

        default:
            /* Device inhibit recovers after join, then DShot Close fails once. */
            assert(runtime_start() == RT_EOK);
            inhibit_failures = 1u;
            dshot_close_failures = 1u;
            assert(runtime_stop() == STATUS_NOT_READY);
            assert(runtime_shutdown_pending());
            assert(dshot_open == 1u && dshot_inhibited == 1u);
            assert(data_owned == 1u);
            assert(runtime_service() == STATUS_OK);
            break;
        }

        assert(!runtime_shutdown_pending());
        assert(task_manager_can_start());
        assert_all_released();
    }
}

typedef struct {
    int result;
} IntCallResult;

typedef struct {
    Status result;
} StatusCallResult;

static void *call_runtime_start(void *argument)
{
    IntCallResult *result = (IntCallResult *)argument;
    result->result = runtime_start();
    return RT_NULL;
}

static void *call_runtime_stop(void *argument)
{
    StatusCallResult *result = (StatusCallResult *)argument;
    result->result = runtime_stop();
    return RT_NULL;
}

static void *call_runtime_service(void *argument)
{
    StatusCallResult *result = (StatusCallResult *)argument;
    result->result = runtime_service();
    return RT_NULL;
}

typedef struct {
    Status (*entry)(void);
    Status result;
} PausedShutdownCall;

static void *call_paused_shutdown(void *argument)
{
    PausedShutdownCall *call = argument;
    pause_after_shutdown_claim = true;
    call->result = call->entry();
    return RT_NULL;
}

static void test_shutdown_claim_blocks_delayed_stop_across_restart(void)
{
    for (unsigned service = 0; service < 2u; ++service) {
        pthread_t delayed;
        PausedShutdownCall call = {service ? runtime_service : runtime_stop, STATUS_NOT_READY};
        reset_fixture();
        assert(runtime_start() == RT_EOK);
        if (service)
            runtime_request_stop();
        pause_arm(&shutdown_claim_pause);
        assert(pthread_create(&delayed, RT_NULL, call_paused_shutdown, &call) == 0);
        pause_wait_entered(&shutdown_claim_pause);

        /* This pause is immediately after the first lifecycle critical section.
         * The caller must already own teardown, even before it inhibits. */
        assert(runtime_stop() == STATUS_NOT_READY);
        assert(runtime_prepare_start() == -RT_EBUSY);
        pause_release(&shutdown_claim_pause);
        assert(pthread_join(delayed, RT_NULL) == 0 && call.result == STATUS_OK);
        assert_all_released();
        assert(runtime_start() == RT_EOK);
        assert(runtime_service() == STATUS_OK && runtime_running());
        assert(runtime_stop() == STATUS_OK);
    }
}

static void test_external_ipc_user_defers_resource_destruction(void)
{
    reset_fixture();
    assert(runtime_start() == RT_EOK);
    data_user_active = true;
    runtime_request_stop();
    assert(runtime_service() == STATUS_NOT_READY);
    assert(task_manager_can_start()); /* All managed owners have acknowledged. */
    assert(imu_open && data_owned && dshot_open && dshot_inhibited && controller_active);
    assert(runtime_prepare_start() == -RT_EBUSY);
    data_user_active = false;
    assert(runtime_service() == STATUS_OK);
    assert_all_released();
}

static void test_concurrent_start_stop_service_during_initialization(void)
{
    pthread_t start_thread, stop_thread, service_thread;
    IntCallResult start_result = {0};
    StatusCallResult stop_result = {STATUS_OK};
    StatusCallResult service_result = {STATUS_NOT_READY};

    reset_fixture();
    pause_arm(&parameters_pause);
    assert(pthread_create(&start_thread, RT_NULL, call_runtime_start,
                          &start_result) == 0);
    pause_wait_entered(&parameters_pause);

    /* Start is held inside Runtime initialization. Stop must only publish
     * cancellation; Service must not tear down a partially acquired generation. */
    assert(pthread_create(&stop_thread, RT_NULL, call_runtime_stop,
                          &stop_result) == 0);
    assert(pthread_create(&service_thread, RT_NULL, call_runtime_service,
                          &service_result) == 0);
    assert(pthread_join(stop_thread, RT_NULL) == 0);
    assert(pthread_join(service_thread, RT_NULL) == 0);

    assert(stop_result.result == STATUS_NOT_READY);
    assert(service_result.result == STATUS_OK);
    assert(!runtime_shutdown_pending());

    pause_release(&parameters_pause);
    assert(pthread_join(start_thread, RT_NULL) == 0);
    assert(start_result.result != RT_EOK);
    assert(!runtime_running());
    assert(!runtime_shutdown_pending());
    assert(task_manager_can_start());
    assert_all_released();
}

static void test_concurrent_second_start_is_rejected(void)
{
    pthread_t first_thread, second_thread;
    IntCallResult first_result = {0};
    IntCallResult second_result = {0};

    reset_fixture();
    pause_arm(&parameters_pause);
    assert(pthread_create(&first_thread, RT_NULL, call_runtime_start,
                          &first_result) == 0);
    pause_wait_entered(&parameters_pause);

    assert(pthread_create(&second_thread, RT_NULL, call_runtime_start,
                          &second_result) == 0);
    assert(pthread_join(second_thread, RT_NULL) == 0);
    assert(second_result.result == -RT_EBUSY);

    pause_release(&parameters_pause);
    assert(pthread_join(first_thread, RT_NULL) == 0);
    assert(first_result.result == RT_EOK);
    assert(runtime_running());
    assert(runtime_stop() == STATUS_OK);
    assert(task_manager_can_start());
    assert_all_released();
}

static void test_concurrent_stop_and_service_reentry_is_serialized(void)
{
    enum { SERVICE_CALLERS = 4, STOP_CALLERS = 2 };
    pthread_t first_stop_thread;
    pthread_t service_threads[SERVICE_CALLERS];
    pthread_t stop_threads[STOP_CALLERS];
    StatusCallResult first_stop = {STATUS_NOT_READY};
    StatusCallResult service_results[SERVICE_CALLERS];
    StatusCallResult stop_results[STOP_CALLERS];

    reset_fixture();
    assert(runtime_start() == RT_EOK);
    pause_arm(&inhibit_pause);
    assert(pthread_create(&first_stop_thread, RT_NULL, call_runtime_stop,
                          &first_stop) == 0);
    pause_wait_entered(&inhibit_pause);

    /* The first Stop owns the teardown transaction and is blocked in the
     * injected inhibit operation. Concurrent Service/Stop calls must not
     * enter a second teardown or release any owner twice. */
    for (unsigned i = 0u; i < SERVICE_CALLERS; ++i)
    {
        service_results[i].result = STATUS_OK;
        assert(pthread_create(&service_threads[i], RT_NULL,
                              call_runtime_service, &service_results[i]) == 0);
    }
    for (unsigned i = 0u; i < STOP_CALLERS; ++i)
    {
        stop_results[i].result = STATUS_OK;
        assert(pthread_create(&stop_threads[i], RT_NULL,
                              call_runtime_stop, &stop_results[i]) == 0);
    }

    for (unsigned i = 0u; i < SERVICE_CALLERS; ++i)
    {
        assert(pthread_join(service_threads[i], RT_NULL) == 0);
        assert(service_results[i].result == STATUS_NOT_READY);
    }
    for (unsigned i = 0u; i < STOP_CALLERS; ++i)
    {
        assert(pthread_join(stop_threads[i], RT_NULL) == 0);
        assert(stop_results[i].result == STATUS_NOT_READY);
    }
    assert(runtime_shutdown_pending());

    pause_release(&inhibit_pause);
    assert(pthread_join(first_stop_thread, RT_NULL) == 0);
    assert(first_stop.result == STATUS_OK);
    assert(!runtime_shutdown_pending());
    assert(runtime_service() == STATUS_OK);
    assert(task_manager_can_start());
    assert_all_released();
}

int main(void)
{
    rt_kernel_mutex_init();
    test_invalid_configuration_rejected_before_starting_owners();
    test_every_startup_stage_rolls_back_and_restarts();
    test_stop_request_at_resource_boundaries_rolls_back();
    test_partial_startup_cleanup_failure_blocks_restart_until_retry();
    test_imu_stop_failure_retains_later_startup_owners();
    test_algorithm_stop_failure_retains_output_and_ipc_owners();
    test_output_guard_stop_failure_retains_all_downstream_owners();
    test_dshot_inhibit_and_close_failures_are_retryable();
    test_async_stop_is_completed_by_service();
    test_external_ipc_user_defers_resource_destruction();
    test_radio_reclaim_failure_preserves_remaining_owners();
    test_chained_startup_rollback_failures_recover_in_owner_order();
    test_cleanup_semaphore_init_failure_rolls_back_modules();
    test_partial_tcb_init_failure_rolls_back_initialized_prefix();
    test_partial_thread_start_failure_joins_started_prefix_and_detaches_suffix();
    test_successful_initialization_has_one_complete_release();
    test_concurrent_start_stop_service_during_initialization();
    test_concurrent_second_start_is_rejected();
    test_shutdown_claim_blocks_delayed_stop_across_restart();
    for (unsigned cycle = 0u; cycle < 16u; ++cycle)
    {
        test_concurrent_stop_and_service_reentry_is_serialized();
    }
    test_repeated_lifecycle_fault_stress_has_no_owner_leaks();
    puts("Runtime startup rollback, concurrent lifecycle and resource stress tests: PASS");
    return 0;
}
