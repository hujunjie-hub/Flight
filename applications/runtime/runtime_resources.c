#include "runtime_internal.h"
#include "runtime_profile.h"
#include "runtime_resources.h"
#include "sample_acquisition/sensor_input.h"
#include "device_adapter/actuator_device.h"
#include "output_guard/actuator_guard.h"
#include "ins_interface.h"
#include "control_interface.h"
#include "fms_interface.h"
#include "guidance_update/guidance.h"
#ifdef FLIGHT_LOGGER_ENABLE
#include "logger/task_log_storage.h"
#endif
#ifdef FLIGHT_SIM_LINK
#include "sim/hil_link.h"
#endif
#include "telemetry_link/telemetry_link.h"
#define LOG_TAG "runtime"
#include <ulog.h>

static RuntimeConfig config;
/* Set before an Init that may acquire partial resources. Stop clears each bit
 * only after that owner confirms cleanup, including during startup rollback. */
static uint32_t initialized_modules;
#ifdef FLIGHT_LOGGER_ENABLE
static bool shutdown_core_released;
#endif
static rt_base_t permit_irq_level;

enum {
    RUNTIME_MODULE_ESTIMATOR = 1u << 0,
    RUNTIME_MODULE_CONTROLLER = 1u << 1,
    RUNTIME_MODULE_FMS = 1u << 2,
    RUNTIME_MODULE_GUIDANCE = 1u << 3,
    RUNTIME_MODULE_ACTUATOR = 1u << 4
};

#ifdef FLIGHT_RUNTIME_SHUTDOWN_TEST
void runtime_test_seed_resources(void)
{
    initialized_modules = RUNTIME_MODULE_ESTIMATOR |
                          RUNTIME_MODULE_CONTROLLER |
                          RUNTIME_MODULE_FMS |
                          RUNTIME_MODULE_GUIDANCE |
                          RUNTIME_MODULE_ACTUATOR;
#ifdef FLIGHT_LOGGER_ENABLE
    shutdown_core_released = false;
#endif
}
#endif

static void permit_lock(void)
{
    permit_irq_level = rt_hw_interrupt_disable();
}

static void permit_unlock(void)
{
    rt_hw_interrupt_enable(permit_irq_level);
}

#define CHECK_START_CANCELLED() do {                 \
    if (runtime_start_cancelled()) {                 \
        runtime_stats.last_error = STATUS_NOT_READY; \
        goto stop_runtime;                           \
    }                                                \
} while (0)

int runtime_initialize(void)
{
    static const ActuatorDriver driver = {
        .lock = permit_lock,
        .unlock = permit_unlock,
        .inhibit = actuator_device_inhibit,
        .commit = actuator_device_commit,
        .poll_apply = actuator_device_poll_apply,
        .fault_count = actuator_device_faults,
    };
    ClockInstant clock;

    if (runtime_start_cancelled())
        return -RT_EBUSY;

    {
        const Status status = clock_read(&clock);
        if (status != STATUS_OK)
        {
            runtime_stats.last_error = status;
            goto stop_runtime;
        }
    }
    CHECK_START_CANCELLED();
    runtime_profile_load_defaults(&config);
    CHECK_START_CANCELLED();
    if (!runtime_profile_matches(&config))
    {
        runtime_stats.last_error = STATUS_PROFILE_MISMATCH;
        goto stop_runtime;
    }
    /* The parameter catalog is part of the runtime contract, not a bench
     * convenience: the ground station must be able to read every exposed
     * parameter and apply a disarmed session update on the target as well. */
    {
        const Status status = runtime_parameters_init(&config.controller.payload);
        if (status != STATUS_OK)
        {
            runtime_stats.last_error = status;
            goto stop_runtime;
        }
    }
    CHECK_START_CANCELLED();
    {
        const Status status = runtime_calibration_init(&config.imu);
        if (status != STATUS_OK)
        {
            runtime_stats.last_error = status;
            goto stop_runtime;
        }
    }
    CHECK_START_CANCELLED();
    /* MAG heading aiding requires a stored magnetometer calibration; enabling
     * it without one would bias heading, so the product default (disabled) is
     * kept unless CAL_MAG_OK exists. */
#if defined(FLIGHT_MAG_AIDING_UNCALIBRATED)
    /* Bench/CR M3-MAG-HEADING-01: use the magnetometer without a stored
     * calibration. The measurement is delivered with a very large heading
     * variance so it only anchors yaw (removes drift) and cannot dominate the
     * attitude estimate. Production default stays calibration-gated. */
    config.estimator.payload.aiding_mask |= PRODUCT_AIDING_MAG;
#elif defined(FLIGHT_BENCH_TUNING) && (FLIGHT_OUTPUT_POLICY_ID == 1u || defined(FLIGHT_BENCH_CLOSED_LOOP)) && !defined(FLIGHT_SIM_LINK)
    /* A physical bench can complete compass calibration after boot. The
     * acquisition path still withholds every uncalibrated measurement. The
     * closed-loop bench image needs MAG aiding for a POS_HOLD heading
     * capability even though its actuator policy is the dry-run SIM policy. */
    config.estimator.payload.aiding_mask |= PRODUCT_AIDING_MAG;
#else
    if (runtime_calibration_mag_ready())
    {
        config.estimator.payload.aiding_mask |= PRODUCT_AIDING_MAG;
    }
#endif
    if (runtime_data_init(clock.monotonic_us) != RT_EOK)
    {
        runtime_stats.last_error = STATUS_NOT_READY;
        goto stop_runtime;
    }
    CHECK_START_CANCELLED();
#ifdef FLIGHT_SIM_LINK
    /* The HIL link takes the telemetry UART before any task polls it; M1 then
     * never opens that device, so only task_sim reads HIL frames from it. */
    {
        const Status status = telemetry_link_release_radio();
        if (status != STATUS_OK)
        {
            runtime_stats.last_error = status;
            goto stop_runtime;
        }
    }
    CHECK_START_CANCELLED();
#else
    telemetry_link_start(true);
#endif
#define INIT_PORT(call) do {                                              \
    CHECK_START_CANCELLED();                                              \
    Status result = (call);                                               \
    if (result != STATUS_OK)                                             \
    {                                                                    \
        LOG_E("Flight init %s failed: %d", #call, result);                \
        runtime_stats.last_error = result;                                \
        goto stop_runtime;                                               \
    }                                                                    \
    CHECK_START_CANCELLED();                                              \
} while (0)
    INIT_PORT(estimator_validate(&config.profile));
    INIT_PORT(controller_validate(&config.profile));
    INIT_PORT(fms_policy_validate(&config.profile));
    INIT_PORT(guidance_validate(&config.profile));
    INIT_PORT(actuator_validate(&config.profile));
    initialized_modules |= RUNTIME_MODULE_ESTIMATOR;
    INIT_PORT(estimator_init(&config.estimator));
    initialized_modules |= RUNTIME_MODULE_CONTROLLER;
    INIT_PORT(controller_init(&config.controller));
#if defined(FLIGHT_NOR_LOG_ENABLE) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
    runtime_tuning_storage_load(config.controller.parameter_hash);
#endif
    /* Ground safety limits come from the parameter catalog (tuning journal);
     * the FMS copies them at init, so overlay before fms_policy_init. */
    runtime_apply_ground_safety(&config.fms.payload);
    initialized_modules |= RUNTIME_MODULE_FMS;
    INIT_PORT(fms_policy_init(&config.fms));
    initialized_modules |= RUNTIME_MODULE_GUIDANCE;
    INIT_PORT(guidance_init(&config.guidance));
    INIT_PORT(actuator_device_start());
    INIT_PORT(actuator_guard_set_driver(&driver));
    initialized_modules |= RUNTIME_MODULE_ACTUATOR;
    INIT_PORT(actuator_init(&config.actuator));
    INIT_PORT(task_sensor_prepare(&config.imu, &config.estimator.payload, &clock));
#undef INIT_PORT
    (void)estimator_get_snapshot(&runtime_data.nav);
    (void)estimator_get_capability(&runtime_data.nav_cap);
    (void)actuator_poll(runtime_now_us(), &runtime_data.actuator);
    (void)actuator_get_capability(&runtime_data.actuator_cap);
    /* Register the IMU notification after component setup. The navigation
     * owner's first read starts DRDY/DMA, with the raw FIFO still empty. */
    CHECK_START_CANCELLED();
    const Status imu_start = sensor_imu_start(runtime_signal_imu_ready);
    if (imu_start != STATUS_OK)
    {
        runtime_stats.last_error = imu_start;
        goto stop_runtime;
    }
#undef CHECK_START_CANCELLED
    if (!runtime_publish_initialized())
        goto stop_runtime;
    runtime_stats.provisional_parameters = config.provisional;
    runtime_data_record_event(SOURCE_PLATFORM, 0, 19, 1, clock.monotonic_us);
#if defined(FLIGHT_BENCH_DSHOT_REAL_ADAPTER)
    LOG_I("Flight initialized; DShot requires a bench session.");
#elif defined(FLIGHT_HOST_SIL)
    LOG_I("Flight pipeline initialized with simulated actuation.");
#else
    LOG_I("Flight pipeline initialized; task startup pending: BENCH_INHIBIT, ARM unavailable.");
#endif
    return RT_EOK;

stop_runtime:
    runtime_request_stop();
    return -RT_ERROR;
}

static Status runtime_stop_module(uint32_t module, Status (*stop)(void))
{
    Status status;

    if (!(initialized_modules & module))
    {
        return STATUS_OK;
    }

    status = stop();
    if (status == STATUS_OK)
    {
        initialized_modules &= ~module;
    }
    return status;
}

static Status runtime_release_core(void)
{
    Status status;

    (void)runtime_data_quiesce();

    /* Physical inhibit and guard revocation precede all task joins. The device
     * remains open until every task has acknowledged its deferred exit. */
    status = actuator_device_inhibit_checked();
    if (status != STATUS_OK)
    {
        runtime_stats.last_error = status;
        LOG_E("Actuator driver inhibit not confirmed; retaining device ownership");
    }
    /* Revoke M7's permit/demand path before joining its task. Keep the module
     * ownership bit until the post-join Stop succeeds, so a failed join cannot
     * make the guard appear fully released. */
    const Status actuator_stop_status = actuator_stop();
    if (actuator_stop_status != STATUS_OK)
    {
        runtime_stats.last_error = actuator_stop_status;
        LOG_E("M7 guard revocation failed; retaining actuator ownership");
    }

    status = task_manager_stop();
    if (status != STATUS_OK)
    {
        return status;
    }

    /* Task joins cover the managed owners. Console and other admitted IPC
     * callers can still hold a lease, including while waiting for the mutex. */
    if (!runtime_data_quiesce())
    {
        return STATUS_NOT_READY;
    }

    /* Complete M7 guard Stop only after every task has acknowledged exit.
     * The earlier call revokes the demand path before joining; this owner call
     * confirms the module is stopped before any downstream resource is released. */
    status = runtime_stop_module(RUNTIME_MODULE_ACTUATOR, actuator_stop);
    if (status != STATUS_OK)
    {
        return status;
    }

    /* A failed first inhibit is allowed a guarded retry after all output tasks
     * have exited. This post-join confirmation is a hard gate: no HIL, IMU,
     * algorithm, DShot-close, or RuntimeData owner is released while inhibit
     * remains unconfirmed. */
    status = actuator_device_inhibit_checked();
    if (status != STATUS_OK)
    {
        return status;
    }

#ifdef FLIGHT_SIM_LINK
    status = hil_link_close();
    if (status != STATUS_OK)
    {
        return status;
    }
#else
    status = sensor_gnss_stop();
    if (status != STATUS_OK)
        return status;
    status = sensor_baro_mag_stop();
    if (status != STATUS_OK)
        return status;
#endif
    status = telemetry_link_stop();
    if (status != STATUS_OK)
        return status;

    status = sensor_imu_stop();
    if (status != STATUS_OK)
    {
        return status;
    }

    /* Stop the remaining algorithm modules only after their consumers exited. */
    status = runtime_stop_module(RUNTIME_MODULE_GUIDANCE, guidance_stop);
    if (status == STATUS_OK)
        status = runtime_stop_module(RUNTIME_MODULE_FMS, fms_policy_stop);
    if (status == STATUS_OK)
        status = runtime_stop_module(RUNTIME_MODULE_CONTROLLER, controller_stop);
    if (status == STATUS_OK)
        status = runtime_stop_module(RUNTIME_MODULE_ESTIMATOR, estimator_stop);
    if (status != STATUS_OK)
    {
        return status;
    }

    status = actuator_device_inhibit_checked();
    if (status != STATUS_OK)
    {
        return status;
    }

    status = actuator_device_close();
    if (status != STATUS_OK)
    {
        return status;
    }

    return runtime_data_deinit();
}

Status runtime_release_resources(void)
{
#ifdef FLIGHT_LOGGER_ENABLE
    if (!shutdown_core_released)
    {
        const Status status = runtime_release_core();
        if (status != STATUS_OK)
            return status;
        shutdown_core_released = true;
    }

    const Status status = task_log_storage_release();
    if (status == STATUS_OK)
        shutdown_core_released = false;
    return status;
#else
    return runtime_release_core();
#endif
}
