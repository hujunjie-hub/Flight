#include "runtime_internal.h"
#include "sample_acquisition/sensor_input.h"
#include "device_adapter/actuator_device.h"
#include "output_guard/actuator_guard.h"
#include "ins_interface.h"
#include "control_interface.h"
#include "fms_interface.h"
#include "guidance_update/guidance.h"
#include "telemetry_link/telemetry_link.h"
#ifdef FLIGHT_SIM_LINK
#include "sim/hil_link.h"
#endif
#include <string.h>
#ifdef FLIGHT_HOST_SIL
void flight_sil_configure_controller(ProductControllerConfig *controller);
#endif
#define LOG_TAG "runtime"
#include <ulog.h>

typedef struct {
    ProductProfile profile;
    ProductEstimatorConfig estimator;
    ProductControllerConfig controller;
    ProductFmsConfig fms;
    ProductGuidanceConfig guidance;
    ProductActuatorConfig actuator;
    sensor_imu_config_t imu;
    uint32_t provisional;
} RuntimeConfig;

static RuntimeConfig config;
static volatile uint8_t running;
static volatile uint8_t runtime_lifecycle;
static volatile uint8_t shutdown_in_progress;
static volatile uint8_t shutdown_requested;
static uint32_t initialized_modules;
static rt_base_t permit_irq_level;

enum {
    RUNTIME_LIFECYCLE_STOPPED = 0u,
    RUNTIME_LIFECYCLE_INITIALIZING = 1u,
    RUNTIME_LIFECYCLE_RUNNING = 2u,
    RUNTIME_LIFECYCLE_STOPPING = 3u
};

enum {
    RUNTIME_MODULE_ESTIMATOR = 1u << 0,
    RUNTIME_MODULE_CONTROLLER = 1u << 1,
    RUNTIME_MODULE_FMS = 1u << 2,
    RUNTIME_MODULE_GUIDANCE = 1u << 3,
    RUNTIME_MODULE_ACTUATOR = 1u << 4
};

#ifdef FLIGHT_RUNTIME_SHUTDOWN_TEST
void runtime_test_prepare_shutdown(void)
{
    rt_base_t level = rt_hw_interrupt_disable();

    runtime_lifecycle = RUNTIME_LIFECYCLE_RUNNING;
    running = 1u;
    shutdown_in_progress = 0u;
    shutdown_requested = 0u;
    initialized_modules = RUNTIME_MODULE_ESTIMATOR |
                          RUNTIME_MODULE_CONTROLLER |
                          RUNTIME_MODULE_FMS |
                          RUNTIME_MODULE_GUIDANCE |
                          RUNTIME_MODULE_ACTUATOR;
    runtime_stats.started = 1u;

    rt_hw_interrupt_enable(level);
}
#endif

/* Output policy of this image. BENCH_INHIBIT (1) is the only policy allowed in
 * a flight build. The Host SIL harness (tests/simulation/sil_flight.c) defines
 * FLIGHT_HOST_SIL to use SIM_CONTROLLED_STOP (2), which spec 04 section M7
 * restricts to Host/Plant targets and which never exists as a motor driver
 * here: the SIL replaces the guard driver with a recording stub.
 *
 * The bench closed-loop acceptance image (FLIGHT_BENCH_CLOSED_LOOP) also uses
 * SIM_CONTROLLED_STOP so the M4->M5->M6->M7 chain can execute. The default
 * bench adapter is a dry run. Separate DShot bench modes are compile-time
 * opt-ins and cannot change the policy of a regular flight image. */
#if defined(FLIGHT_HOST_SIL) && !defined(FLIGHT_HOST_TEST)
#error "Simulation output policy requires the Host test target"
#endif
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_BENCH_CLOSED_LOOP)
#define FLIGHT_OUTPUT_POLICY_ID 2u
#define FLIGHT_VERIFIED_INPUT_MASK ((1u << PREARM_ID_COUNT) - 1u)
#else
#define FLIGHT_OUTPUT_POLICY_ID 1u
#define FLIGHT_VERIFIED_INPUT_MASK 0u
#endif
#if defined(FLIGHT_MAG_AIDING_UNCALIBRATED) && FLIGHT_OUTPUT_POLICY_ID != 1u
#error "Uncalibrated magnetic aiding requires BENCH_INHIBIT"
#endif

static void permit_lock(void)
{
    permit_irq_level = rt_hw_interrupt_disable();
}

static void permit_unlock(void)
{
    rt_hw_interrupt_enable(permit_irq_level);
}

static void signal_imu_ready(void)
{
    if (running)
    {
        (void)rt_sem_release(&runtime_data.imu_event);
    }
}

static void load_bench_config(RuntimeConfig *out)
{
    memset(out, 0, sizeof(*out));
    out->provisional = 1u;
    out->profile = (ProductProfile){
        .product_profile_id = PRODUCT_PROFILE_ID,
        .profile_version = PRODUCT_CONTRACT_REVISION,
        .profile_hash = PRODUCT_PROFILE_ID,
        .nav_layout_id = PRODUCT_NAV_LAYOUT_ID,
        .motion_reference_layout_id = PRODUCT_MOTION_REFERENCE_LAYOUT_ID,
        .actuator_layout_id = PRODUCT_ACTUATOR_LAYOUT_ID,
        .fms_policy_id = fms_selected_policy_id(),
        .estimator_impl_id = PRODUCT_ESTIMATOR_IMPL_ID,
        .guidance_impl_id = PRODUCT_GUIDANCE_IMPL_ID,
        .controller_impl_id = PRODUCT_CONTROLLER_IMPL_ID,
        .actuator_adapter_id = PRODUCT_ACTUATOR_ADAPTER_ID,
        .control_model_id = PRODUCT_CONTROL_MODEL_ID,
    };
    ins_sim_config(&out->estimator);
    /* Use a provisional local origin until GNSS supplies a valid candidate. */
#ifdef FLIGHT_HOST_SIL
    /* SIL profile: the bench supplies a complete origin so the estimator
     * accepts GNSS observations instead of staging them forever (see
     * KF-GINS bootstrap). The flight image keeps the 1-bit placeholder
     * and must obtain a real origin through M4 authorization. */
    out->estimator.payload.initial_origin_valid_mask = 3u;
#else
    out->estimator.payload.initial_origin_valid_mask = 1u;
#endif
    out->estimator.payload.initial_latitude_deg = 0;
    out->estimator.payload.initial_longitude_deg = 0;
    out->estimator.payload.initial_ellipsoid_height_m = 0;
    out->estimator.payload.aiding_mask &= ~PRODUCT_AIDING_MAG;
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_SIM_LINK)
    /* Virtual sensors carry their own field in body FRD and model variance. */
    out->estimator.payload.aiding_mask |= PRODUCT_AIDING_MAG;
#endif

    control_sim_config(&out->controller);
#ifdef FLIGHT_HOST_SIL
    flight_sil_configure_controller(&out->controller);
#endif
    fms_default_config(&out->fms);
    out->fms.payload.output_policy_id = FLIGHT_OUTPUT_POLICY_ID;
    out->fms.payload.verified_input_mask = FLIGHT_VERIFIED_INPUT_MASK;
    guidance_default_config(&out->guidance);
    out->guidance.payload.mass_kg = out->controller.payload.mass_kg;
    out->guidance.payload.gravity_mps2 = 9.80665f;
    out->actuator.profile_hash = out->profile.profile_hash;
    out->actuator.config_version = 1u;
    out->actuator.payload.output_policy_id = FLIGHT_OUTPUT_POLICY_ID;
    out->actuator.payload.esc_bit_rate = 300000u;
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_BENCH_CLOSED_LOOP)
    /* SIM_CONTROLLED_STOP requires the calibration identity and a monotone
     * thrust curve that BENCH_INHIBIT never reads. These numbers are the SIL /
     * bench dry-run fixture only: they are sized so a 5 N demand sits mid-curve
     * and the guard's clamp/slew path is exercised. The flight image carries the
     * product calibration instead and never compiles this block. */
    out->actuator.calibration_hash = 1u;
    out->actuator.calibration_set_id = 1u;
    out->actuator.payload.calibration_version = 1u;
    for (unsigned motor = 0; motor < PRODUCT_ACTUATOR_COUNT; ++motor)
    {
        out->actuator.payload.motor_to_timer_channel[motor] = (uint8_t)(motor + 1u);
        out->actuator.payload.thrust_curve_count[motor] = 2u;
        out->actuator.payload.thrust_curve_n[motor][0] = 0.0f;
        out->actuator.payload.thrust_curve_n[motor][1] = 10.0f;
        out->actuator.payload.dshot_curve_code[motor][0] = 48u;
        out->actuator.payload.dshot_curve_code[motor][1] = 2047u;
        out->actuator.payload.min_thrust_n[motor] = 0.0f;
        out->actuator.payload.max_thrust_n[motor] = 10.0f;
        out->actuator.payload.max_slew_nps[motor] = 100.0f;
    }
#endif

    sensor_imu_default_encoding(&out->imu);
    out->imu.pipeline_delay_uncertainty_us = 1u;
    out->imu.calibration_version = 1u;
    for (unsigned axis = 0; axis < 3u; ++axis)
    {
        out->imu.gyro_scale[axis] = out->imu.accel_scale[axis] = 1;
        out->imu.gyro_misalignment[axis][axis] = out->imu.accel_misalignment[axis][axis] = 1;
        out->imu.install_rotation[axis][axis] = 1;
    }
}

bool runtime_bench_inhibit_active(void)
{
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_BENCH_CLOSED_LOOP)
    /* The bench fixture and SIL use the test-only output policy. */
    return false;
#else
    return FLIGHT_OUTPUT_POLICY_ID == 1u && runtime_running();
#endif
}

#ifdef FLIGHT_NOR_LOG_ENABLE
bool runtime_nor_writes_allowed(void)
{
#ifdef FLIGHT_BENCH_CLOSED_LOOP
    /* The closed-loop bench image still has no flight authorization, so the
     * NOR event journal remains the durable record even though the actuator
     * policy is SIM_CONTROLLED_STOP for the dry-run loop. */
    return runtime_running();
#else
    return runtime_bench_inhibit_active();
#endif
}
#endif

static int runtime_initialization_cancelled(void)
{
    int cancelled;
    rt_base_t level = rt_hw_interrupt_disable();

    cancelled = shutdown_requested ||
                runtime_lifecycle != RUNTIME_LIFECYCLE_INITIALIZING;
    rt_hw_interrupt_enable(level);
    return cancelled;
}

#define CHECK_START_CANCELLED() do {                                      \
    if (runtime_initialization_cancelled())                               \
    {                                                                     \
        runtime_stats.last_error = STATUS_NOT_READY;                     \
        goto stop_runtime;                                                \
    }                                                                     \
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
    rt_base_t level = rt_hw_interrupt_disable();

    /* runtime_prepare_start() reserves INITIALIZING before the Task Manager
     * reserves STARTING. Do not re-open the start gate from inside init. */
    if (runtime_lifecycle != RUNTIME_LIFECYCLE_INITIALIZING || shutdown_requested)
    {
        rt_hw_interrupt_enable(level);
        return -RT_EBUSY;
    }
    running = 0u;
    initialized_modules = 0u;
    rt_hw_interrupt_enable(level);

    {
        const Status status = clock_read(&clock);
        if (status != STATUS_OK)
        {
            runtime_stats.last_error = status;
            goto stop_runtime;
        }
    }
    CHECK_START_CANCELLED();
    load_bench_config(&config);
    CHECK_START_CANCELLED();
    if (!config.provisional || config.actuator.payload.output_policy_id != FLIGHT_OUTPUT_POLICY_ID ||
        config.fms.payload.output_policy_id != FLIGHT_OUTPUT_POLICY_ID)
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
#endif
    {
        const Status status = actuator_device_start();
        if (status != STATUS_OK)
        {
            runtime_stats.last_error = status;
            goto stop_runtime;
        }
    }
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
    INIT_PORT(actuator_guard_set_driver(&driver));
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
    const Status imu_start = sensor_imu_start(signal_imu_ready);
    if (imu_start != STATUS_OK)
    {
        runtime_stats.last_error = imu_start;
        goto stop_runtime;
    }
#undef CHECK_START_CANCELLED
    level = rt_hw_interrupt_disable();
    if (shutdown_requested)
    {
        running = 0u;
        rt_hw_interrupt_enable(level);
        goto stop_runtime;
    }
    running = 1u;
    rt_hw_interrupt_enable(level);
    runtime_stats.provisional_parameters = config.provisional;
    runtime_data_record_event(SOURCE_PLATFORM, 0, 19, 1, clock.monotonic_us);
#if defined(FLIGHT_BENCH_DSHOT_REAL_ADAPTER)
    LOG_I("Flight initialized; DShot requires a bench session.");
#elif defined(FLIGHT_HOST_SIL)
    LOG_I("Flight pipeline initialized; task startup pending (SIM_CONTROLLED_STOP).");
#else
    LOG_I("Flight pipeline initialized; task startup pending: BENCH_INHIBIT, ARM unavailable.");
#endif
    return RT_EOK;

stop_runtime:
    runtime_request_stop();
    return -RT_ERROR;
}

int runtime_running(void)
{
    int is_running;
    rt_base_t level = rt_hw_interrupt_disable();

    is_running = running != 0u;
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
    running = 0u;
    runtime_stats.started = 0u;
    runtime_stats.last_error = STATUS_OK;
    shutdown_requested = 0u;
    initialized_modules = 0u;
    rt_hw_interrupt_enable(level);
    return RT_EOK;
}

void runtime_cancel_start(void)
{
    rt_base_t level = rt_hw_interrupt_disable();

    /* Called only if the Task Manager could not reserve STARTING. No Runtime
     * resource initialization has begun in that case. */
    if (runtime_lifecycle == RUNTIME_LIFECYCLE_INITIALIZING &&
        initialized_modules == 0u && !running)
    {
        runtime_lifecycle = RUNTIME_LIFECYCLE_STOPPED;
        shutdown_requested = 0u;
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

    running = 0u;
    runtime_stats.started = 0u;
    rt_hw_interrupt_enable(level);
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


Status runtime_stop(void)
{
    rt_base_t level;

    /* A synchronous teardown from an ISR is never valid. During STARTING,
     * request cancellation and let runtime_start() perform the rollback once
     * the current initialization step has returned. */
    if (rt_interrupt_get_nest() != 0u)
    {
        return STATUS_NOT_PERMITTED;
    }

    level = rt_hw_interrupt_disable();
    if (runtime_lifecycle == RUNTIME_LIFECYCLE_STOPPED)
    {
        rt_hw_interrupt_enable(level);
        return STATUS_OK;
    }
    if (runtime_lifecycle == RUNTIME_LIFECYCLE_INITIALIZING)
    {
        shutdown_requested = 1u;
        running = 0u;
        runtime_stats.started = 0u;
        rt_hw_interrupt_enable(level);
        return STATUS_NOT_READY;
    }
    rt_hw_interrupt_enable(level);

    runtime_request_stop();
    return runtime_shutdown();
}

Status runtime_shutdown(void)
{
    Status status;
    Status actuator_stop_status;
    rt_base_t level;

    if (rt_interrupt_get_nest() != 0u)
    {
        return STATUS_NOT_PERMITTED;
    }

    level = rt_hw_interrupt_disable();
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

    shutdown_in_progress = 1u;
    runtime_lifecycle = RUNTIME_LIFECYCLE_STOPPING;
    running = 0u;
    runtime_stats.started = 0u;
    rt_hw_interrupt_enable(level);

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
    actuator_stop_status = actuator_stop();
    if (actuator_stop_status != STATUS_OK)
    {
        runtime_stats.last_error = actuator_stop_status;
        LOG_E("M7 guard revocation failed; retaining actuator ownership");
    }

    status = task_manager_stop();
    if (status != STATUS_OK)
    {
        goto shutdown_deferred;
    }

    /* Complete M7 guard Stop only after every task has acknowledged exit.
     * The earlier call revokes the demand path before joining; this owner call
     * confirms the module is stopped before any downstream resource is released. */
    status = runtime_stop_module(RUNTIME_MODULE_ACTUATOR, actuator_stop);
    if (status != STATUS_OK)
    {
        goto shutdown_deferred;
    }

    /* A failed first inhibit is allowed a guarded retry after all output tasks
     * have exited. This post-join confirmation is a hard gate: no HIL, IMU,
     * algorithm, DShot-close, or RuntimeData owner is released while inhibit
     * remains unconfirmed. */
    status = actuator_device_inhibit_checked();
    if (status != STATUS_OK)
    {
        goto shutdown_deferred;
    }

#ifdef FLIGHT_SIM_LINK
    /* task_sim has exited and released its UART before the telemetry owner
     * attempts to reclaim the shared port. Failed close/reclaim is retryable. */
    status = hil_link_close();
    if (status != STATUS_OK)
    {
        goto shutdown_deferred;
    }
    status = telemetry_link_reclaim_radio();
    if (status != STATUS_OK)
    {
        goto shutdown_deferred;
    }
#endif

    status = sensor_imu_stop();
    if (status != STATUS_OK)
    {
        goto shutdown_deferred;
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
        goto shutdown_deferred;
    }

    status = actuator_device_inhibit_checked();
    if (status != STATUS_OK)
    {
        goto shutdown_deferred;
    }

    status = actuator_device_close();
    if (status != STATUS_OK)
    {
        goto shutdown_deferred;
    }

    status = runtime_data_deinit();
    if (status != STATUS_OK)
    {
        goto shutdown_deferred;
    }

    level = rt_hw_interrupt_disable();
    runtime_lifecycle = RUNTIME_LIFECYCLE_STOPPED;
    shutdown_requested = 0u;
    shutdown_in_progress = 0u;
    rt_hw_interrupt_enable(level);
    return STATUS_OK;

shutdown_deferred:
    runtime_stats.last_error = status;
    LOG_E("Runtime shutdown deferred; resources retained (status=%d)", status);
    level = rt_hw_interrupt_disable();
    shutdown_in_progress = 0u;
    rt_hw_interrupt_enable(level);
    return status;
}
