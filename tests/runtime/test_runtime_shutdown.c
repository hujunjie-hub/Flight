#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "runtime_internal.h"

RuntimeData runtime_data;
RuntimeStats runtime_stats;
void runtime_test_prepare_shutdown(void);

enum {
    CALL_INHIBIT = 1, CALL_ACTUATOR_STOP, CALL_TASK_STOP, CALL_HIL_CLOSE,
    CALL_RADIO_RECLAIM, CALL_IMU_STOP, CALL_GUIDANCE_STOP, CALL_FMS_STOP,
    CALL_CONTROLLER_STOP, CALL_ESTIMATOR_STOP, CALL_DSHOT_CLOSE, CALL_DATA_DEINIT,
    CALL_SD_RELEASE
};
static unsigned calls[64], call_count;
static unsigned inhibit_calls, inhibit_fail_mask;
static unsigned actuator_stop_calls, actuator_stop_fail_at;
static unsigned task_stop_failures, hil_close_failures, radio_failures;
static unsigned reenter_shutdown;
static Status nested_shutdown_result;
static unsigned reenter_service;
static Status nested_service_result;
static unsigned imu_stop_failures, guidance_failures, fms_failures;
static unsigned controller_failures, estimator_failures;
static unsigned dshot_close_failures, data_deinit_failures;
static unsigned sd_release_failures;
static unsigned interrupt_nest;

static void record_call(unsigned call)
{
    assert(call_count < sizeof(calls) / sizeof(calls[0]));
    calls[call_count++] = call;
}
static unsigned count_call(unsigned call)
{
    unsigned count = 0u;
    for (unsigned i = 0u; i < call_count; ++i)
        if (calls[i] == call) ++count;
    return count;
}
static void assert_not_called(unsigned call) { assert(count_call(call) == 0u); }

static void reset_state(void)
{
    memset(&runtime_data, 0, sizeof(runtime_data));
    memset(&runtime_stats, 0, sizeof(runtime_stats));
    memset(calls, 0, sizeof(calls));
    call_count = inhibit_calls = inhibit_fail_mask = 0u;
    actuator_stop_calls = actuator_stop_fail_at = 0u;
    task_stop_failures = hil_close_failures = radio_failures = 0u;
    reenter_shutdown = 0u;
    nested_shutdown_result = STATUS_OK;
    reenter_service = 0u;
    nested_service_result = STATUS_OK;
    imu_stop_failures = guidance_failures = fms_failures = 0u;
    controller_failures = estimator_failures = 0u;
    dshot_close_failures = data_deinit_failures = 0u;
    sd_release_failures = 0u;
    interrupt_nest = 0u;
    runtime_test_prepare_shutdown();
}

rt_base_t rt_hw_interrupt_disable(void) { return 0; }
void rt_hw_interrupt_enable(rt_base_t level) { (void)level; }
rt_uint8_t rt_interrupt_get_nest(void) { return (rt_uint8_t)interrupt_nest; }
rt_err_t rt_sem_release(struct rt_semaphore *sem) { (void)sem; return RT_EOK; }
bool runtime_data_quiesce(void) { return true; }

Status task_log_storage_release(void)
{
    record_call(CALL_SD_RELEASE);
    if (sd_release_failures) {
        --sd_release_failures;
        return STATUS_NOT_READY;
    }
    return STATUS_OK;
}

static void reset_state_to_stopped(void)
{
    reset_state();
    /* reset_state() deliberately starts from RUNNING so shutdown fault cases
     * can inject failures. These start-interleaving cases need a clean STOPPED
     * generation before they exercise runtime_prepare_start(). */
    assert(runtime_stop() == STATUS_OK);
    memset(calls, 0, sizeof(calls));
    call_count = 0u;
}

Status actuator_device_inhibit_checked(void)
{
    ++inhibit_calls;
    record_call(CALL_INHIBIT);
    if (inhibit_calls <= 32u && (inhibit_fail_mask & (1u << (inhibit_calls - 1u))))
        return STATUS_NOT_READY;
    return STATUS_OK;
}
/* runtime_initialize() builds a static actuator driver table that references
 * these entry points. The shutdown matrix never calls runtime_initialize(), so
 * they are only needed to satisfy the linker: without them this test only links
 * because --gc-sections drops the unreferenced table, which breaks under
 * AddressSanitizer because its global registration keeps the table alive. */
void actuator_device_inhibit(void)
{
    (void)actuator_device_inhibit_checked();
}
uint32_t actuator_device_faults(void) { return 0u; }
Status actuator_device_commit(const uint16_t commands[4], uint64_t *actual_apply_us)
{
    (void)commands;
    (void)actual_apply_us;
    return STATUS_NOT_READY;
}
Status actuator_device_poll_apply(uint64_t *actual_apply_us)
{
    (void)actual_apply_us;
    return STATUS_NOT_READY;
}
Status actuator_stop(void)
{
    ++actuator_stop_calls;
    record_call(CALL_ACTUATOR_STOP);
    return actuator_stop_fail_at == actuator_stop_calls ? STATUS_NOT_READY : STATUS_OK;
}
Status task_manager_stop(void)
{
    record_call(CALL_TASK_STOP);
    if (reenter_shutdown)
    {
        reenter_shutdown = 0u;
        nested_shutdown_result = runtime_stop();
    }
    if (reenter_service)
    {
        reenter_service = 0u;
        nested_service_result = runtime_service();
    }
    if (task_stop_failures) { --task_stop_failures; return STATUS_DEADLINE_MISSED; }
    return STATUS_OK;
}
Status hil_link_close(void)
{
    record_call(CALL_HIL_CLOSE);
    if (hil_close_failures) { --hil_close_failures; return STATUS_NOT_READY; }
    return STATUS_OK;
}
Status telemetry_link_stop(void)
{
    record_call(CALL_RADIO_RECLAIM);
    if (radio_failures) { --radio_failures; return STATUS_NOT_READY; }
    return STATUS_OK;
}
Status sensor_imu_stop(void)
{
    record_call(CALL_IMU_STOP);
    if (imu_stop_failures) { --imu_stop_failures; return STATUS_NOT_READY; }
    return STATUS_OK;
}
Status guidance_stop(void)
{
    record_call(CALL_GUIDANCE_STOP);
    if (guidance_failures) { --guidance_failures; return STATUS_NOT_READY; }
    return STATUS_OK;
}
Status fms_policy_stop(void)
{
    record_call(CALL_FMS_STOP);
    if (fms_failures) { --fms_failures; return STATUS_NOT_READY; }
    return STATUS_OK;
}
Status controller_stop(void)
{
    record_call(CALL_CONTROLLER_STOP);
    if (controller_failures) { --controller_failures; return STATUS_NOT_READY; }
    return STATUS_OK;
}
Status estimator_stop(void)
{
    record_call(CALL_ESTIMATOR_STOP);
    if (estimator_failures) { --estimator_failures; return STATUS_NOT_READY; }
    return STATUS_OK;
}
Status actuator_device_close(void)
{
    record_call(CALL_DSHOT_CLOSE);
    if (dshot_close_failures) { --dshot_close_failures; return STATUS_NOT_READY; }
    return STATUS_OK;
}
Status runtime_data_deinit(void)
{
    record_call(CALL_DATA_DEINIT);
    if (data_deinit_failures) { --data_deinit_failures; return STATUS_NOT_READY; }
    return STATUS_OK;
}

static void test_inhibit_failure_holds_all_downstream_owners(void)
{
    reset_state();
    inhibit_fail_mask = 0x3u;
    assert(runtime_stop() == STATUS_NOT_READY);
    assert(runtime_shutdown_pending() && inhibit_calls == 2u);
    assert(count_call(CALL_TASK_STOP) == 1u);
    assert_not_called(CALL_HIL_CLOSE);
    assert_not_called(CALL_RADIO_RECLAIM);
    assert_not_called(CALL_IMU_STOP);
    assert_not_called(CALL_GUIDANCE_STOP);
    assert_not_called(CALL_DSHOT_CLOSE);
    assert_not_called(CALL_DATA_DEINIT);
    inhibit_fail_mask = 0u;
    assert(runtime_service() == STATUS_OK);
    assert(!runtime_shutdown_pending());
}

static void test_first_inhibit_failure_recovers_after_join(void)
{
    reset_state();
    inhibit_fail_mask = 0x1u;
    assert(runtime_stop() == STATUS_OK);
    assert(inhibit_calls == 3u);
    assert(count_call(CALL_HIL_CLOSE) == 1u);
    assert(count_call(CALL_IMU_STOP) == 1u);
    assert(count_call(CALL_DSHOT_CLOSE) == 1u);
    assert(count_call(CALL_DATA_DEINIT) == 1u);
}

static void test_task_join_failure_blocks_peripheral_release(void)
{
    reset_state();
    task_stop_failures = 1u;
    assert(runtime_stop() == STATUS_DEADLINE_MISSED);
    assert(runtime_shutdown_pending());
    assert_not_called(CALL_HIL_CLOSE);
    assert_not_called(CALL_IMU_STOP);
    assert_not_called(CALL_DSHOT_CLOSE);
    assert_not_called(CALL_DATA_DEINIT);
    assert(runtime_service() == STATUS_OK);
}

static void test_post_join_guard_stop_failure_blocks_later_owners(void)
{
    reset_state();
    actuator_stop_fail_at = 2u;
    assert(runtime_stop() == STATUS_NOT_READY);
    assert(runtime_shutdown_pending());
    assert_not_called(CALL_HIL_CLOSE);
    assert_not_called(CALL_RADIO_RECLAIM);
    assert_not_called(CALL_IMU_STOP);
    assert_not_called(CALL_DSHOT_CLOSE);
    assert(runtime_service() == STATUS_OK);
}

static void test_hil_uart_close_failure_blocks_later_owners(void)
{
    reset_state();
    hil_close_failures = 1u;
    assert(runtime_stop() == STATUS_NOT_READY);
    assert(count_call(CALL_HIL_CLOSE) == 1u);
    assert_not_called(CALL_RADIO_RECLAIM);
    assert_not_called(CALL_IMU_STOP);
    assert_not_called(CALL_GUIDANCE_STOP);
    assert_not_called(CALL_DSHOT_CLOSE);
    assert_not_called(CALL_DATA_DEINIT);
    assert(runtime_service() == STATUS_OK);
}

static void test_radio_reclaim_failure_blocks_later_owners(void)
{
    reset_state();
    radio_failures = 1u;
    assert(runtime_stop() == STATUS_NOT_READY);
    assert(count_call(CALL_HIL_CLOSE) == 1u);
    assert(count_call(CALL_RADIO_RECLAIM) == 1u);
    assert_not_called(CALL_IMU_STOP);
    assert_not_called(CALL_GUIDANCE_STOP);
    assert_not_called(CALL_DSHOT_CLOSE);
    assert(runtime_service() == STATUS_OK);
}

static void test_imu_stop_failure_blocks_later_owners(void)
{
    reset_state();
    imu_stop_failures = 1u;
    assert(runtime_stop() == STATUS_NOT_READY);
    assert(count_call(CALL_IMU_STOP) == 1u);
    assert_not_called(CALL_GUIDANCE_STOP);
    assert_not_called(CALL_FMS_STOP);
    assert_not_called(CALL_DSHOT_CLOSE);
    assert_not_called(CALL_DATA_DEINIT);
    assert(runtime_service() == STATUS_OK);
}

static void test_algorithm_stop_failure_blocks_following_modules(void)
{
    reset_state();
    guidance_failures = 1u;
    assert(runtime_stop() == STATUS_NOT_READY);
    assert(count_call(CALL_GUIDANCE_STOP) == 1u);
    assert_not_called(CALL_FMS_STOP);
    assert_not_called(CALL_CONTROLLER_STOP);
    assert_not_called(CALL_ESTIMATOR_STOP);
    assert_not_called(CALL_DSHOT_CLOSE);
    assert_not_called(CALL_DATA_DEINIT);
    assert(runtime_service() == STATUS_OK);
}

static void test_fms_stop_failure_blocks_controller_and_later_owners(void)
{
    reset_state();
    fms_failures = 1u;
    assert(runtime_stop() == STATUS_NOT_READY);
    assert(count_call(CALL_GUIDANCE_STOP) == 1u);
    assert(count_call(CALL_FMS_STOP) == 1u);
    assert_not_called(CALL_CONTROLLER_STOP);
    assert_not_called(CALL_ESTIMATOR_STOP);
    assert_not_called(CALL_DSHOT_CLOSE);
    assert(runtime_service() == STATUS_OK);
    assert(count_call(CALL_FMS_STOP) == 2u);
}

static void test_controller_stop_failure_blocks_estimator_and_later_owners(void)
{
    reset_state();
    controller_failures = 1u;
    assert(runtime_stop() == STATUS_NOT_READY);
    assert(count_call(CALL_GUIDANCE_STOP) == 1u);
    assert(count_call(CALL_FMS_STOP) == 1u);
    assert(count_call(CALL_CONTROLLER_STOP) == 1u);
    assert_not_called(CALL_ESTIMATOR_STOP);
    assert_not_called(CALL_DSHOT_CLOSE);
    assert(runtime_service() == STATUS_OK);
    assert(count_call(CALL_CONTROLLER_STOP) == 2u);
}

static void test_estimator_stop_failure_blocks_output_release(void)
{
    reset_state();
    estimator_failures = 1u;
    assert(runtime_stop() == STATUS_NOT_READY);
    assert(count_call(CALL_GUIDANCE_STOP) == 1u);
    assert(count_call(CALL_FMS_STOP) == 1u);
    assert(count_call(CALL_CONTROLLER_STOP) == 1u);
    assert(count_call(CALL_ESTIMATOR_STOP) == 1u);
    assert_not_called(CALL_DSHOT_CLOSE);
    assert_not_called(CALL_DATA_DEINIT);
    assert(runtime_service() == STATUS_OK);
    assert(count_call(CALL_ESTIMATOR_STOP) == 2u);
}

static void test_multiple_release_failures_advance_one_owner_per_retry(void)
{
    reset_state();
    hil_close_failures = 1u;
    radio_failures = 1u;
    imu_stop_failures = 1u;
    guidance_failures = 1u;
    dshot_close_failures = 1u;
    data_deinit_failures = 1u;

    assert(runtime_stop() == STATUS_NOT_READY);
    assert(count_call(CALL_HIL_CLOSE) == 1u);
    assert_not_called(CALL_RADIO_RECLAIM);
    assert_not_called(CALL_IMU_STOP);

    assert(runtime_service() == STATUS_NOT_READY);
    assert(count_call(CALL_HIL_CLOSE) == 2u);
    assert(count_call(CALL_RADIO_RECLAIM) == 1u);
    assert_not_called(CALL_IMU_STOP);

    assert(runtime_service() == STATUS_NOT_READY);
    assert(count_call(CALL_HIL_CLOSE) == 3u);
    assert(count_call(CALL_RADIO_RECLAIM) == 2u);
    assert(count_call(CALL_IMU_STOP) == 1u);
    assert_not_called(CALL_GUIDANCE_STOP);

    assert(runtime_service() == STATUS_NOT_READY);
    assert(count_call(CALL_IMU_STOP) == 2u);
    assert(count_call(CALL_GUIDANCE_STOP) == 1u);
    assert_not_called(CALL_DSHOT_CLOSE);

    assert(runtime_service() == STATUS_NOT_READY);
    assert(count_call(CALL_GUIDANCE_STOP) == 2u);
    assert(count_call(CALL_FMS_STOP) == 1u);
    assert(count_call(CALL_CONTROLLER_STOP) == 1u);
    assert(count_call(CALL_ESTIMATOR_STOP) == 1u);
    assert(count_call(CALL_DSHOT_CLOSE) == 1u);
    assert_not_called(CALL_DATA_DEINIT);

    assert(runtime_service() == STATUS_NOT_READY);
    assert(count_call(CALL_DSHOT_CLOSE) == 2u);
    assert(count_call(CALL_DATA_DEINIT) == 1u);

    assert(runtime_service() == STATUS_OK);
    assert(count_call(CALL_DATA_DEINIT) == 2u);
    assert(!runtime_shutdown_pending());
}

static void test_start_is_rejected_until_deferred_shutdown_finishes(void)
{
    reset_state();
    hil_close_failures = 1u;
    assert(runtime_stop() == STATUS_NOT_READY);
    assert(runtime_shutdown_pending());

    /* A new Runtime generation cannot acquire any resource while the old
     * generation still owns a UART/device/IPC after a failed Close. */
    assert(runtime_prepare_start() == -RT_EBUSY);
    assert(runtime_shutdown_pending());
    assert(runtime_service() == STATUS_OK);
    assert(!runtime_shutdown_pending());

    assert(runtime_prepare_start() == RT_EOK);
    runtime_cancel_start();
    assert(runtime_prepare_start() == RT_EOK);
    runtime_cancel_start();
}

static void test_stop_during_initialization_publishes_cancel_only(void)
{
    reset_state_to_stopped();
    assert(runtime_prepare_start() == RT_EOK);
    assert(!runtime_start_cancelled());

    /* runtime_stop() must not tear down partially initialized modules from
     * another execution context. The Start owner performs the rollback. */
    assert(runtime_stop() == STATUS_NOT_READY);
    assert(runtime_start_cancelled());
    assert(!runtime_shutdown_pending());
    assert(call_count == 0u);

    runtime_cancel_start();
    assert(runtime_start_cancelled()); /* STOPPED is not an active Start transaction. */
    assert(runtime_prepare_start() == RT_EOK);
    assert(!runtime_start_cancelled());
    runtime_cancel_start();
}

static void test_repeated_stop_retries_deferred_shutdown(void)
{
    reset_state();
    hil_close_failures = 1u;

    assert(runtime_stop() == STATUS_NOT_READY);
    assert(runtime_shutdown_pending());
    assert(count_call(CALL_HIL_CLOSE) == 1u);

    assert(runtime_stop() == STATUS_OK);
    assert(!runtime_shutdown_pending());
    assert(count_call(CALL_HIL_CLOSE) == 2u);
    assert(count_call(CALL_TASK_STOP) == 2u);
}

static void test_runtime_service_does_not_teardown_initializing_runtime(void)
{
    reset_state_to_stopped();
    assert(runtime_prepare_start() == RT_EOK);
    assert(runtime_stop() == STATUS_NOT_READY);
    assert(!runtime_shutdown_pending());

    /* Service is a STOPPING retry owner, not a second START rollback owner. */
    assert(runtime_service() == STATUS_OK);
    assert(call_count == 0u);
    runtime_cancel_start();
}

static void test_runtime_service_only_releases_pending_resources(void)
{
    reset_state();
    assert(runtime_service() == STATUS_OK && runtime_running() && call_count == 0u);
    assert(runtime_stop() == STATUS_OK);
    const unsigned completed_calls = call_count;
    assert(runtime_service() == STATUS_OK && !runtime_running());
    assert(call_count == completed_calls);
}

static void test_runtime_service_reentry_is_serialized_with_shutdown(void)
{
    reset_state();
    reenter_service = 1u;

    assert(runtime_stop() == STATUS_OK);
    assert(nested_service_result == STATUS_NOT_READY);
    assert(count_call(CALL_TASK_STOP) == 1u);
    assert(!runtime_shutdown_pending());
}

static void test_reentrant_runtime_shutdown_is_serialized(void)
{
    reset_state();
    reenter_shutdown = 1u;
    assert(runtime_stop() == STATUS_OK);
    assert(nested_shutdown_result == STATUS_NOT_READY);
    assert(count_call(CALL_TASK_STOP) == 1u);
    assert(!runtime_shutdown_pending());
}

static void test_final_inhibit_failure_blocks_dshot_close_and_ipc_detach(void)
{
    reset_state();
    inhibit_fail_mask = 1u << 2;
    assert(runtime_stop() == STATUS_NOT_READY);
    assert(inhibit_calls == 3u);
    assert_not_called(CALL_DSHOT_CLOSE);
    assert_not_called(CALL_DATA_DEINIT);
    assert(runtime_service() == STATUS_OK);
}

static void test_dshot_close_failure_blocks_runtime_data_detach(void)
{
    reset_state();
    dshot_close_failures = 1u;
    assert(runtime_stop() == STATUS_NOT_READY);
    assert(count_call(CALL_DSHOT_CLOSE) == 1u);
    assert_not_called(CALL_DATA_DEINIT);
    assert(runtime_service() == STATUS_OK);
}

static void test_runtime_data_failure_retry_shutdown_and_restart(void)
{
    reset_state();
    data_deinit_failures = 1u;
    assert(runtime_stop() == STATUS_NOT_READY);
    assert(runtime_shutdown_pending());
    assert(count_call(CALL_DATA_DEINIT) == 1u);
    assert(runtime_service() == STATUS_OK);
    assert(!runtime_shutdown_pending());
    assert(count_call(CALL_DATA_DEINIT) == 2u);

    {
        const unsigned completed_calls = call_count;
        assert(runtime_stop() == STATUS_OK);
        assert(runtime_service() == STATUS_OK);
        assert(call_count == completed_calls);
    }

    assert(runtime_prepare_start() == RT_EOK);
    runtime_cancel_start();
    assert(!runtime_shutdown_pending());
    runtime_test_prepare_shutdown();
    assert(runtime_stop() == STATUS_OK);
    assert(!runtime_shutdown_pending());
}

static void test_runtime_stop_from_interrupt_is_rejected_without_teardown(void)
{
    reset_state();
    interrupt_nest = 1u;

    assert(runtime_stop() == STATUS_NOT_PERMITTED);
    assert(runtime_running());
    assert(!runtime_shutdown_pending());
    assert(call_count == 0u);

    interrupt_nest = 0u;
    assert(runtime_stop() == STATUS_OK);
    assert(!runtime_shutdown_pending());
}

static void test_runtime_shutdown_from_interrupt_is_rejected_without_teardown(void)
{
    reset_state_to_stopped();
    assert(runtime_prepare_start() == RT_EOK);
    runtime_request_stop();
    interrupt_nest = 1u;

    assert(runtime_rollback_start() == STATUS_NOT_PERMITTED);
    assert(!runtime_running());
    assert(!runtime_shutdown_pending());
    assert(call_count == 0u);

    interrupt_nest = 0u;
    assert(runtime_rollback_start() == STATUS_OK);
    assert(!runtime_shutdown_pending());
}

static void test_runtime_service_from_interrupt_does_not_retry_shutdown(void)
{
    unsigned calls_before;

    reset_state();
    hil_close_failures = 1u;
    assert(runtime_stop() == STATUS_NOT_READY);
    assert(runtime_shutdown_pending());
    calls_before = call_count;

    interrupt_nest = 1u;
    assert(runtime_service() == STATUS_NOT_PERMITTED);
    assert(runtime_shutdown_pending());
    assert(call_count == calls_before);

    interrupt_nest = 0u;
    assert(runtime_service() == STATUS_OK);
    assert(!runtime_shutdown_pending());
}

int main(void)
{
    test_runtime_stop_from_interrupt_is_rejected_without_teardown();
    test_runtime_shutdown_from_interrupt_is_rejected_without_teardown();
    test_runtime_service_from_interrupt_does_not_retry_shutdown();
    test_inhibit_failure_holds_all_downstream_owners();
    test_first_inhibit_failure_recovers_after_join();
    test_task_join_failure_blocks_peripheral_release();
    test_post_join_guard_stop_failure_blocks_later_owners();
    test_hil_uart_close_failure_blocks_later_owners();
    test_radio_reclaim_failure_blocks_later_owners();
    test_imu_stop_failure_blocks_later_owners();
    test_algorithm_stop_failure_blocks_following_modules();
    test_fms_stop_failure_blocks_controller_and_later_owners();
    test_controller_stop_failure_blocks_estimator_and_later_owners();
    test_estimator_stop_failure_blocks_output_release();
    test_multiple_release_failures_advance_one_owner_per_retry();
    test_start_is_rejected_until_deferred_shutdown_finishes();
    test_stop_during_initialization_publishes_cancel_only();
    test_repeated_stop_retries_deferred_shutdown();
    test_runtime_service_does_not_teardown_initializing_runtime();
    test_runtime_service_only_releases_pending_resources();
    test_runtime_service_reentry_is_serialized_with_shutdown();
    test_reentrant_runtime_shutdown_is_serialized();
    test_final_inhibit_failure_blocks_dshot_close_and_ipc_detach();
    test_dshot_close_failure_blocks_runtime_data_detach();
    test_runtime_data_failure_retry_shutdown_and_restart();
    reset_state();
    sd_release_failures = 1u;
    assert(runtime_stop() == STATUS_NOT_READY && runtime_shutdown_pending());
    assert(count_call(CALL_DATA_DEINIT) == 1u && count_call(CALL_SD_RELEASE) == 1u);
    const unsigned before = call_count;
    assert(runtime_prepare_start() == -RT_EBUSY);
    assert(runtime_service() == STATUS_OK && !runtime_shutdown_pending());
    assert(call_count == before + 1u && count_call(CALL_SD_RELEASE) == 2u);
    puts("Runtime Shutdown fault matrix tests: PASS");
    return 0;
}
