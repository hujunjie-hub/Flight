/*
 * H723-only Runtime lifecycle validation.
 *
 * Enabled only by FLIGHT_RUNTIME_TARGET_VALIDATION. The test requires inhibited
 * outputs and must only be used with propellers disconnected.
 */
#include <stdlib.h>
#include <rtthread.h>
#include <stm32h723xx.h>
#include "runtime.h"
#include "runtime_internal.h"

#if defined(FLIGHT_NOR_LOG_ENABLE) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_BENCH_CLOSED_LOOP)
#include "calibration/sensor_calibration_service.h"
#include "fms_interface.h"

/* Test-only SWD entry for measuring and saving the actual connected gyro
 * when UART1 is not routed to the host. Outputs must remain inhibited. */
static volatile struct {
    uint32_t request;
    uint32_t started;
    uint32_t state;
    uint32_t samples;
} flight_calibration_debug;

void flight_calibration_debug_service(void)
{
    if (flight_calibration_debug.request == 0x4759524fu) {
        flight_calibration_debug.request = 0u;
        FmsStateSnapshot fms;
        PreArmCheckResult prearm;
        char error[64];
        const uint64_t now = runtime_now_us();
        flight_calibration_debug.started = runtime_bench_inhibit_active() &&
            runtime_get_fms(&fms, &prearm) == STATUS_OK &&
            runtime_data_header_is_current(&fms.header, now) &&
            fms.arm_state == ARM_STATE_DISARMED &&
            sensor_calibration_start(SENSOR_CAL_GYRO, now, error, sizeof(error)) ? 1u : 0u;
    }
    if (flight_calibration_debug.started) {
        SensorCalibrationStatus status;
        sensor_calibration_get_status(&status);
        flight_calibration_debug.state = status.state;
        flight_calibration_debug.samples = status.sample_count;
    }
}
#endif

#define TARGET_TEST_DEFAULT_CYCLES 8u
#define TARGET_TEST_MAX_CYCLES 32u
#define TARGET_TEST_SERVICE_RETRIES 500u

#ifdef FLIGHT_BENCH_CLOSED_LOOP
/* SWD access when the target has no console connection. The main thread
 * runs the test so every managed task can be stopped and joined. */
#define TARGET_TEST_SWD_REQUEST 0x4c494645u
static volatile struct {
    uint32_t request;
    int32_t result;
    uint32_t isr_passes;
    uint32_t cleanup_passes;
} flight_lifecycle_debug;
#endif

static volatile rt_uint8_t g_isr_test_done;
static volatile int g_isr_running_before;
static volatile int g_isr_running_after;
static volatile int g_isr_stop_status;
static volatile int g_isr_shutdown_status;
static volatile int g_isr_task_stop_status;
static volatile int g_isr_service_status;

static bool test_outputs_inhibited(void)
{
#if defined(FLIGHT_BENCH_CLOSED_LOOP) && defined(FLIGHT_BENCH_ACTUATOR_DRYRUN)
    /* This build substitutes the device adapter itself. The M7 simulation
     * policy exercises the guard without initializing a physical DShot path. */
    return runtime_running();
#else
    return runtime_bench_inhibit_active();
#endif
}

/*
 * The BSP uses IWDG for watchdog servicing and does not install a WWDG IRQ
 * handler. Pend the unused WWDG NVIC vector in software to enter a real
 * Cortex-M interrupt without depending on an external pin or peripheral event.
 */
void WWDG_IRQHandler(void)
{
    rt_interrupt_enter();

    g_isr_running_before = runtime_running();
    runtime_request_stop();
    g_isr_running_after = runtime_running();
    g_isr_stop_status = runtime_stop();
    g_isr_shutdown_status = runtime_rollback_start();
    g_isr_task_stop_status = task_manager_stop();
    g_isr_service_status = runtime_service();
    g_isr_test_done = 1u;

    rt_interrupt_leave();
}

static int run_isr_boundary_test(void)
{
    unsigned wait_ms;

    g_isr_test_done = 0u;
    g_isr_running_before = 0;
    g_isr_running_after = 1;
    g_isr_stop_status = STATUS_OK;
    g_isr_shutdown_status = STATUS_OK;
    g_isr_task_stop_status = STATUS_OK;
    g_isr_service_status = STATUS_NOT_READY;

    NVIC_ClearPendingIRQ(WWDG_IRQn);
    NVIC_SetPriority(WWDG_IRQn, 6u);
    NVIC_EnableIRQ(WWDG_IRQn);
    NVIC_SetPendingIRQ(WWDG_IRQn);

    for (wait_ms = 0u; wait_ms < 1000u && !g_isr_test_done; ++wait_ms)
    {
        rt_thread_mdelay(1);
    }

    NVIC_DisableIRQ(WWDG_IRQn);
    NVIC_ClearPendingIRQ(WWDG_IRQn);

    if (!g_isr_test_done ||
        g_isr_running_before != 1 ||
        g_isr_running_after != 0 ||
        g_isr_stop_status != STATUS_NOT_PERMITTED ||
        g_isr_shutdown_status != STATUS_NOT_PERMITTED ||
        g_isr_task_stop_status != STATUS_NOT_PERMITTED ||
        g_isr_service_status != STATUS_NOT_PERMITTED)
    {
        rt_kprintf("[flight-test] ISR boundary FAIL: done=%u running=%d->%d stop=%d shutdown=%d task_stop=%d service=%d\n",
                   (unsigned)g_isr_test_done,
                   g_isr_running_before, g_isr_running_after,
                   g_isr_stop_status, g_isr_shutdown_status,
                   g_isr_task_stop_status, g_isr_service_status);
        return -RT_ERROR;
    }

    rt_kprintf("[flight-test] ISR request/stop boundary PASS\n");
    return RT_EOK;
}

static int stop_and_verify_idle_cleanup(unsigned cycle)
{
    Status status;
    unsigned retry;
    rt_uint32_t total = 0u, idle = 0u, non_idle = 0u, expected = 0u;

    status = runtime_stop();
    if (status != STATUS_OK && status != STATUS_NOT_READY)
    {
        rt_kprintf("[flight-test] cycle %u Stop failed: %d\n", cycle, status);
        return -RT_ERROR;
    }

    for (retry = 0u; retry < TARGET_TEST_SERVICE_RETRIES &&
                     runtime_shutdown_pending(); ++retry)
    {
        status = runtime_service();
        if (status != STATUS_OK && status != STATUS_NOT_READY)
        {
            rt_kprintf("[flight-test] cycle %u Service failed: %d\n", cycle, status);
            return -RT_ERROR;
        }
        rt_thread_mdelay(10);
    }

    task_manager_target_validation_get(&total, &idle, &non_idle, &expected);
    if (runtime_shutdown_pending() || runtime_running() ||
        !task_manager_can_start() || total != expected ||
        idle != total || non_idle != 0u)
    {
        rt_kprintf("[flight-test] cycle %u cleanup FAIL: pending=%d running=%d can_start=%d callbacks=%u idle=%u non_idle=%u expected=%u\n",
                   cycle, runtime_shutdown_pending(), runtime_running(),
                   task_manager_can_start(), (unsigned)total, (unsigned)idle,
                   (unsigned)non_idle, (unsigned)expected);
        return -RT_ERROR;
    }

    rt_kprintf("[flight-test] cycle %u cleanup PASS: idle=%u/%u\n",
               cycle, (unsigned)idle, (unsigned)expected);
    return RT_EOK;
}

static int flight_lifecycle_test(int argc, char **argv)
{
    unsigned cycles = TARGET_TEST_DEFAULT_CYCLES;
    unsigned cycle;

    if (argc > 2)
    {
        rt_kprintf("usage: flight_lifecycle_test [cycles:1..32]\n");
        return -RT_EINVAL;
    }
    if (argc == 2)
    {
        char *end = RT_NULL;
        unsigned long parsed = strtoul(argv[1], &end, 10);
        if (end == argv[1] || *end != '\0' ||
            parsed == 0u || parsed > TARGET_TEST_MAX_CYCLES)
        {
            rt_kprintf("cycles must be between 1 and %u\n",
                       TARGET_TEST_MAX_CYCLES);
            return -RT_EINVAL;
        }
        cycles = (unsigned)parsed;
    }

    if (!test_outputs_inhibited())
    {
        rt_kprintf("[flight-test] REFUSED: Runtime must be running with inhibited outputs.\n");
        return -RT_ERROR;
    }

    rt_kprintf("[flight-test] starting %u real RT-Thread lifecycle cycles; propellers must be disconnected.\n",
               cycles);

    for (cycle = 0u; cycle < cycles; ++cycle)
    {
        if (cycle != 0u)
        {
            if (runtime_start() != RT_EOK)
            {
                rt_kprintf("[flight-test] cycle %u Start failed\n", cycle + 1u);
                return -RT_ERROR;
            }
            if (!test_outputs_inhibited())
            {
                rt_kprintf("[flight-test] cycle %u lost output inhibition\n", cycle + 1u);
                (void)runtime_stop();
                return -RT_ERROR;
            }
            rt_thread_mdelay(100);
        }

        if (task_manager_unexpected_exit())
        {
            rt_kprintf("[flight-test] cycle %u unexpected task exit before stop\n",
                       cycle + 1u);
            (void)runtime_stop();
            return -RT_ERROR;
        }

        task_manager_target_validation_reset();
        if (run_isr_boundary_test() != RT_EOK)
        {
            (void)stop_and_verify_idle_cleanup(cycle + 1u);
            return -RT_ERROR;
        }
#ifdef FLIGHT_BENCH_CLOSED_LOOP
        ++flight_lifecycle_debug.isr_passes;
#endif

        if (stop_and_verify_idle_cleanup(cycle + 1u) != RT_EOK)
        {
            return -RT_ERROR;
        }
#ifdef FLIGHT_BENCH_CLOSED_LOOP
        ++flight_lifecycle_debug.cleanup_passes;
#endif
    }

    if (runtime_start() != RT_EOK || !test_outputs_inhibited())
    {
        rt_kprintf("[flight-test] Runtime restore failed after validation\n");
        return -RT_ERROR;
    }

    rt_kprintf("[flight-test] PASS: %u cycles; ISR boundary and idle-thread TCB cleanup verified; Runtime restored to RUNNING.\n",
               cycles);
    return RT_EOK;
}
MSH_CMD_EXPORT_ALIAS(flight_lifecycle_test, flight_lifecycle_test,
                     "Test Runtime lifecycle, ISR boundary and idle cleanup with inhibited outputs");

#ifdef FLIGHT_BENCH_CLOSED_LOOP
void flight_lifecycle_debug_service(void)
{
    if (flight_lifecycle_debug.request != TARGET_TEST_SWD_REQUEST)
        return;

    flight_lifecycle_debug.request = 0u;
    flight_lifecycle_debug.result = 1; /* Running; the test returns zero or a negative code. */
    flight_lifecycle_debug.isr_passes = 0u;
    flight_lifecycle_debug.cleanup_passes = 0u;
    flight_lifecycle_debug.result = flight_lifecycle_test(1, RT_NULL);
}
#endif
