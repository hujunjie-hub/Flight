/* Supervisor task: heartbeat audit and IWDG service at 10 Hz.
 * Stops output and deliberately stops feeding the watchdog when an owner
 * misses its deadline; it never performs control work itself. */
#include <rtthread.h>
#include "task_config.h"
#include "runtime_internal.h"
#include "device_adapter/actuator_device.h"
#include "output_guard/actuator_guard.h"
#include "drv_wdt.h"

#if defined(FLIGHT_M3_COST_PROBE)
volatile uint32_t supervisor_probe[4]; /* audits, feeds, first missed owner + 1, time in ms */
#endif

static void task_supervisor_step(void)
{
    if (!runtime_running())
    {
        return;
    }

    /* The actuator task handles this latch at 1 ms. This independent
     * supervisor path covers an actuator-task exit itself. Stop feeding IWDG
     * after fail-closed so the platform resets rather than running degraded. */
    if (task_manager_unexpected_exit())
    {
        const Status guard_status = actuator_stop();
        const Status inhibit_status = actuator_device_inhibit_checked();

        runtime_stats.deadline_misses++;
        runtime_stats.last_error = guard_status != STATUS_OK ? guard_status :
            (inhibit_status != STATUS_OK ? inhibit_status : STATUS_DEADLINE_MISSED);
        runtime_request_stop();
        runtime_data_record_event(SOURCE_PLATFORM, 0u, 6u, 3u, runtime_now_us());
        return;
    }
#if defined(FLIGHT_M3_COST_PROBE)
    ++supervisor_probe[0];
#endif
    for (RuntimeOwner owner = RUNTIME_OWNER_SENSOR; owner < RUNTIME_OWNER_COUNT; ++owner)
    {
        const uint64_t last = runtime_data_get_heartbeat(owner);
        /* An owner can preempt the supervisor and publish a new heartbeat. */
        const uint64_t now = runtime_now_us();
        if (now < last || now - last > 500000u)
        {
#ifdef FLIGHT_BENCH_DSHOT_STOP_WAVEFORM
            (void)actuator_device_inhibit_checked();
#else
            actuator_device_inhibit();
#endif
            runtime_stats.deadline_misses++;
            runtime_stats.last_error = STATUS_DEADLINE_MISSED;
            if (runtime_stats.deadline_misses == 1u)
            {
#if defined(FLIGHT_M3_COST_PROBE)
                supervisor_probe[2] = (uint32_t)owner + 1u;
                supervisor_probe[3] = (uint32_t)(now / 1000u);
#endif
                runtime_data_record_event(SOURCE_PLATFORM, 0, 6, 3, now);
            }
            return;
        }
    }
    watchdog_keepalive();
#if defined(FLIGHT_M3_COST_PROBE)
    ++supervisor_probe[1];
#endif
}

static uint8_t task_supervisor_stack[1024] __attribute__((aligned(8)));

static void task_supervisor_entry(void *parameter)
{
    (void)parameter;
    while (runtime_running()) {
        task_supervisor_step();
        rt_thread_mdelay(TASK_SUPERVISOR_PERIOD_MS);
    }
}

const TaskDescriptor task_supervisor = {
    "supervisor",
    task_supervisor_entry,
    task_supervisor_stack,
    sizeof(task_supervisor_stack),
    TASK_SUPERVISOR_PRIORITY,
};
