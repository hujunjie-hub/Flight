/* Supervisor task: heartbeat audit and IWDG service at 10 Hz.
 * Stops output and deliberately stops feeding the watchdog when an owner
 * misses its deadline; it never performs control work itself. */
#include <rtthread.h>
#include "task_config.h"
#include "runtime_internal.h"
#include "device_adapter/actuator_device.h"
#include "output_guard/actuator_guard.h"
#include "ports/watchdog.h"

#if defined(FLIGHT_M3_COST_PROBE)
volatile uint32_t supervisor_probe[4]; /* audits, feeds, first missed owner + 1, time in ms */
#endif

static void supervisor_fail_closed(Status cause, unsigned reason, uint64_t now)
{
    const Status guard = actuator_stop();
    const Status output = actuator_device_inhibit_checked();

    if (cause == STATUS_DEADLINE_MISSED)
        runtime_stats.deadline_misses++;
    runtime_stats.last_error = guard != STATUS_OK ? guard :
        (output != STATUS_OK ? output : cause);
    runtime_record_shutdown_fault(reason, now);
    runtime_request_stop();
}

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
        supervisor_fail_closed(STATUS_DEADLINE_MISSED, RUNTIME_SUPERVISOR_TASK_EXIT, runtime_now_us());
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
        if (now == 0u || now < last)
        {
            supervisor_fail_closed(STATUS_NOT_READY, RUNTIME_SUPERVISOR_CLOCK_FAILED, now);
            return;
        }
        if (now - last > 500000u)
        {
#if defined(FLIGHT_M3_COST_PROBE)
            supervisor_probe[2] = (uint32_t)owner + 1u;
            supervisor_probe[3] = (uint32_t)(now / 1000u);
#endif
            supervisor_fail_closed(STATUS_DEADLINE_MISSED, RUNTIME_SUPERVISOR_HEARTBEAT_BASE + owner, now);
            return;
        }
    }
    if (!watchdog_keepalive())
    {
        supervisor_fail_closed(STATUS_NOT_READY, RUNTIME_SUPERVISOR_WATCHDOG_FAILED, runtime_now_us());
        return;
    }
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
