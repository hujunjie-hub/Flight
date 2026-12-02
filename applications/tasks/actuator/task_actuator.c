/* Actuation task: 1 ms output guard.
 * Applies a demand only after M7 re-validates the Permit at the frame
 * boundary; BENCH_INHIBIT keeps physical output disabled. */
#include <rtthread.h>
#include "task_config.h"
#include "runtime_internal.h"
#include "messages/message_ids.h"
#include "output_guard/actuator_guard.h"
#include "device_adapter/actuator_device.h"

#ifdef FLIGHT_BENCH_CLOSED_LOOP
/* Deadline-bounded status publication timeouts. */
volatile uint32_t flight_bench_actuator_publish_timeouts;
#endif

static void task_actuator_record_error(Status status)
{
    if (status != STATUS_OK && status != STATUS_NOT_READY &&
        status != STATUS_NOT_PERMITTED)
    {
        runtime_stats.last_error = status;
    }
}

static void task_actuator_step(void)
{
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

    /* This task owns these copies. The presence flags below are set only
     * after copying the current Runtime input. */
    static ActuatorDemand demand;
    static ActuationPermit permit;
    static GroundStopCertificate ground_stop;
    ActuatorStatus status = {0};
    ActuatorCapability capability = {0};
    ActuatorCommitReceipt receipt = {0};
    int have_demand = 0;
    int have_ground_stop = 0;
    const uint64_t now_us = runtime_now_us();

    runtime_data_mark_heartbeat(RUNTIME_OWNER_ACTUATOR, runtime_now_us());
    if (runtime_data_lock(0))
    {
        if (runtime_data.bundle_ready)
        {
            ground_stop = runtime_data.ground_stop_certificate;
            have_ground_stop =
                ground_stop.header.message_type == MSG_GROUND_STOP_CERTIFICATE &&
                ground_stop.certificate_expires_at_us > now_us;
        }
        if (runtime_data.have_demand)
        {
            demand = runtime_data.demand;
            permit = runtime_data.control_plan.permit;
            runtime_data.have_demand = 0u;
            have_demand = 1;
        }
        runtime_data_unlock();
    }
    /* The M4 certificate is a separate, post-revocation transaction. It
     * owns the actuator output while active; do not let a queued M6 demand race
     * the bounded ramp. Repeated copies are idempotent in the M7 guard. */
    if (have_ground_stop)
    {
        /* Only an accepted certificate owns output. A malformed, stale or
         * unauthorized candidate must not starve a valid M6 demand. Once the
         * guard accepts the certificate, its active/latched state rejects any
         * racing demand until the zero-target receipt is latched. */
        const Status stop_status =
            actuator_guard_ground_stop(&ground_stop, runtime_now_us());
        if (stop_status == STATUS_OK)
            have_demand = 0;
    }
    if (have_demand)
    {
        task_actuator_record_error(actuator_apply(&demand, &permit, &status));
    }

    /* The 1 ms owner wake drives the M7 frame gate; the guard enforces the
     * minimum 2.5 ms inter-frame interval. BENCH_INHIBIT never reaches a driver. */
#ifdef FLIGHT_BENCH_DSHOT_REAL_ADAPTER
    if (flight_bench_dshot_output_active())
#else
    if (!runtime_bench_inhibit_active())
#endif
    {
        task_actuator_record_error(actuator_guard_frame_boundary(runtime_now_us()));
    }

    /* Poll completes an asynchronous DMA frame before publishing receipt evidence. */
    task_actuator_record_error(actuator_poll(runtime_now_us(), &status));
#ifdef FLIGHT_BENCH_DSHOT_STOP_WAVEFORM
    actuator_device_bench_waveform_step();
#endif
    task_actuator_record_error(actuator_get_capability(&capability));
    task_actuator_record_error(actuator_get_commit_receipt(&receipt));
    /* Keep the frame gate and DMA poll ahead of the IPC wait. A single tick
     * lets the mutex owner inherit M7 priority so status and capability can
     * reach M6 before their existing 5 ms freshness limit. */
    if (runtime_data_lock(1))
    {
        runtime_data.actuator = status;
        runtime_data.actuator_cap = capability;
        runtime_data.receipt = receipt;
        runtime_data_unlock();
    }
#ifdef FLIGHT_BENCH_CLOSED_LOOP
    else
        ++flight_bench_actuator_publish_timeouts;
#endif
}

/* The bench closed-loop image runs the real guard receipt state machine at the
 * frame cadence; its measured high-water mark passed the 70% headroom rule, so
 * the acceptance image gets a larger stack. Product builds keep 2048 B. */
#ifdef FLIGHT_BENCH_CLOSED_LOOP
static uint8_t task_actuator_stack[2560] __attribute__((aligned(8)));
#else
static uint8_t task_actuator_stack[2048] __attribute__((aligned(8)));
#endif


static void task_actuator_entry(void *parameter)
{
    rt_tick_t last = rt_tick_get();
    const rt_tick_t period = rt_tick_from_millisecond(TASK_ACTUATOR_PERIOD_MS);
    (void)parameter;
    while (runtime_running()) {
        task_actuator_step();
        rt_thread_delay_until(&last, period);
    }
}

const TaskDescriptor task_actuator = {
    "actuator",
    task_actuator_entry,
    task_actuator_stack,
    sizeof(task_actuator_stack),
    TASK_ACTUATOR_PRIORITY,
};
