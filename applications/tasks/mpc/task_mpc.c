/* MPC follows each completed Mission publication. Its bounded wait also
 * keeps the heartbeat and deferred feedback handoff live. */
#include <rtthread.h>
#include "task_config.h"
#include "runtime_internal.h"
#include "control_interface.h"
#include "outer_loop/quad_x4/mpc_solver/nmpc.h"

static volatile uint64_t replay_resume_us;
/* Includes the input checks and publication around the 2 ms solver budget. */
#define MPC_REPLAY_RESERVATION_US (NMPC_DEADLINE_US + 500u)

void runtime_set_mpc_replay_window(uint64_t end_us)
{
    /* A Cortex-M7 can require two word stores for this deadline. */
    const rt_base_t level = rt_hw_interrupt_disable();
    replay_resume_us = end_us;
    rt_hw_interrupt_enable(level);
}

bool runtime_mpc_replay_window_active(uint64_t now_us)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    const uint64_t end_us = replay_resume_us;
    rt_hw_interrupt_enable(level);
    return now_us && end_us > now_us && end_us - now_us <= MPC_REPLAY_RESERVATION_US;
}

static ControlBundle worker_bundle;
static NmpcFeedback pending_feedback;
#if defined(FLIGHT_NMPC_LOAD_TEST)
void flight_bench_nmpc_tick(void);
#endif
#ifdef FLIGHT_BENCH_CPU_PROBE
void flight_bench_mpc_begin(void);
void flight_bench_mpc_end(bool missed);
#endif

static void task_mpc_step(uint32_t *last_plan_revision)
{
    int ready = 0;
    runtime_data_mark_heartbeat(RUNTIME_OWNER_MPC, runtime_now_us());
    if (runtime_data_lock(1))
    {
        ready = runtime_data.bundle_ready &&
                runtime_data.plan_revision != *last_plan_revision;
        if (ready)
        {
            *last_plan_revision = runtime_data.plan_revision;
            worker_bundle = runtime_data.bundle;
            /* The planning bundle owns policy and reference. The timestamped
             * plant state and actuator views are refreshed by faster owners. */
            worker_bundle.nav = runtime_data.nav;
            worker_bundle.actuator = runtime_data.actuator;
            worker_bundle.actuator_cap = runtime_data.actuator_cap;
            worker_bundle.receipt = runtime_data.receipt;
        }
        runtime_data_unlock();
    }
    mpc_note_worker(runtime_now_us(), ready);
    if (ready)
    {
        /* Large port aggregates stay off the 3 KiB MPC stack (spec 07 arena). */
        static ControllerInput input;
        static NmpcFeedback feedback;
        Status status;
        runtime_data_controller_input(&worker_bundle, &input, runtime_now_us());
        const bool reserve_replay = input.actuation_permit &&
            (input.actuation_permit->permit_flags & PERMIT_SCOPE_CONTROL_ACTIVE);
        if (reserve_replay)
            runtime_set_mpc_replay_window(input.evaluation_time_us + MPC_REPLAY_RESERVATION_US);
#ifdef FLIGHT_BENCH_CPU_PROBE
        flight_bench_mpc_begin();
#endif
        status = control_outer_update_with_feedback(&input, &feedback);
#ifdef FLIGHT_BENCH_CPU_PROBE
        flight_bench_mpc_end(status == STATUS_DEADLINE_MISSED);
#endif
        if (reserve_replay)
            runtime_set_mpc_replay_window(0u);
        if (feedback.job_sequence)
            pending_feedback = feedback;
        runtime_stats.mpc_updates++;
        if (status == STATUS_OK) {
            runtime_stats.mpc_solved++;
            runtime_stats.mpc_covered_us += (uint64_t)TASK_MPC_PERIOD_MS * 1000u;
        } else {
            runtime_stats.mpc_rejected++;
        }
    }
    if (pending_feedback.job_sequence && runtime_data_lock(0)) {
        runtime_data.nmpc_feedback = pending_feedback;
        pending_feedback.job_sequence = 0u;
        runtime_data_unlock();
    }
#if defined(FLIGHT_NMPC_LOAD_TEST)
    flight_bench_nmpc_tick();
#endif
}

static uint8_t task_mpc_stack[3072] __attribute__((aligned(8)));

static void task_mpc_entry(void *parameter)
{
    uint32_t last_plan_revision = 0u;
    pending_feedback.job_sequence = 0u;
    runtime_set_mpc_replay_window(0u);
    mpc_note_worker(runtime_now_us(), 2);
    (void)parameter;
    while (runtime_running()) {
        (void)rt_sem_take(&runtime_data.mpc_event,
                          rt_tick_from_millisecond(TASK_MPC_PERIOD_MS));
        if (runtime_running())
            task_mpc_step(&last_plan_revision);
    }
}

const TaskDescriptor task_mpc = {
    "mpc",
    task_mpc_entry,
    task_mpc_stack,
    sizeof(task_mpc_stack),
    TASK_MPC_PRIORITY,
};
