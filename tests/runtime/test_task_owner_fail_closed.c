#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "task_config.h"
#include "runtime_internal.h"
#include "messages/message_ids.h"

RuntimeData runtime_data;
RuntimeStats runtime_stats;

static unsigned unexpected_exit;
static unsigned running;
static unsigned guard_stop_calls;
static unsigned inhibit_calls;
static unsigned runtime_stop_calls;
static unsigned event_calls;
static unsigned event_reason;
static unsigned watchdog_calls;
static bool watchdog_ok;
static unsigned frame_boundary_calls;
static unsigned apply_calls;
static uint32_t applied_permit;
static uint32_t accepted_certificate;
static unsigned poll_calls;
static unsigned capability_calls;
static unsigned receipt_calls;
static unsigned delay_calls;
static uint64_t heartbeats[RUNTIME_OWNER_COUNT];
static uint64_t fake_now_us = 1000000u;

uint64_t runtime_now_us(void) { return fake_now_us; }
int runtime_running(void) { return (int)running; }
void runtime_request_stop(void) { ++runtime_stop_calls; running = 0u; }
int task_manager_unexpected_exit(void) { return (int)unexpected_exit; }
void runtime_data_mark_heartbeat(RuntimeOwner owner, uint64_t now)
{
    heartbeats[owner] = now;
}
uint64_t runtime_data_get_heartbeat(RuntimeOwner owner)
{
    return heartbeats[owner];
}
int runtime_data_lock(rt_int32_t wait) { (void)wait; return 1; }
void runtime_data_unlock(void) {}
void runtime_record_shutdown_fault(unsigned reason, uint64_t now)
{
    assert(guard_stop_calls == 1u && inhibit_calls == 1u && runtime_stop_calls == 0u);
    assert(now == fake_now_us);
    event_reason = reason;
    ++event_calls;
}
bool runtime_bench_inhibit_active(void) { return false; }

Status actuator_stop(void) { ++guard_stop_calls; return STATUS_OK; }
Status actuator_device_inhibit_checked(void) { ++inhibit_calls; return STATUS_OK; }
void actuator_device_inhibit(void) { ++inhibit_calls; }
Status actuator_guard_ground_stop(const GroundStopCertificate *certificate, uint64_t now_us)
{
    (void)now_us;
    accepted_certificate = certificate->placeholder;
    return STATUS_OK;
}
Status actuator_apply(const ActuatorDemand *demand, const ActuationPermit *permit,
                      ActuatorStatus *status)
{
    (void)demand;
    (void)status;
    applied_permit = permit->placeholder;
    ++apply_calls;
    return STATUS_OK;
}
Status actuator_guard_frame_boundary(uint64_t now_us)
{
    (void)now_us; ++frame_boundary_calls; return STATUS_OK;
}
Status actuator_poll(uint64_t now_us, ActuatorStatus *status)
{
    (void)now_us; (void)status; ++poll_calls; return STATUS_OK;
}
Status actuator_get_capability(ActuatorCapability *capability)
{
    (void)capability; ++capability_calls; return STATUS_OK;
}
Status actuator_get_commit_receipt(ActuatorCommitReceipt *receipt)
{
    (void)receipt; ++receipt_calls; return STATUS_OK;
}
bool watchdog_keepalive(void)
{
    ++watchdog_calls;
    return watchdog_ok;
}

rt_tick_t rt_tick_get(void) { return 0u; }
rt_tick_t rt_tick_from_millisecond(rt_int32_t milliseconds)
{
    return (rt_tick_t)milliseconds;
}

rt_err_t rt_thread_delay_until(rt_tick_t *tick, rt_tick_t inc_tick)
{
    (void)tick; (void)inc_tick;
    ++delay_calls;
    running = 0u;
    return RT_EOK;
}
rt_err_t rt_thread_mdelay(rt_int32_t milliseconds)
{
    (void)milliseconds;
    ++delay_calls;
    running = 0u;
    return RT_EOK;
}

static void reset_state(void)
{
    memset(&runtime_data, 0, sizeof(runtime_data));
    memset(&runtime_stats, 0, sizeof(runtime_stats));
    memset(heartbeats, 0, sizeof(heartbeats));
    unexpected_exit = 0u;
    running = 1u;
    guard_stop_calls = 0u;
    inhibit_calls = 0u;
    runtime_stop_calls = 0u;
    event_calls = 0u;
    event_reason = 0u;
    watchdog_calls = 0u;
    watchdog_ok = true;
    fake_now_us = 1000000u;
    frame_boundary_calls = 0u;
    apply_calls = 0u;
    applied_permit = 0u;
    accepted_certificate = 0u;
    poll_calls = 0u;
    capability_calls = 0u;
    receipt_calls = 0u;
    delay_calls = 0u;
}

static void test_actuator_owner_fails_closed_on_unexpected_exit(void)
{
    reset_state();
    unexpected_exit = 1u;

    task_actuator.entry(NULL);

    assert(guard_stop_calls == 1u);
    assert(inhibit_calls == 1u);
    assert(runtime_stop_calls == 1u);
    assert(event_calls == 1u && event_reason == RUNTIME_SUPERVISOR_TASK_EXIT);
    assert(runtime_stats.deadline_misses == 1u);
    assert(runtime_stats.last_error == STATUS_DEADLINE_MISSED);
    assert(frame_boundary_calls == 0u && apply_calls == 0u);
    assert(poll_calls == 0u && capability_calls == 0u && receipt_calls == 0u);
    assert(watchdog_calls == 0u);
}

static void test_supervisor_is_fallback_if_actuator_owner_exits(void)
{
    reset_state();
    unexpected_exit = 1u;

    task_supervisor.entry(NULL);

    assert(guard_stop_calls == 1u);
    assert(inhibit_calls == 1u);
    assert(runtime_stop_calls == 1u);
    assert(event_calls == 1u);
    assert(runtime_stats.deadline_misses == 1u);
    assert(runtime_stats.last_error == STATUS_DEADLINE_MISSED);
    assert(watchdog_calls == 0u);
}

static void test_actuator_owner_stops_before_consuming_work_without_clock(void)
{
    reset_state();
    fake_now_us = 0u;
    runtime_data.have_demand = 1u;
    heartbeats[RUNTIME_OWNER_ACTUATOR] = 999000u;

    task_actuator.entry(NULL);

    assert(guard_stop_calls == 1u && inhibit_calls == 1u && runtime_stop_calls == 1u);
    assert(event_calls == 1u && event_reason == RUNTIME_SUPERVISOR_CLOCK_FAILED);
    assert(runtime_stats.last_error == STATUS_NOT_READY && runtime_stats.deadline_misses == 0u);
    assert(runtime_data.have_demand && heartbeats[RUNTIME_OWNER_ACTUATOR] == 999000u);
    assert(frame_boundary_calls == 0u && apply_calls == 0u && poll_calls == 0u);
}

static void test_normal_operation_does_not_trip_unexpected_exit_path(void)
{
    reset_state();
    for (unsigned i = 0; i < RUNTIME_OWNER_COUNT; ++i)
        heartbeats[i] = fake_now_us;

    task_supervisor.entry(NULL);

    assert(guard_stop_calls == 0u);
    assert(inhibit_calls == 0u);
    assert(runtime_stop_calls == 0u);
    assert(event_calls == 0u);
    assert(watchdog_calls == 1u);
}

static void test_actuator_reads_current_permit_and_ground_stop(void)
{
    for (unsigned expired = 0u; expired <= 1u; ++expired)
    {
        reset_state();
        runtime_data.bundle_ready = 1u;
        runtime_data.have_demand = 1u;
        runtime_data.control_plan.permit.placeholder = 42u;
        runtime_data.ground_stop_certificate = (GroundStopCertificate){
            .header.message_type = MSG_GROUND_STOP_CERTIFICATE,
            .certificate_expires_at_us = expired ? fake_now_us : fake_now_us + 1u,
            .placeholder = 17u,
        };

        task_actuator.entry(NULL);

        assert(!runtime_data.have_demand);
        assert(apply_calls == expired);
        assert(applied_permit == (expired ? 42u : 0u));
        assert(accepted_certificate == (expired ? 0u : 17u));
    }
}

static void test_supervisor_stops_on_stale_owner_or_watchdog_failure(void)
{
    for (unsigned scenario = 0; scenario < 3u; ++scenario) {
        reset_state();
        for (unsigned i = 0; i < RUNTIME_OWNER_COUNT; ++i)
            heartbeats[i] = fake_now_us;
        unsigned expected_reason;
        if (scenario == 0u) {
            heartbeats[RUNTIME_OWNER_MPC] -= 500001u;
            runtime_stats.deadline_misses = 5u; /* Prior incidents do not suppress evidence. */
            expected_reason = RUNTIME_SUPERVISOR_HEARTBEAT_BASE + RUNTIME_OWNER_MPC;
        } else if (scenario == 1u) {
            fake_now_us = 0u;
            expected_reason = RUNTIME_SUPERVISOR_CLOCK_FAILED;
        } else {
            watchdog_ok = false;
            expected_reason = RUNTIME_SUPERVISOR_WATCHDOG_FAILED;
        }
        task_supervisor.entry(NULL);
        assert(guard_stop_calls == 1u && inhibit_calls == 1u && runtime_stop_calls == 1u);
        assert(event_calls == 1u);
        assert(event_reason == expected_reason);
        assert(watchdog_calls == (scenario == 2u ? 1u : 0u));
        task_supervisor.entry(NULL);
        assert(event_calls == 1u && watchdog_calls == (scenario == 2u ? 1u : 0u));
    }
}

int main(void)
{
    test_actuator_owner_fails_closed_on_unexpected_exit();
    test_supervisor_is_fallback_if_actuator_owner_exits();
    test_actuator_owner_stops_before_consuming_work_without_clock();
    test_normal_operation_does_not_trip_unexpected_exit_path();
    test_supervisor_stops_on_stale_owner_or_watchdog_failure();
    test_actuator_reads_current_permit_and_ground_stop();
    puts("task owner fail-closed tests: PASS");
    return 0;
}
