/* Periodic service for the RC and ground-station transports. */
#include <rtthread.h>
#include "task_comm.h"
#include "task_config.h"
#include "runtime_internal.h"
#include "sample_acquisition/sensor_input.h"
#include "telemetry_link/telemetry_link.h"

#ifdef FLIGHT_M3_COST_PROBE
/* Loop starts, completed stages, most recent stage, maximum start gap. */
volatile uint32_t flight_bench_communication_probe[7];

static void record_communication_stage(unsigned stage)
{
    ++flight_bench_communication_probe[stage];
    flight_bench_communication_probe[5] = stage;
}
#endif

static void task_communication_step(void)
{
    uint64_t now = runtime_now_us();
    runtime_data_mark_heartbeat(RUNTIME_OWNER_COMMUNICATION, now);
#if defined(FLIGHT_HOST_TEST) && !defined(FLIGHT_SIM_LINK)
    /* Host compositions have no separate native device thread. */
    sensor_gnss_poll(now, runtime_submit_measurement);
#endif
    comm_rc_poll();
#ifdef FLIGHT_M3_COST_PROBE
    record_communication_stage(1);
#endif
    comm_radio_receive();
#ifdef FLIGHT_M3_COST_PROBE
    record_communication_stage(2);
#endif
    comm_gcs_publish(now);
#ifdef FLIGHT_M3_COST_PROBE
    record_communication_stage(3);
#endif
    comm_radio_transmit();
#ifdef FLIGHT_M3_COST_PROBE
    record_communication_stage(4);
#endif
}

static void link_status(void)
{
    sensor_gnss_print_diagnostics();
    comm_rc_print_diagnostics();
    telemetry_link_print_diagnostics();
}
MSH_CMD_EXPORT(link_status, Flight native GNSS and telemetry diagnostics);

static uint8_t task_communication_stack[3584] __attribute__((aligned(8)));

static void task_communication_entry(void *parameter)
{
    rt_tick_t last = rt_tick_get();
    const rt_tick_t period = rt_tick_from_millisecond(TASK_COMMUNICATION_PERIOD_MS);
#ifdef FLIGHT_M3_COST_PROBE
    rt_tick_t previous_start = last;
#endif
    (void)parameter;
    while (runtime_running()) {
#ifdef FLIGHT_M3_COST_PROBE
        const rt_tick_t start = rt_tick_get();
        const rt_tick_t gap = start - previous_start;
        previous_start = start;
        if (gap > flight_bench_communication_probe[6])
            flight_bench_communication_probe[6] = gap;
        record_communication_stage(0);
#endif
        task_communication_step();
        rt_thread_delay_until(&last, period);
    }
}

const TaskDescriptor task_communication = {
    "telemetry",
    task_communication_entry,
    task_communication_stack,
    sizeof(task_communication_stack),
    TASK_COMMUNICATION_PRIORITY,
};
