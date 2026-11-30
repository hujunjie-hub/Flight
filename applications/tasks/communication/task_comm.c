/* I/O polling tasks for telemetry and native GNSS.
 * Only drains transport and semantic queues; no control decision is made. */
#include <rtthread.h>
#include "task_comm.h"
#include "task_config.h"
#include "runtime_internal.h"
#include "sample_acquisition/sensor_input.h"
#include "telemetry_link/telemetry_link.h"
#if !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
#include "bmp585.h"
#include "bmm350.h"
#endif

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
        rt_thread_delay_until(&last, rt_tick_from_millisecond(TASK_COMMUNICATION_PERIOD_MS));
    }
}

const TaskDescriptor task_communication = {
    "telemetry",
    task_communication_entry,
    task_communication_stack,
    sizeof(task_communication_stack),
    TASK_COMMUNICATION_PRIORITY,
};

#if !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
#define SLOW_SENSOR_POLL_MS 2u

static void task_gnss_entry(void *parameter)
{
    rt_tick_t release = rt_tick_get();
    const rt_tick_t period = rt_tick_from_millisecond(TASK_GNSS_PERIOD_MS);
    (void)parameter;
    while (runtime_running()) {
        sensor_gnss_poll(runtime_now_us(), runtime_submit_measurement);
        rt_thread_delay_until(&release, period);
    }
}

static void task_barometer_entry(void *parameter)
{
    (void)parameter;
    while (runtime_running()) {
        sensor_baro_poll(runtime_now_us(), runtime_submit_measurement);
        bmp585_wait_data_ready(rt_tick_from_millisecond(SLOW_SENSOR_POLL_MS));
    }
}

static void task_magnetometer_entry(void *parameter)
{
    (void)parameter;
    while (runtime_running()) {
        sensor_mag_poll(runtime_now_us(), runtime_submit_measurement);
        bmm350_wait_data_ready(rt_tick_from_millisecond(SLOW_SENSOR_POLL_MS));
    }
}

static uint8_t barometer_stack[1536] __attribute__((aligned(8)));
static uint8_t magnetometer_stack[2048] __attribute__((aligned(8)));
static uint8_t task_gnss_stack[3072] __attribute__((aligned(8)));

const TaskDescriptor task_gnss = {
    "gnss", task_gnss_entry, task_gnss_stack,
    sizeof(task_gnss_stack), TASK_GNSS_PRIORITY,
};

const TaskDescriptor task_barometer = {
    "baro_poll", task_barometer_entry, barometer_stack,
    sizeof(barometer_stack), TASK_SLOW_SENSOR_PRIORITY,
};

const TaskDescriptor task_magnetometer = {
    "mag_poll", task_magnetometer_entry, magnetometer_stack,
    sizeof(magnetometer_stack), TASK_SLOW_SENSOR_PRIORITY,
};
#endif
