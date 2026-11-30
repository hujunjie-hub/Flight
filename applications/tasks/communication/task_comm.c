/* I/O polling task: 250 Hz telemetry and GNSS poll owner.
 * Only drains transport and semantic queues; no control decision is made. */
#include <rtthread.h>
#include "task_comm.h"
#include "task_config.h"
#include "runtime_internal.h"
#include "sample_acquisition/sensor_input.h"
#include "telemetry_link/telemetry_link.h"

static void task_communication_step(void)
{
    uint64_t now = runtime_now_us();
    runtime_data_mark_heartbeat(RUNTIME_OWNER_COMMUNICATION, now);
#ifndef FLIGHT_SIM_LINK
    /* A HIL build takes its GNSS measurements from the sim link. */
    sensor_gnss_poll(now, runtime_submit_measurement);
#endif
    comm_rc_poll();
    comm_radio_receive();
    comm_gcs_publish(now);
    comm_radio_transmit();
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
    (void)parameter;
    while (runtime_running()) {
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

static void task_barometer_entry(void *parameter)
{
    rt_tick_t last = rt_tick_get();
    (void)parameter;
    while (runtime_running()) {
        sensor_baro_poll(runtime_now_us(), runtime_submit_measurement);
        rt_thread_delay_until(&last, rt_tick_from_millisecond(SLOW_SENSOR_POLL_MS));
    }
}

static void task_magnetometer_entry(void *parameter)
{
    rt_tick_t last = rt_tick_get();
    (void)parameter;
    while (runtime_running()) {
        sensor_mag_poll(runtime_now_us(), runtime_submit_measurement);
        rt_thread_delay_until(&last, rt_tick_from_millisecond(SLOW_SENSOR_POLL_MS));
    }
}

static uint8_t barometer_stack[1536] __attribute__((aligned(8)));
static uint8_t magnetometer_stack[2048] __attribute__((aligned(8)));

const TaskDescriptor task_barometer = {
    "baro_poll", task_barometer_entry, barometer_stack,
    sizeof(barometer_stack), TASK_SLOW_SENSOR_PRIORITY,
};

const TaskDescriptor task_magnetometer = {
    "mag_poll", task_magnetometer_entry, magnetometer_stack,
    sizeof(magnetometer_stack), TASK_SLOW_SENSOR_PRIORITY,
};
#endif
