/* Native auxiliary acquisitions. HIL runs its own simulation input task. */
#include "task_config.h"
#if !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
#include "runtime_internal.h"
#include "sample_acquisition/sensor_input.h"
#include "bmp585.h"
#include "bmm350.h"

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
    const rt_tick_t timeout = rt_tick_from_millisecond(TASK_SLOW_SENSOR_POLL_MS);
    (void)parameter;
    while (runtime_running()) {
        sensor_baro_poll(runtime_now_us(), runtime_submit_measurement);
        bmp585_wait_data_ready(timeout);
    }
}

static void task_magnetometer_entry(void *parameter)
{
    const rt_tick_t timeout = rt_tick_from_millisecond(TASK_SLOW_SENSOR_POLL_MS);
    (void)parameter;
    while (runtime_running()) {
        sensor_mag_poll(runtime_now_us(), runtime_submit_measurement);
        bmm350_wait_data_ready(timeout);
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
