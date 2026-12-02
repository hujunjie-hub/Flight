/* Periodic service for the RC and ground-station transports. */
#include <rtthread.h>
#include "task_comm.h"
#include "task_config.h"
#include "runtime_internal.h"
#include "sample_acquisition/sensor_input.h"
#include "telemetry_link/telemetry_link.h"

#if defined(BSP_USING_FLIGHT_DRIVERS) && !defined(FLIGHT_HOST_TEST) && !defined(FLIGHT_HOST_SIL)
#include "fms_contract/fms_contract.h"
#include "led/pg7_led.h"
#define FLIGHT_HAS_PG7_LED 1

typedef struct {
    uint64_t last_poll_us;
    uint64_t valid_until_us;
    Pg7LedPattern pattern;
} FlightLedStatus;

static Pg7LedPattern status_led_pattern(uint8_t arm_state, uint8_t failsafe_level)
{
    if (failsafe_level >= FAILSAFE_ACTION_REQUIRED &&
        (arm_state == ARM_STATE_ARMED || arm_state == ARM_STATE_DISARMING))
        return PG7_LED_FAST_FLASH;
    if (arm_state == ARM_STATE_ARMED)
        return PG7_LED_DOUBLE_FLASH;
    if (arm_state == ARM_STATE_DISARMED)
        return PG7_LED_SLOW_FLASH;
    return PG7_LED_OFF;
}

static void poll_status_led(FlightLedStatus *led, uint64_t now_us)
{
    if (now_us >= led->last_poll_us && now_us - led->last_poll_us < 20000u)
        return;
    if (now_us < led->last_poll_us)
        led->valid_until_us = 0u;
    led->last_poll_us = now_us;

    /* Skip a contended read without stalling RC or telemetry. The cached
     * indication expires with its FMS snapshot. */
    if (runtime_data_lock(0)) {
        const ContractHeader header = runtime_data.fms.header;
        const uint8_t arm_state = runtime_data.fms.arm_state;
        const uint8_t failsafe_level = runtime_data.fms.failsafe_level;
        runtime_data_unlock();
        now_us = runtime_now_us();
        led->valid_until_us = runtime_data_header_is_current(&header, now_us)
            ? header.valid_until_us : 0u;
        led->pattern = status_led_pattern(arm_state, failsafe_level);
    }

    pg7_led_update(now_us < led->valid_until_us ? led->pattern : PG7_LED_OFF, now_us);
}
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

static void task_communication_step(uint64_t now)
{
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
#ifdef FLIGHT_HAS_PG7_LED
    FlightLedStatus led = {0};
    pg7_led_init();
#endif
    while (runtime_running()) {
#ifdef FLIGHT_M3_COST_PROBE
        const rt_tick_t start = rt_tick_get();
        const rt_tick_t gap = start - previous_start;
        previous_start = start;
        if (gap > flight_bench_communication_probe[6])
            flight_bench_communication_probe[6] = gap;
        record_communication_stage(0);
#endif
        const uint64_t now_us = runtime_now_us();
        task_communication_step(now_us);
#ifdef FLIGHT_HAS_PG7_LED
        poll_status_led(&led, now_us);
#endif
        rt_thread_delay_until(&last, period);
    }
#ifdef FLIGHT_HAS_PG7_LED
    pg7_led_update(PG7_LED_OFF, runtime_now_us());
#endif
}

const TaskDescriptor task_communication = {
    "telemetry",
    task_communication_entry,
    task_communication_stack,
    sizeof(task_communication_stack),
    TASK_COMMUNICATION_PRIORITY,
};
