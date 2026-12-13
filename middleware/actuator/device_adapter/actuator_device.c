#include "device_adapter/actuator_device.h"
#include "dshot.h"
#include "dshot_packet.h"
#include "output_guard/actuator_guard.h"
#include "ports/port_api.h"
#include <rtdevice.h>
#include <stdbool.h>

static bool valid_output_commands(const uint16_t commands[4])
{
    for (unsigned channel = 0; channel < 4u; ++channel)
    {
        const uint16_t code = commands[channel];
        if (code != ACTUATOR_DSHOT_STOP &&
            (code < ACTUATOR_DSHOT_MIN_THROTTLE || code > ACTUATOR_DSHOT_MAX_THROTTLE))
            return false;
    }
    return true;
}

#if defined(FLIGHT_BENCH_DSHOT_REAL_ADAPTER) && (!defined(FLIGHT_BENCH_CLOSED_LOOP) || !defined(SOC_STM32H723ZG) || defined(FLIGHT_SIM_LINK))
#error DShot real-adapter bench requires the native H723 acceptance image
#endif

#ifdef FLIGHT_BENCH_DSHOT_STOP_WAVEFORM
#if !defined(FLIGHT_BENCH_ACTUATOR_DRYRUN) || !defined(SOC_STM32H723ZG) || defined(FLIGHT_SIM_LINK)
#error DShot stop-waveform bench requires the native H723 dry-run image
#endif
#include "time_base/timer_capture.h"
#endif

#ifdef FLIGHT_BENCH_ACTUATOR_DRYRUN
/*
 * M7 exercises its normal permit and receipt contract. The dry-run methods
 * below never forward a controller command to the physical device.
 */

/* Acceptance probe: proves the M7 guard reached the device commit path and how
 * many frames the dry-run adapter completed. [0] commits accepted, [1] apply
 * polls completed, [2] out-of-range rejects, [3] last command channel 0. */
volatile uint32_t flight_bench_dryrun_probe[4];

static uint8_t dryrun_apply_pending;

#ifdef FLIGHT_BENCH_DSHOT_STOP_WAVEFORM
/* Independent 400 Hz transport coverage. Command 0 keeps the motor stopped.
 * Setting the telemetry bit exercises both pulse widths and the packet CRC. */
volatile struct
{
    uint32_t tick_hz;
    uint32_t queued;
    uint32_t missed_slots;
    uint32_t submit_errors;
    uint32_t transport_errors;
} flight_bench_dshot_probe;

static rt_device_t waveform_device;
static rt_device_t waveform_timebase;
static bool waveform_enabled;
static uint32_t waveform_period;
static uint32_t waveform_compare_margin;
static uint64_t waveform_last_start;

static Status waveform_start(void)
{
    rt_device_t device = rt_device_find(DSHOT_DEVICE_NAME);
    rt_device_t timebase = rt_device_find(TIMEBASE_DEVICE_NAME);
    uint32_t tick_hz;

    if (waveform_device || !device || !timebase ||
        rt_device_control(timebase, TIMEBASE_CTRL_GET_TICK_HZ, &tick_hz) != RT_EOK ||
        tick_hz < 20000u || rt_device_open(device, RT_DEVICE_OFLAG_WRONLY) != RT_EOK)
        return STATUS_NOT_READY;

    waveform_device = device;
    waveform_timebase = timebase;
    waveform_period = (tick_hz + 399u) / 400u;
    waveform_compare_margin = tick_hz / 20000u;
    waveform_last_start = 0u;
    flight_bench_dshot_probe.tick_hz = tick_hz;
    waveform_enabled = true;
    return STATUS_OK;
}

void actuator_device_bench_waveform_step(void)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    struct dshot_stats stats;
    struct timebase_instant instant;

    if (waveform_enabled) {
        if (rt_device_control(waveform_device, DSHOT_CTRL_GET_STATS, &stats) != RT_EOK ||
            !stats.ready || stats.faults ||
            rt_device_read(waveform_timebase, 0, &instant, sizeof(instant)) !=
                (rt_ssize_t)sizeof(instant)) {
            ++flight_bench_dshot_probe.transport_errors;
            (void)actuator_device_inhibit_checked();
        } else if (!stats.active && !stats.pending) {
            const uint16_t stop_packet = dshot_encode_packet(0u, 1u);
            const uint64_t earliest = instant.ticks + waveform_compare_margin;
            uint64_t start = waveform_last_start ? waveform_last_start + waveform_period
                                                : instant.ticks + waveform_period;

            /* After an overdue wake, advance to the next phase on the same grid. */
            if (start < earliest) {
                const uint32_t missed = (uint32_t)((earliest - start + waveform_period - 1u) /
                                                   waveform_period);
                start += (uint64_t)missed * waveform_period;
                flight_bench_dshot_probe.missed_slots += missed;
            }
            struct dshot_schedule schedule = {
                {stop_packet, stop_packet, stop_packet, stop_packet},
                start, start + waveform_compare_margin,
            };
            waveform_last_start = start;
            if (rt_device_control(waveform_device, DSHOT_CTRL_SCHEDULE, &schedule) == RT_EOK)
                ++flight_bench_dshot_probe.queued;
            else
                ++flight_bench_dshot_probe.submit_errors;
        }
    }
    rt_hw_interrupt_enable(level);
}
#endif

Status actuator_device_start(void)
{
    dryrun_apply_pending = 0u;
#ifdef FLIGHT_BENCH_DSHOT_STOP_WAVEFORM
    return waveform_start();
#else
    return STATUS_OK;
#endif
}

Status actuator_device_close(void)
{
    dryrun_apply_pending = 0u;
#ifdef FLIGHT_BENCH_DSHOT_STOP_WAVEFORM
    if (waveform_device) {
        if (actuator_device_inhibit_checked() != STATUS_OK)
            return STATUS_NOT_READY;
        rt_device_t device = waveform_device;
        waveform_device = NULL;
        waveform_timebase = NULL;
        const rt_err_t result = rt_device_close(device);
        if (result != RT_EOK && result != -RT_ENOSYS)
            return STATUS_NOT_READY;
    }
#endif
    return STATUS_OK;
}

Status actuator_device_inhibit_checked(void)
{
#ifdef FLIGHT_BENCH_DSHOT_STOP_WAVEFORM
    const rt_base_t level = rt_hw_interrupt_disable();
    waveform_enabled = false;
    const rt_err_t result = waveform_device ? rt_device_control(waveform_device, DSHOT_CTRL_STOP, NULL)
                                           : RT_EOK;
    rt_hw_interrupt_enable(level);
    return result == RT_EOK ? STATUS_OK : STATUS_NOT_READY;
#else
    return STATUS_OK;
#endif
}

void actuator_device_inhibit(void)
{
    /* The dry-run adapter has no waveform to stop; drop any staged completion
     * so a later poll cannot resurrect a frame that was inhibited away. */
    dryrun_apply_pending = 0u;
}

uint32_t actuator_device_faults(void)
{
    return 0u;
}

Status actuator_device_commit(const uint16_t commands[4], uint64_t *actual_apply_us)
{
    if (commands == NULL || actual_apply_us == NULL || dryrun_apply_pending != 0u)
        return STATUS_NOT_READY;
    if (!valid_output_commands(commands)) {
        ++flight_bench_dryrun_probe[2];
        return STATUS_OUT_OF_RANGE;
    }
    ClockInstant clock;
    const Status status = clock_read_fast(&clock);
    if (status != STATUS_OK)
        return status;
    dryrun_apply_pending = 1u;
    ++flight_bench_dryrun_probe[0];
    flight_bench_dryrun_probe[3] = commands[0];
    /* Deterministic completion: the "frame" is already applied. */
    *actual_apply_us = clock.monotonic_us;
    return STATUS_OK;
}

Status actuator_device_poll_apply(uint64_t *actual_apply_us)
{
    if (actual_apply_us == NULL || dryrun_apply_pending == 0u)
        return STATUS_NOT_READY;
    dryrun_apply_pending = 0u;
    ++flight_bench_dryrun_probe[1];
    return clock_now_us(actual_apply_us);
}

#else /* !FLIGHT_BENCH_ACTUATOR_DRYRUN */

static rt_device_t dshot;
static uint32_t pending_completion_count;
static uint32_t pending_fault_count;
static uint8_t pending_apply;

#ifdef FLIGHT_BENCH_DSHOT_REAL_ADAPTER
/* Submissions, completed polls, min/max code, maximum poll lag, cancellations. */
volatile uint32_t flight_bench_dshot_adapter[6] = {0u, 0u, UINT16_MAX, 0u, 0u, 0u};
static uint64_t bench_submit_us;
#endif

Status actuator_device_start(void)
{
    rt_device_t device = rt_device_find(DSHOT_DEVICE_NAME);
    if (dshot || !device || rt_device_open(device, RT_DEVICE_OFLAG_WRONLY) != RT_EOK)
    {
        return STATUS_NOT_READY;
    }
    dshot = device;
    if (actuator_device_inhibit_checked() != STATUS_OK ||
        actuator_device_faults() == UINT32_MAX)
    {
        /* Keep ownership of the opened device so shutdown can retry STOP.
         * A missing stats snapshot must not be interpreted as zero driver faults. */
        return STATUS_NOT_READY;
    }
    return STATUS_OK;
}

Status actuator_device_close(void)
{
    if (!dshot)
    {
        pending_apply = 0u;
        return STATUS_OK;
    }

    if (actuator_device_inhibit_checked() != STATUS_OK)
    {
        return STATUS_NOT_READY;
    }
    /* STOP has been confirmed. The final close consumes the reference even
     * when the RT-Thread driver reports a close error. */
    rt_device_t device = dshot;
    dshot = NULL;
    pending_apply = 0u;
    const rt_err_t result = rt_device_close(device);
    return result == RT_EOK || result == -RT_ENOSYS ? STATUS_OK : STATUS_NOT_READY;
}

Status actuator_device_inhibit_checked(void)
{
    if (!dshot)
    {
        return STATUS_OK;
    }
    const rt_base_t level = rt_hw_interrupt_disable();
    const rt_err_t result = rt_device_control(dshot, DSHOT_CTRL_STOP, NULL);
    if (result == RT_EOK) {
#ifdef FLIGHT_BENCH_DSHOT_REAL_ADAPTER
        flight_bench_dshot_adapter[5] += pending_apply != 0u;
#endif
        pending_apply = 0u;
    }
    rt_hw_interrupt_enable(level);
    return result == RT_EOK ? STATUS_OK : STATUS_NOT_READY;
}

void actuator_device_inhibit(void)
{
    (void)actuator_device_inhibit_checked();
}

uint32_t actuator_device_faults(void)
{
    struct dshot_stats stats;
    return dshot && rt_device_control(dshot, DSHOT_CTRL_GET_STATS, &stats) == RT_EOK ?
           stats.faults : UINT32_MAX;
}

Status actuator_device_commit(const uint16_t commands[4], uint64_t *actual_apply_us)
{
    uint16_t packets[4];
    struct dshot_stats before, submitted;
    if (!dshot || !commands || !actual_apply_us || pending_apply)
        return STATUS_NOT_READY;
    if (!valid_output_commands(commands))
        return STATUS_OUT_OF_RANGE;
#ifdef FLIGHT_BENCH_DSHOT_REAL_ADAPTER
    if (!flight_bench_dshot_output_active())
        return STATUS_NOT_PERMITTED;
#endif
    if (rt_device_control(dshot, DSHOT_CTRL_GET_STATS, &before) != RT_EOK)
        return STATUS_NOT_READY;
    for (unsigned channel = 0; channel < 4; ++channel)
        packets[channel] = dshot_encode_packet(commands[channel], 0u);
    if (rt_device_write(dshot, 0, packets, sizeof(packets)) != (rt_ssize_t)sizeof(packets))
        return STATUS_NOT_READY;
    if (rt_device_control(dshot, DSHOT_CTRL_GET_STATS, &submitted) != RT_EOK ||
        submitted.frames != before.frames + 1u || submitted.faults != before.faults)
        return STATUS_NOT_READY;

    /* rt_device_write only starts DMA. The M7 guard must wait for the frame-complete ISR. */
    /* Launch and completion counters diverge when permit revocation cancels
     * a waveform. Wait for this submission's next hardware completion. */
    pending_completion_count = before.completed_frames + 1u;
    pending_fault_count = submitted.faults;
    pending_apply = 1u;
    *actual_apply_us = 0u;
#ifdef FLIGHT_BENCH_DSHOT_REAL_ADAPTER
    ++flight_bench_dshot_adapter[0];
    for (unsigned channel = 0u; channel < 4u; ++channel) {
        if (commands[channel] < flight_bench_dshot_adapter[2])
            flight_bench_dshot_adapter[2] = commands[channel];
        if (commands[channel] > flight_bench_dshot_adapter[3])
            flight_bench_dshot_adapter[3] = commands[channel];
    }
    ClockInstant clock;
    bench_submit_us = clock_read_fast(&clock) == STATUS_OK ? clock.monotonic_us : 0u;
#endif
    return STATUS_OK;
}

Status actuator_device_poll_apply(uint64_t *actual_apply_us)
{
    struct dshot_stats stats;
    if (!dshot || !actual_apply_us || !pending_apply)
        return STATUS_NOT_READY;
    if (rt_device_control(dshot, DSHOT_CTRL_GET_STATS, &stats) != RT_EOK) {
        pending_apply = 0u;
        return STATUS_DEADLINE_MISSED;
    }
    if (stats.faults != pending_fault_count) {
        pending_apply = 0u;
        return STATUS_NOT_READY; /* M7 fault_count observes and latches the driver fault. */
    }
    if (stats.completed_frames != pending_completion_count) {
        if (!stats.active && !stats.pending) {
            pending_apply = 0u;
            return STATUS_DEADLINE_MISSED;
        }
        return STATUS_NOT_READY;
    }
    pending_apply = 0u;
    /* Timestamp after the ISR has stopped the waveform: conservative apply upper bound. */
    const Status status = clock_now_us(actual_apply_us);
#ifdef FLIGHT_BENCH_DSHOT_REAL_ADAPTER
    if (status == STATUS_OK) {
        ++flight_bench_dshot_adapter[1];
        const uint32_t lag = (uint32_t)(*actual_apply_us - bench_submit_us);
        if (lag > flight_bench_dshot_adapter[4])
            flight_bench_dshot_adapter[4] = lag;
    }
#endif
    return status;
}

#endif /* FLIGHT_BENCH_ACTUATOR_DRYRUN */
