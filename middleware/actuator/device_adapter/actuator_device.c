#include "device_adapter/actuator_device.h"
#include "dshot.h"
#include "dshot_packet.h"
#include "ports/port_api.h"
#include <rtdevice.h>

#ifdef FLIGHT_BENCH_ACTUATOR_DRYRUN
/*
 * Bench acceptance dry-run adapter (FLIGHT_BENCH_CLOSED_LOOP images only).
 *
 * The real DShot transport is not opened and no packet is ever written, so the
 * motors cannot be driven by this image. The adapter still implements the
 * asynchronous frame contract the M7 guard expects: commit() accepts a
 * validated four-channel command and completes the frame immediately, and
 * poll_apply() reports the completion timestamp. That keeps the guard's
 * permit/demand/frame/commit/receipt state machine running for real while the
 * physical output path is compiled out of reach.
 */
#define ACTUATOR_DRYRUN_MAX_THROTTLE 2047u

/* Acceptance probe: proves the M7 guard reached the device commit path and how
 * many frames the dry-run adapter completed. [0] commits accepted, [1] apply
 * polls completed, [2] out-of-range rejects, [3] last command channel 0. */
volatile uint32_t flight_bench_dryrun_probe[4];

static uint8_t dryrun_apply_pending;

Status actuator_device_start(void)
{
    /* No "dshot" device is required: this image has no motor output path. */
    dryrun_apply_pending = 0u;
    return actuator_device_faults() == 0u ? STATUS_OK : STATUS_NOT_READY;
}

Status actuator_device_close(void)
{
    dryrun_apply_pending = 0u;
    return STATUS_OK;
}

Status actuator_device_inhibit_checked(void)
{
    return STATUS_OK;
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
    unsigned channel;

    if (commands == NULL || actual_apply_us == NULL || dryrun_apply_pending != 0u)
        return STATUS_NOT_READY;
    for (channel = 0u; channel < 4u; ++channel)
    {
        /* The guard's thrust-to-code map only produces 48..2047; anything else
         * is a programming error, never a silent zero-throttle frame. */
        if (commands[channel] > ACTUATOR_DRYRUN_MAX_THROTTLE)
        {
            ++flight_bench_dryrun_probe[2];
            return STATUS_OUT_OF_RANGE;
        }
    }
    dryrun_apply_pending = 1u;
    ++flight_bench_dryrun_probe[0];
    flight_bench_dryrun_probe[3] = commands[0];
    /* Deterministic completion: the "frame" is already applied. */
    return clock_now_us(actual_apply_us);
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
static uint32_t pending_frame_count;
static uint32_t pending_fault_count;
static uint8_t pending_apply;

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
        /* Keep ownership of the opened device so shutdown can retry STOP/CLOSE.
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
    if (rt_device_close(dshot) != RT_EOK)
    {
        return STATUS_NOT_READY;
    }

    dshot = NULL;
    pending_apply = 0u;
    return STATUS_OK;
}

Status actuator_device_inhibit_checked(void)
{
    if (!dshot)
    {
        return STATUS_OK;
    }
    return rt_device_control(dshot, DSHOT_CTRL_STOP, NULL) == RT_EOK
        ? STATUS_OK : STATUS_NOT_READY;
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
    pending_frame_count = submitted.frames;
    pending_fault_count = submitted.faults;
    pending_apply = 1u;
    *actual_apply_us = 0u;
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
    if (stats.completed_frames < pending_frame_count) {
        if (!stats.active && !stats.pending) {
            pending_apply = 0u;
            return STATUS_DEADLINE_MISSED;
        }
        return STATUS_NOT_READY;
    }
    pending_apply = 0u;
    /* Timestamp after the ISR has stopped the waveform: conservative apply upper bound. */
    return clock_now_us(actual_apply_us);
}

#endif /* FLIGHT_BENCH_ACTUATOR_DRYRUN */
