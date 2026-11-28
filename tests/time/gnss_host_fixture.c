#include "gnss_host_fixture.h"

#include "systime.h"

#include <string.h>

static uint64_t g_tick;
static uint64_t g_base_tick;
static uint32_t g_epoch = 1u;

Status gnss_host_tick_source(uint64_t *tick64, uint32_t *time_epoch)
{
    if (tick64 == NULL || time_epoch == NULL) {
        return STATUS_INVALID_ARGUMENT;
    }
    *tick64 = g_tick;
    *time_epoch = g_epoch;
    return STATUS_OK;
}

Status gnss_host_time_init(uint32_t holdover_rate_bound_ppb, uint32_t utc_max_uncertainty_ns)
{
    TimeConfig config;
    Status status;

    (void)systime_stop();
    memset(&config, 0, sizeof(config));
    config.boot_id = 0x1122334455667788ull;
    config.time_epoch = 1u;
    config.tick_hz = GNSS_HOST_TICK_HZ;
    config.holdover_rate_bound_ppb =
        holdover_rate_bound_ppb ? holdover_rate_bound_ppb : 500000u;
    config.utc_max_uncertainty_ns = utc_max_uncertainty_ns;
    config.gnss_pps_installed = 1u;
    g_epoch = 1u;
    g_base_tick = g_tick;
    status = systime_init(&config, gnss_host_tick_source);
    return status;
}

void gnss_host_set_time_us(uint64_t mono_us)
{
    g_tick = g_base_tick + mono_us * (GNSS_HOST_TICK_HZ / 1000000u);
}

uint64_t gnss_host_now_us(void)
{
    uint64_t now = 0u;
    if (clock_now_us(&now) != STATUS_OK) {
        return 0u;
    }
    return now;
}

uint64_t gnss_host_tick_now(void)
{
    return g_tick;
}

Status gnss_host_submit_pps(uint32_t sequence)
{
    PpsCaptureEvent event;
    memset(&event, 0, sizeof(event));
    event.capture_tick64 = g_tick;
    event.time_epoch = g_epoch;
    event.edge_sequence = sequence;
    event.capture_flags = TIMER_CAPTURE_VALID;
    return time_submit_pps(&event);
}

uint64_t gnss_host_poll(SensorMeasurementSink sink)
{
    uint64_t now = 0u;
    if (clock_now_us(&now) != STATUS_OK) {
        now = 0u;
    }
    sensor_gnss_poll(now, sink);
    return now;
}
