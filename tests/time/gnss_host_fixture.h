/* Host fixture for the GNSS time/pairing tests.
 *
 * Owns a deterministic tick source and the FCU-monotonic mapping used by the
 * real PLATFORM Time Service (sensor_device/time_base/systime.c). The mapping
 * scale is exactly 1.0 us per 10 ticks (10 MHz TIM2) because the 1 Hz PPS
 * intervals are exact, so 'set_time_us' places the fixture at a known
 * monotonic instant without touching production code. */
#ifndef GNSS_HOST_FIXTURE_H
#define GNSS_HOST_FIXTURE_H

#include "base_types/common_base.h"
#include "sample_acquisition/sensor_input.h"

#define GNSS_HOST_TICK_HZ 10000000u

#ifdef __cplusplus
extern "C" {
#endif

Status gnss_host_time_init(uint32_t holdover_rate_bound_ppb, uint32_t utc_max_uncertainty_ns);
Status gnss_host_tick_source(uint64_t *tick64, uint32_t *time_epoch);
/* Place the fixture at a monotonic instant relative to the last init. */
void gnss_host_set_time_us(uint64_t mono_us);
uint64_t gnss_host_now_us(void);
uint64_t gnss_host_tick_now(void);
/* Submit one 1 Hz PPS edge whose capture tick is the current fixture time. */
Status gnss_host_submit_pps(uint32_t sequence);
/* Read the clock, then run the real sensor_gnss_poll() on the queued bytes.
 * Returns the arrival (FCU monotonic) time the adapter used. */
uint64_t gnss_host_poll(SensorMeasurementSink sink);

#ifdef __cplusplus
}
#endif

#endif /* GNSS_HOST_FIXTURE_H */
