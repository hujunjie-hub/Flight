/*
 * GNSS-MAP-ADMIT-01: RECTIME anchor quality gate and observation-delivery
 * mapping admission (F2).
 *
 * 1. A RECTIME epoch whose own receiver accuracy is above the UTC LOCKED bound
 *    must not be fixed as the UTC anchor: the anchor gate rejects it before
 *    time_submit_gnss_time(), so the 2,552,722 ns epoch from the 2026-11-28
 *    bench replay never becomes the permanent mapping.
 * 2. A later good epoch (1,120 ns) produces a LOCKED mapping.
 * 3. A DEGRADED mapping (100 us < uncertainty <= 1 ms) may still deliver GNSS
 *    position observations for non-safety-critical aiding when valid_until is
 *    in the future and mapping_epoch is current. It is never relabelled LOCKED
 *    and its uncertainty is carried in event_time_uncertainty_us.
 * 4. Uncertainty above the 1 ms delivery bound is rejected.
 * 5. An expired mapping (valid_until <= now) is rejected on delivery.
 *
 * Host-only contract test: real systime.c + real sensor_gnss.c through the
 * rt_device frame path. No H723 timing, HIL or flight claim is made.
 */
#include <stdio.h>
#include <string.h>

#include "contract_checks/algorithm_checks.h"
#include "sample_acquisition/sensor_input.h"
#include "systime.h"

#include "gnss_host_fixture.h"
#include "gnss_host_stubs.h"
#include "unicore_frames.h"

static int checks;
static int failures;

#define CHECK(cond)                                                            \
  do {                                                                         \
    ++checks;                                                                  \
    if (!(cond)) {                                                             \
      ++failures;                                                              \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                   \
    }                                                                          \
  } while (0)

/* Reason index order mirrors sensor_gnss.c's private enum. */
enum {
  R_PPS = 0,
  R_AGE,
  R_TRANSPORT,
  R_ACCURACY,
  R_SUBMIT,
  R_REFERENCE,
  R_REPLAY,
  R_MAPPING,
  R_UNCERTAINTY,
  R_CLOCK,
  R_COUNT
};

extern unsigned sensor_gnss_get_unmapped_reasons(uint32_t *out, unsigned capacity);

static unsigned submissions;
static SensorMeasurement last_measurement;

static Status sink(const SensorMeasurement *measurement)
{
  ++submissions;
  last_measurement = *measurement;
  return SENSOR_OK;
}

static void snapshot(uint32_t out[R_COUNT])
{
  memset(out, 0, sizeof(uint32_t) * R_COUNT);
  (void)sensor_gnss_get_unmapped_reasons(out, R_COUNT);
}

static int delta_at(const uint32_t before[R_COUNT], const uint32_t after[R_COUNT], int index)
{
  return (int)(after[index] - before[index]);
}

static uint16_t bestnav_delay_ms = 26u;

static void feed_rectime(uint32_t tow_ms, double std_s)
{
  char frame[UNICORE_FRAME_CAPACITY];
  unicore_build_rectime(frame, sizeof(frame), UNICORE_REF_WEEK, tow_ms, 26u, 0.0, std_s,
                        -18.0);
  gnss_host_uart_push(frame);
}

static void feed_bestnav(uint32_t tow_ms)
{
  char frame[UNICORE_FRAME_CAPACITY];
  unicore_build_bestnav(frame, sizeof(frame), UNICORE_REF_WEEK, tow_ms, bestnav_delay_ms,
                        31.0, 121.0, 10.0);
  gnss_host_uart_push(frame);
}

static void feed_pps_config(void)
{
  char frame[UNICORE_FRAME_CAPACITY];
  unicore_build_pps_config(frame, sizeof(frame), 1);
  gnss_host_uart_push(frame);
}

static void train_pps(void)
{
  for (uint32_t second = 1u; second <= 9u; ++second) {
    gnss_host_set_time_us((uint64_t)second * 1000000ull);
    CHECK(gnss_host_submit_pps(second) == STATUS_OK);
  }
}

static void test_anchor_gate_and_mapping_admission(void)
{
  ClockDomainMappingStatus mapping;
  uint32_t before[R_COUNT];
  uint32_t after[R_COUNT];

  /* GNSS-MAP-ADMIT-01 policy bounds are contract constants. */
  CHECK(GNSS_OBS_MAPPING_MAX_UNCERTAINTY_NS == 1000000u);
  CHECK(GNSS_ORIGIN_MAX_UNCERTAINTY_US == 100u);

  CHECK(gnss_host_time_init(500000u, 0u) == STATUS_OK);
  feed_pps_config();
  train_pps();
  gnss_host_set_time_us(9000000ull);
  gnss_host_poll(sink); /* receiver PPS configuration becomes valid */

  /* (1) Bad anchor: acc = 2,552,722 ns must be refused before submission.
   * Documented decision: under the new policy this is BLOCK, because the
   * observation-delivery bound is 1 ms and this epoch is 2.55 ms. The anchor
   * gate is what stops it from being fixed as the permanent mapping. */
  snapshot(before);
  gnss_host_set_time_us(9026000ull);
  feed_rectime(UNICORE_REF_TOW_MS, 8.50574e-4);
  gnss_host_poll(sink);
  snapshot(after);
  CHECK(delta_at(before, after, R_ACCURACY) == 1);
  CHECK(delta_at(before, after, R_SUBMIT) == 0);
  CHECK(time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &mapping) == STATUS_NOT_READY);

  /* (2) Good anchor: acc = 1,120 ns -> LOCKED mapping. */
  gnss_host_set_time_us(9027000ull);
  feed_rectime(UNICORE_REF_TOW_MS, 3.992625328e-08);
  {
    const uint64_t arrival = gnss_host_poll(sink);
    /* The 10 MHz -> us Q32.32 scale is floor-rounded, so the fixture epoch is
     * a few us below the requested instant; allow the quantisation drift. */
    CHECK(arrival >= 9000000ull && arrival <= 9030000ull);
  }
  CHECK(time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &mapping) == STATUS_OK);
  CHECK(mapping.mapping_state == CLOCK_MAPPING_LOCKED);
  CHECK(mapping.uncertainty_ns <= TIME_UTC_LOCK_UNCERTAINTY_NS);
  CHECK(mapping.mapping_epoch >= 1u);
  CHECK(mapping.valid_until_local_us > 9027000ull);

  /* (3) Degraded mapping delivery: keep the qualified 1,120 ns anchor, but
   * consume an observation 1.6 s later. The conservative bound has then grown
   * past the 100 us LOCKED gate (but stays under the 1 ms delivery gate), which
   * is the spec 05 section 8.2 "degraded / non-safety-critical use" case.
   * The observation epoch is chosen so its mapped age is still 26 ms. */
  gnss_host_set_time_us(10626000ull);
  CHECK(time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &mapping) == STATUS_OK);
  CHECK(mapping.mapping_state == CLOCK_MAPPING_DEGRADED);
  const uint32_t degraded_epoch = mapping.mapping_epoch;

  submissions = 0u;
  memset(&last_measurement, 0, sizeof(last_measurement));
  feed_bestnav(UNICORE_REF_TOW_MS + 1600u);
  gnss_host_poll(sink);
  CHECK(submissions == 1u);
  CHECK(last_measurement.measurement_kind == PRODUCT_MEASUREMENT_GNSS);
  CHECK(last_measurement.payload.gnss.header.source_mapping_epoch == degraded_epoch);
  CHECK(last_measurement.payload.gnss.header.valid_until_us ==
        last_measurement.payload.gnss.header.timestamp_sample_us + GNSS_EVENT_VALIDITY_US);
  CHECK(last_measurement.payload.gnss.header.event_time_uncertainty_us >= 600u);
  CHECK(last_measurement.payload.gnss.header.event_time_uncertainty_us <= 1000u);
  /* The degraded mapping is never reported as LOCKED. */
  CHECK(time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &mapping) == STATUS_OK);
  CHECK(mapping.mapping_state == CLOCK_MAPPING_DEGRADED);

  /* (4) Uncertainty over the 1 ms delivery bound is rejected. The mapping
   * reference is still fresh (< 2.5 s) so only the bound can reject it. */
  snapshot(before);
  gnss_host_set_time_us(11426000ull);
  feed_bestnav(UNICORE_REF_TOW_MS + 2400u);
  gnss_host_poll(sink);
  snapshot(after);
  CHECK(delta_at(before, after, R_UNCERTAINTY) == 1);
  CHECK(delta_at(before, after, R_REFERENCE) == 0);
  CHECK(submissions == 1u);

  /* (5) Expired mapping (valid_until <= now) is rejected on delivery. Use a
   * dedicated time service with a tight 600 us UTC budget so the mapping
   * expires while the mapping reference is still fresh. */
  CHECK(gnss_host_time_init(500000u, 600000u) == STATUS_OK);
  feed_pps_config();
  train_pps();
  gnss_host_set_time_us(9026000ull);
  feed_rectime(UNICORE_REF_TOW_MS, 3.992625328e-08);
  /* The re-init restarts the local epoch, so one BESTNAV in the same poll
   * refreshes the stream liveness counter; its epoch is intentionally ahead so
   * it is rejected by the mapped-age filter, not admitted. */
  feed_bestnav(UNICORE_REF_TOW_MS + 2600u);
  gnss_host_poll(sink);
  CHECK(time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &mapping) == STATUS_OK);
  CHECK(mapping.mapping_state == CLOCK_MAPPING_LOCKED);
  const uint64_t expiry = mapping.valid_until_local_us;
  CHECK(expiry > 9026000ull);
  CHECK(expiry < 10400000ull); /* 1197760 us after the 9 s anchor */

  const unsigned submissions_before_expiry = submissions;
  snapshot(before);
  gnss_host_set_time_us(10400000ull);
  feed_bestnav(UNICORE_REF_TOW_MS + 3000u);
  gnss_host_poll(sink);
  snapshot(after);
  CHECK(expiry <= 10400000ull);
  CHECK(delta_at(before, after, R_MAPPING) == 1);
  CHECK(delta_at(before, after, R_UNCERTAINTY) == 0);
  CHECK(delta_at(before, after, R_REFERENCE) == 0);
  CHECK(submissions == submissions_before_expiry);

  printf("GNSS-MAP-ADMIT-01 policy: acc=1120ns PASS(LOCKED); "
         "acc=2552722ns BLOCK(anchor gate, >1ms delivery bound); "
         "degraded mapping (bound<=1ms) PASS for aiding but stays DEGRADED; "
         ">1ms BLOCK; expired mapping BLOCK\n");
}

int main(void)
{
  test_anchor_gate_and_mapping_admission();
  printf("GNSS-MAP-ADMIT-01: %d checks, %d failures\n", checks, failures);
  return failures == 0 ? 0 : 1;
}
