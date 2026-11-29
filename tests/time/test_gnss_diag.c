/*
 * GNSS-DIAG-01: every rejected admission condition has its own counter.
 *
 * Six production failures are injected through the real rt_device frame path.
 * Before F5 the adapter only had a single aggregate 'unmapped' total, so the
 * board could not tell which gate blocked a frame (GNSS_ANALYSIS RC2/RC4 were
 * inferences from an instrumented trace image). Each injected frame must
 * increment exactly its own counter and no other, and the admission behaviour
 * stays unchanged.
 *
 * Host-only test: real systime.c + sensor_gnss.c + unicore_ascii.c. No H723
 * timing or flight claim is made.
 */
#include <stdio.h>
#include <string.h>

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
static const char *const reason_names[R_COUNT] = {
    "rectime_pps", "rectime_age", "rectime_transport", "rectime_accuracy",
    "rectime_submit", "bestnav_reference", "bestnav_replay", "bestnav_mapping",
    "bestnav_uncertainty", "bestnav_clock"};

extern unsigned sensor_gnss_get_unmapped_reasons(uint32_t *out, unsigned capacity);

static unsigned submissions;

static Status sink(const SensorMeasurement *measurement)
{
  (void)measurement;
  ++submissions;
  return SENSOR_OK;
}

static void snapshot(uint32_t out[R_COUNT])
{
  memset(out, 0, sizeof(uint32_t) * R_COUNT);
  (void)sensor_gnss_get_unmapped_reasons(out, R_COUNT);
}

/* Assert that exactly the expected reason advanced by one. */
static void expect_reason_delta(const uint32_t before[R_COUNT], const uint32_t after[R_COUNT],
                                int expected_index)
{
  for (int index = 0; index < (int)R_COUNT; ++index) {
    const unsigned delta = after[index] - before[index];
    if (index == expected_index) {
      CHECK(delta == 1u);
      if (delta != 1u) {
        printf("  expected %s +1, got %u\n", reason_names[index], delta);
      }
    } else {
      CHECK(delta == 0u);
      if (delta != 0u) {
        printf("  unexpected %s +%u\n", reason_names[index], delta);
      }
    }
  }
}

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
  unicore_build_bestnav(frame, sizeof(frame), UNICORE_REF_WEEK, tow_ms, 26u, 31.0, 121.0,
                        10.0);
  gnss_host_uart_push(frame);
}

static void feed_pps_config(void)
{
  char frame[UNICORE_FRAME_CAPACITY];
  unicore_build_pps_config(frame, sizeof(frame), 1);
  gnss_host_uart_push(frame);
}

static void test_six_reasons(void)
{
  uint32_t before[R_COUNT];
  uint32_t after[R_COUNT];

  CHECK(gnss_host_time_init(500000u, 0u) == STATUS_OK);

  /* (1) RECTIME before any PPS edge: rectime_pps. */
  feed_pps_config();
  gnss_host_set_time_us(9026000ull);
  snapshot(before);
  feed_rectime(UNICORE_REF_TOW_MS, 3.992625328e-08);
  gnss_host_poll(sink);
  snapshot(after);
  expect_reason_delta(before, after, R_PPS);

  /* 1 Hz PPS train 10..18 s: 8 good intervals -> local discipline LOCKED. */
  for (uint32_t second = 10u; second <= 18u; ++second) {
    gnss_host_set_time_us((uint64_t)second * 1000000ull);
    CHECK(gnss_host_submit_pps(second - 9u) == STATUS_OK);
  }

  /* (2) BESTNAV with no RECTIME mapping reference yet: bestnav_reference. */
  gnss_host_set_time_us(18026000ull);
  snapshot(before);
  feed_bestnav(UNICORE_REF_TOW_MS + 100u);
  gnss_host_poll(sink);
  snapshot(after);
  expect_reason_delta(before, after, R_REFERENCE);

  /* (3) Low-quality RECTIME anchor (2,552,722 ns): rectime_accuracy. The
   * artificial 9 s Host gap makes sensor_gnss_poll() treat the stream as
   * stale, so re-push the receiver configuration in the same poll. */
  feed_pps_config();
  snapshot(before);
  feed_rectime(UNICORE_REF_TOW_MS, 8.50574e-4);
  gnss_host_poll(sink);
  snapshot(after);
  expect_reason_delta(before, after, R_ACCURACY);

  /* A good epoch establishes the mapping. */
  gnss_host_set_time_us(18027000ull);
  feed_rectime(UNICORE_REF_TOW_MS, 3.992625328e-08);
  gnss_host_poll(sink);

  /* (4) First good BESTNAV is delivered; replaying the same receiver epoch
   * is rejected as bestnav_replay. */
  gnss_host_set_time_us(18126000ull);
  feed_bestnav(UNICORE_REF_TOW_MS + 100u);
  gnss_host_poll(sink);
  CHECK(submissions == 1u);
  gnss_host_set_time_us(18226000ull);
  snapshot(before);
  feed_bestnav(UNICORE_REF_TOW_MS + 100u);
  gnss_host_poll(sink);
  snapshot(after);
  expect_reason_delta(before, after, R_REPLAY);
  CHECK(submissions == 1u);

  /* (5) RECTIME arriving 250 ms after its PPS edge: rectime_age. */
  gnss_host_set_time_us(19000000ull);
  CHECK(gnss_host_submit_pps(10u) == STATUS_OK); /* next edge sequence */
  gnss_host_set_time_us(19250000ull);
  snapshot(before);
  feed_rectime(UNICORE_REF_TOW_MS, 3.992625328e-08);
  gnss_host_poll(sink);
  snapshot(after);
  expect_reason_delta(before, after, R_AGE);

  /* (6) Mapping uncertainty over the 1 ms delivery bound:
   * bestnav_uncertainty. The mapping reference is still fresh (< 2.5 s) and
   * the observation epoch is far enough ahead that its mapped age stays small;
   * only the growing bound rejects it. The newest PPS edge must be older than
   * the 1.5 s disciplined window (else the 20 ppm LOCKED bound applies, not
   * the 500 ppm free-run bound), but younger than the 2.5 s PPS timeout and
   * the 2.5 s reference timeout. 20.51 s: PPS edge 1.51 s old, reference
   * 2.483 s old. */
  gnss_host_set_time_us(20510000ull);
  snapshot(before);
  feed_bestnav(UNICORE_REF_TOW_MS + 2400u);
  gnss_host_poll(sink);
  snapshot(after);
  expect_reason_delta(before, after, R_UNCERTAINTY);
  CHECK(submissions == 1u);
}

int main(void)
{
  test_six_reasons();
  printf("GNSS-DIAG-01: %d checks, %d failures\n", checks, failures);
  return failures == 0 ? 0 : 1;
}
