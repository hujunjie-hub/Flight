/*
 * GNSS-TIME-PAIR-01: PPS submission / RECTIME processing pairing regression.
 *
 * Reproduces GNSS_ANALYSIS.md section 2.3(b) as a formal Host case. The
 * RECTIMEA log is emitted 11..45 ms after the PPS edge it belongs to (receiver
 * Output Delay plus 460800-baud transport). When the capture drain thread is
 * slower than that delay, the Time Service has only the *previous* second's
 * edge when the log is processed, so the measured edge age is ~1 s and every
 * frame is rejected. That is the race fixed by lowering the drain interval in
 * systime_rtthread.c (F1); the runner additionally asserts the production
 * interval stays <= 2 ms.
 *
 * Host-only arithmetic case: no H723 timing, WCET or flight claim is made.
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#define GNSS_RECTIME_MAX_EDGE_AGE_US 200000ull
#define RECTIME_EDGE_MONO_US 9000000ull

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

/* Production admission helper (sensor_gnss.c). Kept as one shared function so
 * this test exercises the shipped condition instead of a copy of it. */
extern bool sensor_gnss_rectime_pairing_ok(uint64_t now, uint64_t pps_mono_us,
                                           bool have_pps, uint16_t output_delay_ms);

/* 100 ms polling thread: the edge of the current second is still queued when
 * the RECTIME log arrives, so the newest submitted edge is the previous one. */
static void test_late_worker_all_block(void)
{
  unsigned blocked = 0u;
  unsigned accepted = 0u;

  for (unsigned delay_ms = 11u; delay_ms <= 45u; ++delay_ms) {
    const uint64_t now = RECTIME_EDGE_MONO_US + (uint64_t)delay_ms * 1000ull;
    const uint64_t submitted = RECTIME_EDGE_MONO_US - 1000000ull;
    if (sensor_gnss_rectime_pairing_ok(now, submitted, true, (uint16_t)delay_ms)) {
      ++accepted;
    } else {
      ++blocked;
    }
  }
  CHECK(blocked == 35u);
  CHECK(accepted == 0u);
}

/* 10 ms and 2 ms drain: the current edge is submitted before the log. */
static void test_early_worker_all_pass(void)
{
  static const uint64_t latencies_us[] = {2000ull, 10000ull};
  unsigned accepted = 0u;
  unsigned blocked = 0u;

  for (unsigned index = 0u; index < sizeof(latencies_us) / sizeof(latencies_us[0]);
       ++index) {
    for (unsigned delay_ms = 11u; delay_ms <= 45u; ++delay_ms) {
      const uint64_t now = RECTIME_EDGE_MONO_US + (uint64_t)delay_ms * 1000ull;
      const uint64_t submitted = RECTIME_EDGE_MONO_US;
      /* A drain slower than the log delay would leave the old edge in place;
       * both selected drains are below the 11 ms minimum output delay. */
      CHECK(latencies_us[index] < (uint64_t)delay_ms * 1000ull);
      if (sensor_gnss_rectime_pairing_ok(now, submitted, true, (uint16_t)delay_ms)) {
        ++accepted;
      } else {
        ++blocked;
      }
    }
  }
  CHECK(accepted == 70u);
  CHECK(blocked == 0u);
}

/* The guard must stay fail-closed for genuinely unusable pairings. */
static void test_guard_rejects_invalid_pairings(void)
{
  CHECK(!sensor_gnss_rectime_pairing_ok(RECTIME_EDGE_MONO_US, RECTIME_EDGE_MONO_US,
                                        false, 26u));
  CHECK(!sensor_gnss_rectime_pairing_ok(RECTIME_EDGE_MONO_US,
                                        RECTIME_EDGE_MONO_US + 1000ull, true, 26u));
  CHECK(!sensor_gnss_rectime_pairing_ok(
      RECTIME_EDGE_MONO_US + GNSS_RECTIME_MAX_EDGE_AGE_US + 1ull,
      RECTIME_EDGE_MONO_US, true, 26u));
  CHECK(!sensor_gnss_rectime_pairing_ok(RECTIME_EDGE_MONO_US + 26000ull,
                                        RECTIME_EDGE_MONO_US, true, 151u));
  /* Declared output delay must fit inside the observed age plus headroom. */
  CHECK(!sensor_gnss_rectime_pairing_ok(RECTIME_EDGE_MONO_US + 26000ull,
                                        RECTIME_EDGE_MONO_US, true, 40u));
}

int main(void)
{
  test_late_worker_all_block();
  test_early_worker_all_pass();
  test_guard_rejects_invalid_pairings();
  printf("GNSS-TIME-PAIR-01: %d checks, %d failures\n", checks, failures);
  return failures == 0 ? 0 : 1;
}
