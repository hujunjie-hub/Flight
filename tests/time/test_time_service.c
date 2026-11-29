/*
 * Host test for the PLATFORM Time Service core (T191-A-PLATFORM preparation).
 * Simulates the board tick source; no HAL/RTOS dependency.
 */
#include "ports/port_api.h"
#include "systime.h"

#include <stdio.h>
#include <string.h>

static int failures;
static int checks;

#define CHECK(cond) do { \
  checks++; \
  if (!(cond)) { \
    failures++; \
    printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
  } \
} while (0)

#define TICK_HZ 10000000u
static uint64_t fake_tick;
static uint32_t fake_epoch = 1u;

static Status fake_source(uint64_t *tick64, uint32_t *time_epoch)
{
  *tick64 = fake_tick;
  *time_epoch = fake_epoch;
  return STATUS_OK;
}

static TimeConfig base_config(void)
{
  TimeConfig config;
  memset(&config, 0, sizeof(config));
  config.boot_id = 0x0102030405060708ull;
  config.time_epoch = 1u;
  config.tick_hz = TICK_HZ;
  config.holdover_rate_bound_ppb = 10000u;
  config.gnss_pps_installed = 1u;
  return config;
}

static void reset_clock(uint64_t tick)
{
  fake_tick = tick;
  fake_epoch = 1u;
}

static Status init_default(void)
{
  TimeConfig config = base_config();
  return systime_init(&config, fake_source);
}

static Status submit_pps(uint64_t tick, uint32_t sequence)
{
  PpsCaptureEvent event;
  memset(&event, 0, sizeof(event));
  event.capture_tick64 = tick;
  event.edge_sequence = sequence;
  event.time_epoch = 1u;
  event.capture_flags = TIMER_CAPTURE_VALID;
  return time_submit_pps(&event);
}

static void test_monotonic_mapping(void)
{
  ClockInstant instant;
  uint64_t mono = 0u;
  uint64_t historical = 0u;

  reset_clock(0u);
  CHECK(init_default() == STATUS_OK);
  CHECK(clock_read(&instant) == STATUS_OK);
  CHECK(instant.boot_id == 0x0102030405060708ull);
  CHECK(instant.monotonic_us == 0u);
  CHECK(instant.time_epoch == 1u);

  fake_tick = TICK_HZ; /* exactly 1 s */
  CHECK(clock_read(&instant) == STATUS_OK);
  CHECK(instant.monotonic_us >= 999998u && instant.monotonic_us <= 1000002u);

  CHECK(clock_ticks_to_mono_us(TICK_HZ / 2u, 1u, &historical) == STATUS_OK);
  CHECK(historical >= 499999u && historical <= 500001u);
  CHECK(clock_ticks_to_mono_us(0u, 2u, &mono) == STATUS_STALE_DATA);

  fake_tick += TICK_HZ / 100u; /* 10 ms later: monotonic must not regress */
  CHECK(clock_now_us(&mono) == STATUS_OK);
  CHECK(mono >= 1009998u);

  CHECK(clock_ticks_to_mono_us(1u, 1u, &historical) == STATUS_OK);
  CHECK(historical <= 1u);
}

static void test_pps_lock_and_rate(void)
{
  LocalTimebaseDisciplineStatus discipline;
  TimeServiceStatus status;
  uint32_t i;

  reset_clock(0u);
  CHECK(init_default() == STATUS_OK);

  for (i = 1u; i <= 9u; i++) {
    CHECK(submit_pps((uint64_t)i * TICK_HZ, i) == STATUS_OK);
  }
  fake_tick = 9ull * TICK_HZ;
  CHECK(time_get_local_discipline_status(&discipline) == STATUS_OK);
  CHECK(discipline.discipline_state == LOCAL_TIMEBASE_LOCKED);
  CHECK(discipline.accepted_interval_count >= 8u);
  CHECK(discipline.rate_correction_ppb >= -500000 && discipline.rate_correction_ppb <= 500000);

  CHECK(time_get_status(&status) == STATUS_OK);
  CHECK(status.state == TIME_QUALITY_ACQUIRING);
  CHECK(status.utc_valid == 0u);
  CHECK(status.local_clock_valid == 1u);
  CHECK(status.frequency_discipline_valid == 1u);
}

static void test_pps_period_gate(void)
{
  LocalTimebaseDisciplineStatus discipline;
  uint64_t tick = 0u;
  uint32_t i;

  reset_clock(0u);
  CHECK(init_default() == STATUS_OK);
  /* 1.002 s periods = 2000 ppm: outside the 1000 ppm gate. */
  for (i = 1u; i <= 9u; i++) {
    tick += (TICK_HZ / 1000u) * 1002u;
    if (i == 1u) {
      CHECK(submit_pps(tick, i) == STATUS_OK); /* first edge only seeds */
    } else {
      CHECK(submit_pps(tick, i) == STATUS_OUT_OF_RANGE);
    }
  }
  fake_tick = tick;
  CHECK(time_get_local_discipline_status(&discipline) == STATUS_OK);
  CHECK(discipline.discipline_state != LOCAL_TIMEBASE_LOCKED);
}

static void test_pps_timeout_holdover(void)
{
  LocalTimebaseDisciplineStatus discipline;
  TimeServiceStatus status;
  ClockInstant instant;
  uint64_t expected;
  int32_t applied;
  const uint64_t period = TICK_HZ + TICK_HZ / 10000u; /* oscillator 100 ppm fast */

  reset_clock(0u);
  CHECK(init_default() == STATUS_OK);
  for (uint32_t i = 1u; i <= 9u; i++) {
    fake_tick = i * period;
    CHECK(clock_read(&instant) == STATUS_OK);
    CHECK(submit_pps(fake_tick, i) == STATUS_OK);
  }
  fake_tick = 10u * period;
  CHECK(clock_read(&instant) == STATUS_OK);
  CHECK(time_get_local_discipline_status(&discipline) == STATUS_OK);
  CHECK(discipline.discipline_state == LOCAL_TIMEBASE_LOCKED);
  applied = discipline.rate_correction_ppb;
  CHECK(applied < 0 && applied > -100000); /* correction began but is still slewing */

  fake_tick = 12u * period; /* 3 s without PPS > 2.5 s */
  CHECK(clock_ticks_to_mono_us(fake_tick, instant.time_epoch, &expected) == STATUS_OK);
  CHECK(time_get_status(&status) == STATUS_OK);
  /* No UTC mapping was ever established, so the TimeService state is not
   * HOLDOVER (spec 05 section 7); the local timebase itself is in HOLDOVER. */
  CHECK(status.state == TIME_QUALITY_ACQUIRING);
  CHECK(status.utc_valid == 0u);
  CHECK(status.holdover_duration_us >= 2500000u);
  CHECK(status.local_clock_valid && status.time_epoch == instant.time_epoch);
  CHECK(status.monotonic_now_us == expected && expected > instant.monotonic_us);
  CHECK(time_get_local_discipline_status(&discipline) == STATUS_OK);
  CHECK(discipline.discipline_state == LOCAL_TIMEBASE_HOLDOVER);
  CHECK(discipline.rate_correction_ppb == applied);

  fake_tick = 20u * period;
  CHECK(clock_read(&instant) == STATUS_OK && instant.monotonic_us > expected);
  CHECK(time_get_local_discipline_status(&discipline) == STATUS_OK);
  CHECK(discipline.rate_correction_ppb == applied);
}

static void test_utc_locked(void)
{
  GnssTimeObservation observation;
  TimeServiceStatus status;
  ClockDomainMappingStatus mapping;
  uint32_t i;

  reset_clock(0u);
  CHECK(init_default() == STATUS_OK);
  for (i = 1u; i <= 9u; i++) {
    CHECK(submit_pps((uint64_t)i * TICK_HZ, i) == STATUS_OK);
  }
  memset(&observation, 0, sizeof(observation));
  observation.utc_time_ns = 1700000000000000000ull; /* POSIX ns */
  observation.paired_pps_tick64 = 9ull * TICK_HZ;
  observation.pps_edge_sequence = 9u;
  observation.time_epoch = 1u;
  observation.receiver_accuracy_ns = 50000u;
  observation.time_scale = TIME_SCALE_UTC;
  observation.validity_flags = GNSS_TIME_UTC_VALID;
  fake_tick = 9ull * TICK_HZ;
  CHECK(time_submit_gnss_time(&observation) == STATUS_OK);

  CHECK(time_get_status(&status) == STATUS_OK);
  CHECK(status.state == TIME_QUALITY_LOCKED);
  CHECK(status.utc_valid == 1u);
  CHECK(status.utc_estimate_ns == observation.utc_time_ns);
  CHECK(status.utc_uncertainty_ns <= TIME_UTC_LOCK_UNCERTAINTY_NS);
  CHECK(status.utc_mapping_epoch >= 1u);

  CHECK(time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &mapping) == STATUS_OK);
  CHECK(mapping.mapping_state == CLOCK_MAPPING_LOCKED);
  CHECK(mapping.uncertainty_ns <= TIME_UTC_LOCK_UNCERTAINTY_NS);
}

static void test_utc_requires_pps_pairing(void)
{
  GnssTimeObservation observation;
  TimeServiceStatus status;

  reset_clock(0u);
  CHECK(init_default() == STATUS_OK);
  memset(&observation, 0, sizeof(observation));
  observation.utc_time_ns = 1700000000000000000ull;
  observation.paired_pps_tick64 = 12345u;
  observation.pps_edge_sequence = 1u;
  observation.time_epoch = 1u;
  observation.time_scale = TIME_SCALE_UTC;
  observation.validity_flags = GNSS_TIME_UTC_VALID;
  CHECK(time_submit_gnss_time(&observation) == STATUS_STALE_DATA);
  CHECK(time_get_status(&status) == STATUS_OK);
  CHECK(status.utc_valid == 0u);
  CHECK(status.state == TIME_QUALITY_LOCAL_ONLY);
  CHECK(time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &(ClockDomainMappingStatus){0}) ==
        STATUS_NOT_READY);
}

static void test_utc_tracking_tracks_qualified_consecutive_anchors(void)
{
  TimeConfig config = base_config();
  config.holdover_rate_bound_ppb = 500000u;
  reset_clock(0u);
  CHECK(systime_init(&config, fake_source) == STATUS_OK);
  for (uint32_t seq = 1u; seq <= 9u; ++seq) {
    fake_tick = (uint64_t)seq * TICK_HZ;
    CHECK(submit_pps(fake_tick, seq) == STATUS_OK);
  }
  GnssTimeObservation observation = {0};
  observation.utc_time_ns = 1700000000000000000ull;
  observation.paired_pps_tick64 = fake_tick;
  observation.pps_edge_sequence = 9u;
  observation.time_epoch = 1u;
  observation.receiver_accuracy_ns = 50000u;
  observation.time_scale = TIME_SCALE_UTC;
  observation.validity_flags = GNSS_TIME_UTC_VALID | GNSS_TIME_PPS_PAIRED;
  CHECK(time_submit_gnss_time(&observation) == STATUS_OK);
  ClockDomainMappingStatus before, after;
  CHECK(time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &before) == STATUS_OK);

  fake_tick = 10ull * TICK_HZ;
  CHECK(submit_pps(fake_tick, 10u) == STATUS_OK);
  /* A 60 us step over 1 s stays inside the LOCKED-window bounds (50 us
   * receiver accuracy + 20 ppm disciplined rate = 70 us), which is what this
   * case is about: consecutive qualified anchors that agree are followed
   * closely. An inconsistent 500 us step is covered by
   * test_utc_inconsistent_anchor_step_not_absorbed(). */
  observation.utc_time_ns += 1000060000ull;
  observation.paired_pps_tick64 = fake_tick;
  observation.pps_edge_sequence = 10u;
  CHECK(time_submit_gnss_time(&observation) == STATUS_OK);
  CHECK(time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &after) == STATUS_OK);
  CHECK(after.mapping_epoch == before.mapping_epoch);
  CHECK(after.uncertainty_ns >= observation.utc_time_ns - after.anchor_source_time_ns +
                                observation.receiver_accuracy_ns);
  CHECK(after.uncertainty_ns <= 150000u);
  CHECK(after.mapping_state == CLOCK_MAPPING_DEGRADED);

  fake_tick = 11ull * TICK_HZ + TICK_HZ / 10u;
  CHECK(submit_pps(11ull * TICK_HZ, 11u) == STATUS_OK);
  CHECK(time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &after) == STATUS_OK);
  CHECK(after.uncertainty_ns <= 710000u);
  CHECK(after.mapping_state == CLOCK_MAPPING_DEGRADED);
}

static void test_utc_uncertainty_limit(void)
{
  TimeConfig config = base_config();
  GnssTimeObservation observation;
  TimeServiceStatus status;
  uint32_t i;

  config.utc_max_uncertainty_ns = 1000u; /* tight bound for the test */
  config.holdover_rate_bound_ppb = 1000000000u;
  reset_clock(0u);
  CHECK(systime_init(&config, fake_source) == STATUS_OK);
  for (i = 1u; i <= 9u; i++) {
    CHECK(submit_pps((uint64_t)i * TICK_HZ, i) == STATUS_OK);
  }
  memset(&observation, 0, sizeof(observation));
  observation.utc_time_ns = 1700000000000000000ull;
  observation.paired_pps_tick64 = 9ull * TICK_HZ;
  observation.pps_edge_sequence = 9u;
  observation.time_epoch = 1u;
  observation.time_scale = TIME_SCALE_UTC;
  observation.validity_flags = GNSS_TIME_UTC_VALID;
  fake_tick = 9ull * TICK_HZ;
  CHECK(time_submit_gnss_time(&observation) == STATUS_OK);

  CHECK(time_get_status(&status) == STATUS_OK);
  CHECK(status.utc_valid == 1u);

  fake_tick = 10ull * TICK_HZ; /* 1 s age; growth exceeds the 1 us budget */
  CHECK(time_get_status(&status) == STATUS_OK);
  CHECK(status.utc_valid == 0u);
  CHECK(status.state == TIME_QUALITY_DEGRADED);
}

static void test_external_mapping(void)
{
  ExternalClockSyncObservation observation;
  ClockDomainMappingStatus mapping;

  reset_clock(0u);
  CHECK(init_default() == STATUS_OK);
  memset(&observation, 0, sizeof(observation));
  observation.source_clock_domain_id = CLOCK_DOMAIN_COMPANION;
  observation.local_time_epoch = 1u;
  observation.local_send_time_us = 0u;
  observation.source_receive_time_ns = 1000000000ull;
  observation.source_send_time_ns = 1000000500ull;
  observation.local_receive_time_us = 100u;
  observation.source_uncertainty_ns = 2000u;
  CHECK(time_submit_external_sync(&observation) == STATUS_OK);
  CHECK(time_get_mapping_status(CLOCK_DOMAIN_COMPANION, &mapping) == STATUS_OK);
  CHECK(mapping.source_clock_domain_id == CLOCK_DOMAIN_COMPANION);
  CHECK(mapping.mapping_state == CLOCK_MAPPING_LOCKED);
  CHECK(mapping.uncertainty_ns >= 2000u);
}

static void test_epoch_change_is_rejected(void)
{
  ClockInstant instant;

  reset_clock(0u);
  CHECK(init_default() == STATUS_OK);
  fake_epoch = 7u;
  CHECK(clock_read(&instant) == STATUS_STALE_DATA);
  CHECK(instant.monotonic_us == 0u && instant.boot_id == 0u);
}

/* UTC-MAP-DISCIPLINED-RATE-01: while the local oscillator is LOCKED and the
 * newest 1 Hz PPS edge is fresh, the UTC mapping growth is bounded by the
 * disciplined rate (spec 05 section 8.1: 8 x 1 Hz intervals with a 50 us
 * regression residual -> 6.25 ppm; 20 ppm design bound), not by the 500 ppm
 * free-run oscillator bound. Before the fix a 2 s RECTIME gap put the mapping
 * at >1 ms and every GNSS observation was rejected by the 1 ms delivery gate
 * even though PPS never stopped (H723 bench RUN_ID H723-BMP-GNSS-ADMISSION). */
static void test_utc_disciplined_rate_while_pps_fresh(void)
{
  TimeConfig config = base_config();
  GnssTimeObservation observation;
  ClockDomainMappingStatus mapping;
  TimeServiceStatus status;
  uint64_t uncertainty_at_10500;
  uint32_t i;

  config.holdover_rate_bound_ppb = 500000u; /* production free-run bound */
  reset_clock(0u);
  CHECK(systime_init(&config, fake_source) == STATUS_OK);
  for (i = 1u; i <= 9u; i++) {
    fake_tick = (uint64_t)i * TICK_HZ;
    CHECK(submit_pps(fake_tick, i) == STATUS_OK);
  }
  memset(&observation, 0, sizeof(observation));
  observation.utc_time_ns = 1700000000000000000ull;
  observation.paired_pps_tick64 = 9ull * TICK_HZ;
  observation.pps_edge_sequence = 9u;
  observation.time_epoch = 1u;
  observation.receiver_accuracy_ns = 50000u;
  observation.time_scale = TIME_SCALE_UTC;
  observation.validity_flags = GNSS_TIME_UTC_VALID | GNSS_TIME_PPS_PAIRED;
  fake_tick = 9ull * TICK_HZ;
  CHECK(time_submit_gnss_time(&observation) == STATUS_OK);

  /* 1 Hz PPS continues, but no further UTC epoch arrives: this is the bench
   * case where RECTIME is skipped while PPS/discipline stay healthy. */
  fake_tick = 10ull * TICK_HZ;
  CHECK(submit_pps(fake_tick, 10u) == STATUS_OK);

  /* 10.5 s: 1.5 s since the anchor, 0.5 s since the newest accepted edge. */
  fake_tick = 10ull * TICK_HZ + TICK_HZ / 2u;
  CHECK(time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &mapping) == STATUS_OK);
  uncertainty_at_10500 = mapping.uncertainty_ns;
  CHECK(uncertainty_at_10500 >= (uint64_t)observation.receiver_accuracy_ns);
  CHECK(uncertainty_at_10500 < 120000u); /* 50 us + 1.5 s * 20 ppm */
  CHECK(uncertainty_at_10500 <= TIME_UTC_LOCK_UNCERTAINTY_NS);
  CHECK(mapping.mapping_state == CLOCK_MAPPING_LOCKED);

  /* 11.026 s: mapping age 2.026 s while the newest PPS edge is only 26 ms old.
   * The free-run 500 ppm bound would give >1 ms (the bench failure); the
   * disciplined bound keeps the mapping inside the 1 ms delivery gate. */
  fake_tick = 11ull * TICK_HZ;
  CHECK(submit_pps(fake_tick, 11u) == STATUS_OK);
  fake_tick = 11ull * TICK_HZ + (TICK_HZ / 1000u) * 26u;
  CHECK(time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &mapping) == STATUS_OK);
  CHECK(mapping.uncertainty_ns >= uncertainty_at_10500); /* monotonic with age */
  CHECK(mapping.uncertainty_ns >= (uint64_t)observation.receiver_accuracy_ns);
  CHECK(mapping.uncertainty_ns < 120000u);
  CHECK(mapping.uncertainty_ns <= TIME_UTC_LOCK_UNCERTAINTY_NS);
  CHECK(mapping.mapping_state == CLOCK_MAPPING_LOCKED);
  CHECK(mapping.valid_until_local_us > 11026000ull);

  CHECK(time_get_status(&status) == STATUS_OK);
  CHECK(status.utc_valid == 1u);
  CHECK(status.utc_uncertainty_ns == mapping.uncertainty_ns);
  CHECK(status.state == TIME_QUALITY_LOCKED);
}

/* An anchor step that the disciplined rate cannot explain must not be
 * absorbed as a consistent consecutive anchor: the residual stays in the
 * published uncertainty instead of being smoothed away. */
static void test_utc_inconsistent_anchor_step_not_absorbed(void)
{
  TimeConfig config = base_config();
  GnssTimeObservation observation;
  ClockDomainMappingStatus before;
  ClockDomainMappingStatus mapping;
  uint32_t i;

  config.holdover_rate_bound_ppb = 500000u;
  reset_clock(0u);
  CHECK(systime_init(&config, fake_source) == STATUS_OK);
  for (i = 1u; i <= 9u; i++) {
    fake_tick = (uint64_t)i * TICK_HZ;
    CHECK(submit_pps(fake_tick, i) == STATUS_OK);
  }
  memset(&observation, 0, sizeof(observation));
  observation.utc_time_ns = 1700000000000000000ull;
  observation.paired_pps_tick64 = 9ull * TICK_HZ;
  observation.pps_edge_sequence = 9u;
  observation.time_epoch = 1u;
  observation.receiver_accuracy_ns = 50000u;
  observation.time_scale = TIME_SCALE_UTC;
  observation.validity_flags = GNSS_TIME_UTC_VALID | GNSS_TIME_PPS_PAIRED;
  fake_tick = 9ull * TICK_HZ;
  CHECK(time_submit_gnss_time(&observation) == STATUS_OK);
  CHECK(time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &before) == STATUS_OK);

  /* The next qualified epoch is 500 us later than a 1 s PPS step can explain
   * (20 ppm => 20 us; receiver accuracy 50 us). */
  fake_tick = 10ull * TICK_HZ;
  CHECK(submit_pps(fake_tick, 10u) == STATUS_OK);
  observation.utc_time_ns += 1000500000ull;
  observation.paired_pps_tick64 = fake_tick;
  observation.pps_edge_sequence = 10u;
  CHECK(time_submit_gnss_time(&observation) == STATUS_OK);
  CHECK(time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &mapping) == STATUS_OK);
  CHECK(mapping.mapping_epoch == before.mapping_epoch); /* smoothed, not rebuilt */
  CHECK(mapping.uncertainty_ns >= 400000u); /* 500 us step - 1/8 correction */
  CHECK(mapping.uncertainty_ns <= TIME_UTC_MAX_UNCERTAINTY_NS);
  CHECK(mapping.mapping_state == CLOCK_MAPPING_DEGRADED);
}

/* The disciplined window is only valid while PPS is fresh. Once the 2.5 s PPS
 * timeout puts the local timebase in HOLDOVER, the UTC mapping must grow again
 * at the configured free-run bound (500 ppm on the board): ~500 us per second.
 * This guards the fallback against being weakened by the fix. */
static void test_utc_holdover_uses_free_run_rate_bound(void)
{
  TimeConfig config = base_config();
  GnssTimeObservation observation;
  ClockDomainMappingStatus mapping_16;
  ClockDomainMappingStatus mapping_17;
  LocalTimebaseDisciplineStatus discipline;
  TimeServiceStatus status;
  uint32_t i;

  config.holdover_rate_bound_ppb = 500000u;
  reset_clock(0u);
  CHECK(systime_init(&config, fake_source) == STATUS_OK);
  for (i = 1u; i <= 9u; i++) {
    fake_tick = (uint64_t)i * TICK_HZ;
    CHECK(submit_pps(fake_tick, i) == STATUS_OK);
  }
  memset(&observation, 0, sizeof(observation));
  observation.utc_time_ns = 1700000000000000000ull;
  observation.paired_pps_tick64 = 9ull * TICK_HZ;
  observation.pps_edge_sequence = 9u;
  observation.time_epoch = 1u;
  observation.receiver_accuracy_ns = 50000u;
  observation.time_scale = TIME_SCALE_UTC;
  observation.validity_flags = GNSS_TIME_UTC_VALID | GNSS_TIME_PPS_PAIRED;
  fake_tick = 9ull * TICK_HZ;
  CHECK(time_submit_gnss_time(&observation) == STATUS_OK);
  for (i = 10u; i <= 13u; i++) {
    fake_tick = (uint64_t)i * TICK_HZ;
    CHECK(submit_pps(fake_tick, i) == STATUS_OK);
  }

  /* 3 s without PPS (> 2.5 s timeout): local timebase HOLDOVER and UTC
   * mapping growth reverts to the free-run bound. The mapping query advances
   * time_now(), which is what applies the PPS timeout to the discipline
   * state. */
  fake_tick = 16ull * TICK_HZ;
  CHECK(time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &mapping_16) == STATUS_OK);
  CHECK(time_get_local_discipline_status(&discipline) == STATUS_OK);
  CHECK(discipline.discipline_state == LOCAL_TIMEBASE_HOLDOVER);
  CHECK(mapping_16.mapping_state == CLOCK_MAPPING_HOLDOVER);
  CHECK(time_get_status(&status) == STATUS_OK);
  CHECK(status.state == TIME_QUALITY_HOLDOVER);
  CHECK(status.holdover_duration_us >= 2500000u);
  /* 7 s anchor age at 500 ppm: ~3.5 ms, not the ~140 us disciplined value. */
  CHECK(mapping_16.uncertainty_ns >= 50000u + 7u * 450000u);
  CHECK(mapping_16.uncertainty_ns <= 50000u + 7u * 550000u);

  fake_tick = 17ull * TICK_HZ;
  CHECK(time_get_mapping_status(CLOCK_DOMAIN_UTC_POSIX, &mapping_17) == STATUS_OK);
  CHECK(mapping_17.uncertainty_ns > mapping_16.uncertainty_ns);
  CHECK(mapping_17.uncertainty_ns - mapping_16.uncertainty_ns >= 450000u);
  CHECK(mapping_17.uncertainty_ns - mapping_16.uncertainty_ns <= 550000u);
}

int main(void)
{
  CHECK(clock_read(&(ClockInstant){0}) == STATUS_NOT_READY);

  test_monotonic_mapping();
  test_pps_lock_and_rate();
  test_pps_period_gate();
  test_pps_timeout_holdover();
  test_utc_locked();
  test_utc_tracking_tracks_qualified_consecutive_anchors();
  test_utc_disciplined_rate_while_pps_fresh();
  test_utc_inconsistent_anchor_step_not_absorbed();
  test_utc_holdover_uses_free_run_rate_bound();
  test_utc_requires_pps_pairing();
  test_utc_uncertainty_limit();
  test_external_mapping();
  test_epoch_change_is_rejected();

  CHECK(systime_stop() == STATUS_OK);
  printf("time_service host tests: %d checks, %d failures\n", checks, failures);
  return failures == 0 ? 0 : 1;
}
