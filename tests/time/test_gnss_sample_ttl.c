/*
 * GNSS-SAMPLE-TTL-01: GNSS observation TTL must cover the receiver Output
 * Delay (F3). The mapped measurement epoch of a BESTNAV frame is already
 * 17..32 ms old on arrival (11..26 ms declared delay + ~6 ms transport at
 * 460800 baud). A 20 ms event-age TTL rejects it before M3 can consume it;
 * the source TTL must be 50 ms while IMU keeps 5 ms and the other asynchronous
 * sources keep 20 ms.
 *
 * Host-only contract test: no H723 timing or flight claim is made.
 */
#include <stdio.h>
#include <string.h>

#include "contract_checks/algorithm_checks.h"
#include "sample_normalization/sensor_sample.h"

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

/* Production default contract (sensor_gnss.c). */
extern const sensor_gnss_config_t sensor_gnss_default_config;

static sensor_status_t build_gnss(uint64_t sample_us, uint64_t arrival_us,
                                  sensor_gnss_state_t *state, GnssSample *out)
{
  sensor_context_t context;
  sensor_gnss_pvt_t pvt;

  memset(&context, 0, sizeof(context));
  context.boot_id = 0x1122334455667788ull;
  context.time_epoch = 1u;
  context.profile_id = PRODUCT_PROFILE_ID;
  context.sensor_instance_id = 4u;
  context.sequence = 1u;

  memset(&pvt, 0, sizeof(pvt));
  pvt.latitude_deg = 31.0;
  pvt.longitude_deg = 121.0;
  pvt.altitude_m = 10.0;
  pvt.fix_type = GNSS_FIX_RTK_FIXED;
  pvt.satellites = 20u;
  pvt.valid_flags = SENSOR_GNSS_PVT_POSITION_VALID | SENSOR_GNSS_PVT_VELOCITY_VALID |
                    SENSOR_GNSS_PVT_POSITION_COV_VALID | SENSOR_GNSS_PVT_VELOCITY_COV_VALID;
  for (unsigned index = 0u; index < 3u; ++index) {
    pvt.position_variance_m2[index] = 1.0f;
    pvt.velocity_variance_m2ps2[index] = 0.1f;
  }
  return sensor_gnss_build_sample(&sensor_gnss_default_config, &context, state, &pvt,
                                  sample_us, arrival_us, 1u, out);
}

static void test_source_ttl_budgets(void)
{
  CHECK(source_event_validity_us(SOURCE_IMU) == IMU_EVENT_VALIDITY_US);
  CHECK(source_event_validity_us(SOURCE_GNSS) == GNSS_EVENT_VALIDITY_US);
  CHECK(source_event_validity_us(SOURCE_BARO) == DEFAULT_EVENT_VALIDITY_US);
  CHECK(source_event_validity_us(SOURCE_MAG) == DEFAULT_EVENT_VALIDITY_US);
  CHECK(IMU_EVENT_VALIDITY_US == 5000u);
  CHECK(GNSS_EVENT_VALIDITY_US == 50000u);
  CHECK(DEFAULT_EVENT_VALIDITY_US == 20000u);
}

static void test_gnss_ttl_covers_receiver_output_delay(void)
{
  sensor_gnss_state_t state;
  GnssSample sample;
  const uint64_t sample_us = 1000000ull;

  CHECK(sensor_gnss_default_config.stale_age_us == GNSS_EVENT_VALIDITY_US);
  CHECK(sensor_gnss_default_config.max_speed_mps > 0.0);
  CHECK(sensor_gnss_default_config.max_altitude_m > 0.0);
  CHECK(sensor_gnss_default_config.max_variance_m2 > 0.0);

  /* arrival - sample = 25 ms (a 26 ms declared delay session) must be
   * delivered, not rejected as stale. */
  memset(&state, 0, sizeof(state));
  CHECK(build_gnss(sample_us, sample_us + 25000ull, &state, &sample) == SENSOR_OK);
  /* The adapter stamps these two fields after build (mapping epoch / bound);
   * no Host test can observe the process path without them. */
  sample.header.timestamp_flags |= (uint8_t)TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED;
  sample.header.event_time_uncertainty_us = 2u;
  CHECK(sample.header.timestamp_sample_us == sample_us);
  CHECK(sample.header.timestamp_publish_us == sample_us + 25000ull);
  CHECK(sample.header.valid_until_us == sample_us + GNSS_EVENT_VALIDITY_US);
  CHECK(header_valid(&sample.header, sample_us + 25000ull));
  CHECK(!header_valid(&sample.header, sample_us + GNSS_EVENT_VALIDITY_US));

  /* The exact TTL boundary is still admitted; one microsecond more is stale. */
  memset(&state, 0, sizeof(state));
  CHECK(build_gnss(sample_us, sample_us + GNSS_EVENT_VALIDITY_US, &state, &sample) ==
        SENSOR_OK);
  memset(&state, 0, sizeof(state));
  CHECK(build_gnss(sample_us, sample_us + GNSS_EVENT_VALIDITY_US + 1ull, &state,
                   &sample) == SENSOR_ERR_STALE);
}

static void test_other_sources_keep_their_ttl(void)
{
  sensor_baro_config_t config;
  sensor_context_t context;
  BarometerReading reading;
  BaroSample sample;
  const uint64_t sample_us = 2000000ull;

  memset(&config, 0, sizeof(config));
  config.p0_pa = 101325.0;
  config.variance_m2 = 1.0;
  config.calibration_version = 1u;
  memset(&context, 0, sizeof(context));
  context.boot_id = 0x1122334455667788ull;
  context.time_epoch = 1u;
  context.profile_id = PRODUCT_PROFILE_ID;
  context.sensor_instance_id = 3u;
  context.sequence = 1u;
  memset(&reading, 0, sizeof(reading));
  reading.pressure_pa = 100000.0;
  reading.temperature_c = 25.0f;

  CHECK(sensor_baro_build_sample(&config, &context, &reading, sample_us, sample_us + 1000ull,
                                 &sample) == SENSOR_OK);
  CHECK(sample.header.valid_until_us == sample_us + DEFAULT_EVENT_VALIDITY_US);
  CHECK(header_valid(&sample.header, sample_us + DEFAULT_EVENT_VALIDITY_US - 1ull));
  CHECK(!header_valid(&sample.header, sample_us + DEFAULT_EVENT_VALIDITY_US));
}

int main(void)
{
  test_source_ttl_budgets();
  test_gnss_ttl_covers_receiver_output_delay();
  test_other_sources_keep_their_ttl();
  printf("GNSS-SAMPLE-TTL-01: %d checks, %d failures\n", checks, failures);
  return failures == 0 ? 0 : 1;
}
