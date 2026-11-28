/*
 * GNSS-INS-TTL-01: header.valid_until_us is the single freshness contract
 * consumed by M3/FMS; a 25 ms old GNSS candidate must be accepted and an
 * expired header must be rejected. The uncertainty bound is source-specific:
 * GNSS may carry the degraded-aiding mapping bound (1 ms) but never more, and
 * native sources keep the 100 us general bound.
 *
 * SCOPE LIMIT: this executable exercises the shared contract predicate
 * (middleware/contracts/contract_checks/algorithm_checks.h) and producer TTLs.
 * The M3 admission call site (kf_gins_ins.cpp) is read-only for this task and
 * is covered separately by the FMS suite plus a patch handover; the M3 clause
 * is therefore NOT_RUN here and marked as such in the report.
 */
#include <stdio.h>
#include <string.h>

#include "contract_checks/algorithm_checks.h"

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

static ContractHeader make_header(uint16_t source_id, uint64_t sample_us,
                                  uint64_t publish_us, uint64_t valid_until_us,
                                  uint32_t uncertainty_us, uint8_t quality)
{
  ContractHeader header;
  memset(&header, 0, sizeof(header));
  header.schema_major = CONTRACT_SCHEMA_MAJOR;
  header.schema_minor = CONTRACT_SCHEMA_MINOR;
  header.message_type = MSG_GNSS_SAMPLE;
  header.source_id = source_id;
  header.profile_id = PRODUCT_PROFILE_ID;
  header.frame_id = FRAME_WGS84_GEODETIC;
  header.boot_id = 0x1122334455667788ull;
  header.clock_domain_id = CLOCK_DOMAIN_FCU_MONOTONIC;
  header.time_epoch = 1u;
  header.timestamp_sample_us = sample_us;
  header.timestamp_publish_us = publish_us;
  header.valid_until_us = valid_until_us;
  header.event_time_uncertainty_us = uncertainty_us;
  header.timestamp_quality = quality;
  header.timestamp_flags = TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED;
  header.validity_flags = VALIDITY_PAYLOAD_VALID | VALIDITY_TIME_VALID;
  return header;
}

static void test_gnss_candidate_ttl(void)
{
  const uint64_t sample = 5000000ull;
  /* Receiver Output Delay + transport: publish 6 ms after the epoch, source
   * TTL 50 ms from the epoch. */
  const ContractHeader header =
      make_header(SOURCE_GNSS, sample, sample + 6000ull, sample + GNSS_EVENT_VALIDITY_US,
                  2u, TIMESTAMP_QUALITY_EXTERNAL_MAPPED);

  CHECK(header_valid(&header, sample + 6000ull));
  CHECK(header_valid(&header, sample + 25000ull)); /* GNSS-SAMPLE-TTL-01 case */
  CHECK(header_valid(&header, sample + GNSS_EVENT_VALIDITY_US - 1ull));
  CHECK(!header_valid(&header, sample + GNSS_EVENT_VALIDITY_US));
  CHECK(!header_valid(&header, sample + GNSS_EVENT_VALIDITY_US + 1ull));
  /* A publish time in the future is never accepted. */
  CHECK(!header_valid(&header, sample + 5000ull));
}

static void test_source_specific_uncertainty_bound(void)
{
  const uint64_t sample = 6000000ull;
  ContractHeader header;

  /* GNSS: the degraded-aiding mapping bound (1 ms) is the maximum. */
  header = make_header(SOURCE_GNSS, sample, sample + 6000ull, sample + GNSS_EVENT_VALIDITY_US,
                       GNSS_OBS_MAPPING_MAX_UNCERTAINTY_US, TIMESTAMP_QUALITY_EXTERNAL_MAPPED);
  CHECK(header_valid(&header, sample + 25000ull));
  header.event_time_uncertainty_us = GNSS_OBS_MAPPING_MAX_UNCERTAINTY_US + 1u;
  CHECK(!header_valid(&header, sample + 25000ull));

  /* Native sources keep the 100 us bound. */
  header = make_header(SOURCE_IMU, sample, sample + 1000ull, sample + IMU_EVENT_VALIDITY_US,
                       100u, TIMESTAMP_QUALITY_HARDWARE_CAPTURED);
  CHECK(header_valid(&header, sample + 2000ull));
  header.event_time_uncertainty_us = 101u;
  CHECK(!header_valid(&header, sample + 2000ull));
}

static void test_imu_ttl_unchanged(void)
{
  const uint64_t sample = 7000000ull;
  ContractHeader header = make_header(SOURCE_IMU, sample, sample + 1000ull,
                                      sample + IMU_EVENT_VALIDITY_US, 50u,
                                      TIMESTAMP_QUALITY_HARDWARE_CAPTURED);
  CHECK(header.valid_until_us == sample + 5000ull);
  CHECK(header_valid(&header, sample + 4000ull));
  CHECK(!header_valid(&header, sample + 7000ull));
}

int main(void)
{
  test_gnss_candidate_ttl();
  test_source_specific_uncertainty_bound();
  test_imu_ttl_unchanged();
  printf("GNSS-INS-TTL-01: %d checks, %d failures\n", checks, failures);
  printf("GNSS-INS-TTL-01: M3 admission clause NOT_RUN "
         "(kf_gins_ins.cpp is read-only for this task)\n");
  return failures == 0 ? 0 : 1;
}
