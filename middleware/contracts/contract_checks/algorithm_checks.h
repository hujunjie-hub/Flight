#ifndef ALGORITHM_CHECKS_H
#define ALGORITHM_CHECKS_H
#include "messages/message_ids.h"
#include "ports/port_api.h"
#include <math.h>
#include <string.h>

/* Event validity (TTL) per source, spec 05 section 11 / spec 02 TTL clause.
 * The expiry belongs to the physical event epoch, never to the consumer's
 * read time, so every producer stamps valid_until_us from these budgets and
 * every consumer compares against header.valid_until_us instead of a private
 * constant. GNSS is an EXTERNAL_MAPPED asynchronous observation: its
 * timestamp_sample_us is the receiver measurement epoch, which reaches the
 * FCU after the declared receiver Output Delay plus the serial transport
 * time. The 2026-11-28 H723 captures show Output Delay 11..26 ms and
 * ~6.3 ms at 460800 baud, hence a 50 ms budget covers the worst declared
 * event age with margin for one 10 Hz period. IMU keeps the 5 ms DRDY budget;
 * baro/mag keep 20 ms. */
#define IMU_EVENT_VALIDITY_US 5000u
#define GNSS_EVENT_VALIDITY_US 50000u
#define DEFAULT_EVENT_VALIDITY_US 20000u

/* Observation-delivery mapping uncertainty bound. Spec 05 section 8.2 says
 * the uncertainty threshold is defined per use; the UTC LOCKED 100 us bound
 * is the time-service publication gate, not the GNSS aiding gate. A degraded
 * mapping may still be delivered for non-safety-critical aiding when the
 * conservative bound stays within 1 ms (<=1 cm of along-track error at
 * 10 m/s), the mapping_epoch is current and valid_until_us is in the future.
 * The mapping state stays DEGRADED and is never reported as LOCKED; safety
 * critical consumers (origin reset, UTC stamping) keep the 100 us gate. */
#define GNSS_OBS_MAPPING_MAX_UNCERTAINTY_NS 1000000u
#define GNSS_OBS_MAPPING_MAX_UNCERTAINTY_US (GNSS_OBS_MAPPING_MAX_UNCERTAINTY_NS / 1000u)
/* The origin rebuild seeds the local navigation frame; it is a safety-critical
 * state initialization, so it keeps the UTC LOCKED bound. */
#define GNSS_ORIGIN_MAX_UNCERTAINTY_US 100u
#define BARO_BRACKET_MAX_UNCERTAINTY_US 8050u
#define POWER_BRACKET_MAX_UNCERTAINTY_US 10000u

static inline uint32_t source_event_validity_us(uint16_t source_id) {
  if (source_id == SOURCE_IMU) return IMU_EVENT_VALIDITY_US;
  if (source_id == SOURCE_GNSS) {
#if defined(FLIGHT_M3_BENCH_ALL_AIDING)
    /* Bench data-completeness profile (CR M3-BENCH-TAG-01): with full-rate
     * four-source replay the UM982 declared output delay plus transport can
     * reach ~50 ms, and a mapped-epoch observation that crosses the 50 ms TTL
     * is dropped at M2 before it can be fused. The bench profile widens only
     * this admission TTL; the mapping still carries its own 1 ms delivery
     * bound and the production contract stays at 50 ms. */
    return 200000u;
#else
    return GNSS_EVENT_VALIDITY_US;
#endif
  }
  return DEFAULT_EVENT_VALIDITY_US;
}
static inline uint32_t source_event_uncertainty_limit_us(uint16_t source_id) {
  /* Native FCU-timed samples use the 100 us general bound; only an externally
   * mapped GNSS observation may carry the degraded-aiding bound. */
#if defined(FLIGHT_M3_BENCH_ALL_AIDING)
  /* Bench four-source profile: a BMP585/BMM350 conversion whose DRDY edge
   * could not be attributed is admitted with a declared bounded receive-time
   * estimate instead of being dropped before M3 (CR M3-BENCH-ADMIT-01). The
   * production contract stays at 100 us. */
  if (source_id == SOURCE_BARO || source_id == SOURCE_MAG) return 20000u;
#endif
  return source_id == SOURCE_GNSS ? GNSS_OBS_MAPPING_MAX_UNCERTAINTY_US : 100u;
}
static inline uint64_t min_time(uint64_t a, uint64_t b) {
  return a < b ? a : b;
}
static inline int header_valid(const ContractHeader *h, uint64_t now) {
  const int power_bracket = h && h->source_id == SOURCE_PLATFORM &&
      h->message_type == MSG_PRODUCT_FMS_INPUT_EXTENSION &&
      h->timestamp_quality == TIMESTAMP_QUALITY_RECEIVE_TIME_ESTIMATED &&
      (h->timestamp_flags & TIMESTAMP_FLAG_EVENT_BRACKETED) &&
      h->event_time_uncertainty_us > 0u &&
      h->event_time_uncertainty_us <= POWER_BRACKET_MAX_UNCERTAINTY_US;
  return h && h->schema_major == CONTRACT_SCHEMA_MAJOR &&
         h->schema_minor == CONTRACT_SCHEMA_MINOR &&
         h->profile_id == PRODUCT_PROFILE_ID && h->boot_id &&
         h->clock_domain_id == CLOCK_DOMAIN_FCU_MONOTONIC &&
         (h->validity_flags & 3u) == 3u &&
         h->timestamp_sample_us <= h->timestamp_publish_us &&
         h->timestamp_publish_us <= now && now < h->valid_until_us &&
         /* F3: freshness is the producer-declared valid_until_us only; there
          * is no second private 20 ms event-age gate in consumers. The
          * uncertainty bound is source-specific (GNSS degraded aiding up to
          * 1 ms, native sources 100 us). */
         (power_bracket || h->event_time_uncertainty_us <= source_event_uncertainty_limit_us(h->source_id) ||
          (h->source_id == SOURCE_BARO &&
           h->timestamp_quality == TIMESTAMP_QUALITY_RECEIVE_TIME_ESTIMATED &&
           (h->timestamp_flags & TIMESTAMP_FLAG_EVENT_BRACKETED) &&
           h->event_time_uncertainty_us <= BARO_BRACKET_MAX_UNCERTAINTY_US)) &&
         (h->timestamp_flags & TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED) != 0 &&
#if defined(FLIGHT_M3_BENCH_ALL_AIDING)
         /* Bench profile only: a declared receive-time estimate is acceptable
          * for the slow natively-polled sources so no valid conversion is
          * dropped before M3; the 15 ms bound is carried in the header. */
         (power_bracket || (h->timestamp_quality >= TIMESTAMP_QUALITY_HARDWARE_CAPTURED &&
           h->timestamp_quality <= TIMESTAMP_QUALITY_EXTERNAL_MAPPED) ||
          (h->timestamp_quality == TIMESTAMP_QUALITY_RECEIVE_TIME_ESTIMATED &&
           (h->source_id == SOURCE_BARO || h->source_id == SOURCE_MAG)));
#else
         (power_bracket || (h->timestamp_quality >= TIMESTAMP_QUALITY_HARDWARE_CAPTURED &&
           h->timestamp_quality <= TIMESTAMP_QUALITY_EXTERNAL_MAPPED) ||
          (h->timestamp_quality == TIMESTAMP_QUALITY_RECEIVE_TIME_ESTIMATED &&
           h->source_id == SOURCE_BARO &&
           (h->timestamp_flags & TIMESTAMP_FLAG_EVENT_BRACKETED) &&
           h->event_time_uncertainty_us > 0u));
#endif
}
static inline int same_clock(const ContractHeader *a,
                                const ContractHeader *b) {
  return a->boot_id == b->boot_id && a->time_epoch == b->time_epoch;
}
static inline void algorithm_header(ContractHeader *h,
                                       const ContractHeader *base,
                                       uint16_t type, uint16_t source,
                                       uint32_t seq, uint64_t now,
                                       uint64_t expiry) {
  *h = *base;
  h->message_type = type;
  h->source_id = source;
  h->sequence = seq;
  h->source_clock_domain_id = 0;
  h->source_mapping_epoch = 0;
  h->timestamp_publish_us = now;
  h->valid_until_us = expiry;
  h->validity_flags = VALIDITY_PAYLOAD_VALID | VALIDITY_TIME_VALID;
}
static inline int finite_array(const float *v, unsigned n) {
  unsigned i;
  for (i = 0; i < n; ++i)
    if (!isfinite(v[i]))
      return 0;
  return 1;
}
static inline float clip(float x, float lo, float hi) {
  return fminf(hi, fmaxf(lo, x));
}
#endif
