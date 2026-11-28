/* Unicore ASCII frame builder for the GNSS Host tests.
 *
 * The frames reproduce the 2026-11-28 H723 bench captures: GPS week 2446,
 * TOW 521402000 ms, receiver Output Delay 11..26 ms, GPS-UTC 18 leap seconds.
 * CRC32 is the same reflected 0xEDB88320 polynomial the production parser
 * uses, computed over the bytes after '#' / '$' through before '*'. The
 * RECTIME calendar fields therefore belong to that single reference epoch;
 * callers that change week/TOW get a structurally valid but epoch-mismatched
 * log, which the production cross-check rejects on purpose.
 */
#ifndef UNICORE_FRAMES_H
#define UNICORE_FRAMES_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define UNICORE_FRAME_CAPACITY 768u
/* Bench reference epoch: GPS week/TOW and the matching UTC calendar. */
#define UNICORE_REF_WEEK 2446u
#define UNICORE_REF_TOW_MS 521402000u

uint32_t unicore_crc32(const char *text, size_t length);

/* acc = ceil(3 * std * 1e9 + 1000) ns, as parsed from the log. */
void unicore_build_rectime(char *out, size_t capacity, uint32_t week, uint32_t tow_ms,
                           uint16_t delay_ms, double offset_s, double std_s,
                           double utc_offset_s);
void unicore_build_bestnav(char *out, size_t capacity, uint32_t week, uint32_t tow_ms,
                           uint16_t delay_ms, double latitude_deg, double longitude_deg,
                           double altitude_m);
/* 1 -> receiver PPS configuration matches the product (POSITIVE, 0.5 s width);
 * 0 -> NEGATIVE polarity, which must invalidate the epoch pairing. */
void unicore_build_pps_config(char *out, size_t capacity, int valid);

#ifdef __cplusplus
}
#endif

#endif /* UNICORE_FRAMES_H */
