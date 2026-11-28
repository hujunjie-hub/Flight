#include "unicore_frames.h"

#include <stdio.h>
#include <string.h>

uint32_t unicore_crc32(const char *text, size_t length)
{
    uint32_t crc = 0u;
    for (size_t index = 0u; index < length; ++index) {
        crc ^= (uint8_t)text[index];
        for (unsigned bit = 0u; bit < 8u; ++bit) {
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xedb88320u : 0u);
        }
    }
    return crc;
}

static void finish_frame(const char *line, char *out, size_t capacity)
{
    const uint32_t crc = unicore_crc32(line + 1, strlen(line) - 1u);
    (void)snprintf(out, capacity, "%s*%08x\r\n", line, (unsigned)crc);
}

void unicore_build_rectime(char *out, size_t capacity, uint32_t week, uint32_t tow_ms,
                           uint16_t delay_ms, double offset_s, double std_s,
                           double utc_offset_s)
{
    char line[UNICORE_FRAME_CAPACITY];
    /* The reference calendar (2026-11-28 00:49:44 UTC) is consistent with
     * week 2446 / TOW 521402000 ms and the 18 leap seconds of the capture. */
    (void)snprintf(line, sizeof(line),
                   "#RECTIMEA,97,GPS,FINE,%u,%u,18975,0,18,%u;VALID,%.12e,%.12e,%.1f,"
                   "2026,11,28,0,49,44000,VALID",
                   (unsigned)week, (unsigned)tow_ms, (unsigned)delay_ms, offset_s,
                   std_s, utc_offset_s);
    finish_frame(line, out, capacity);
}

void unicore_build_bestnav(char *out, size_t capacity, uint32_t week, uint32_t tow_ms,
                           uint16_t delay_ms, double latitude_deg, double longitude_deg,
                           double altitude_m)
{
    char line[UNICORE_FRAME_CAPACITY];
    /* 30 body fields, as required by the production parser:
     * [0] SOL_COMPUTED, [1] NARROW_INT, [2..4] lat/lon/alt, [5] undulation,
     * [6] WGS84, [7..9] position covariance (m), [14] satellites,
     * [21..22] velocity solution, [23] velocity latency (0), [25..29]
     * speed/track/vertical speed/standard deviations. */
    (void)snprintf(line, sizeof(line),
                   "#BESTNAVA,84,GPS,FINE,%u,%u,18975,0,18,%u;"
                   "SOL_COMPUTED,NARROW_INT,%.10f,%.10f,%.4f,0.0,WGS84,"
                   "1.0,1.0,1.0,0,0,0,0,20,0,0,0,0,0,0,"
                   "SOL_COMPUTED,DOPPLER_VELOCITY,0.0,0.0,0.500,45.0,0.100,0.001,0.001",
                   (unsigned)week, (unsigned)tow_ms, (unsigned)delay_ms, latitude_deg,
                   longitude_deg, altitude_m);
    finish_frame(line, out, capacity);
}

void unicore_build_pps_config(char *out, size_t capacity, int valid)
{
    /* The boolean CONFIG reply checksum is a plain XOR that includes '$'. */
    const char *body = valid
                           ? "$CONFIG,PPS,CONFIG PPS ENABLE GPS POSITIVE 500000 1000 0 0"
                           : "$CONFIG,PPS,CONFIG PPS ENABLE GPS NEGATIVE 500000 1000 0 0";
    unsigned checksum = 0u;
    for (const char *cursor = body; *cursor != '\0'; ++cursor) {
        checksum ^= (uint8_t)*cursor;
    }
    (void)snprintf(out, capacity, "%s*%02X\r\n", body, checksum & 0xffu);
}
