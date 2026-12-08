#ifndef FLIGHT_MAVLINK_LOG_H
#define FLIGHT_MAVLINK_LOG_H

#include "mavlink/mavlink_frame.h"

enum {
    FLIGHT_LOG_REQUEST_LIST = 117, FLIGHT_LOG_ENTRY = 118,
    FLIGHT_LOG_REQUEST_DATA = 119, FLIGHT_LOG_DATA = 120, FLIGHT_LOG_REQUEST_END = 122,
    FLIGHT_LOG_LIST_CRC = 128, FLIGHT_LOG_ENTRY_CRC = 56,
    FLIGHT_LOG_REQUEST_DATA_CRC = 116, FLIGHT_LOG_DATA_CRC = 134, FLIGHT_LOG_END_CRC = 203,
    FLIGHT_LOG_CHUNK = 90, FLIGHT_LOG_LIST_LEN = 6, FLIGHT_LOG_REQUEST_DATA_LEN = 12,
    FLIGHT_LOG_ENTRY_LEN = 14, FLIGHT_LOG_DATA_LEN = 97, FLIGHT_LOG_END_LEN = 2
};

typedef struct {
    uint32_t offset, count;
    uint16_t first, last, id;
} FlightLogRequest;

static inline uint16_t mavlink_log_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (uint16_t)p[1] << 8);
}

static inline uint32_t mavlink_log_u32(const uint8_t *p)
{
    return mavlink_log_u16(p) | (uint32_t)mavlink_log_u16(p + 2) << 16;
}

static inline bool mavlink_log_decode(uint8_t id, const uint8_t *p, FlightLogRequest *out)
{
    unsigned target;
    *out = (FlightLogRequest){0};
    switch (id) {
    case FLIGHT_LOG_REQUEST_LIST:
        target = 4u;
        out->first = mavlink_log_u16(p);
        out->last = mavlink_log_u16(p + 2);
        if (out->first > out->last)
            return false;
        break;
    case FLIGHT_LOG_REQUEST_DATA:
        target = 10u;
        out->offset = mavlink_log_u32(p);
        out->count = mavlink_log_u32(p + 4);
        out->id = mavlink_log_u16(p + 8);
        break;
    case FLIGHT_LOG_REQUEST_END:
        target = 0u;
        break;
    default:
        return false;
    }
    return p[target] == 1u && p[target + 1u] == 1u;
}

static inline uint8_t mavlink_log_chunk_size(uint32_t size, uint32_t offset, uint32_t count)
{
    if (offset >= size)
        return 0;
    const uint32_t available = size - offset;
    const uint32_t requested = count < available ? count : available;
    return requested < FLIGHT_LOG_CHUNK ? (uint8_t)requested : FLIGHT_LOG_CHUNK;
}

#endif
