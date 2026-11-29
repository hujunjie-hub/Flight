#ifndef TEST_MAVLINK_FRAME_H
#define TEST_MAVLINK_FRAME_H
#include <stddef.h>
#include <stdint.h>
#define MAVLINK_V2_MAGIC 0xfdu
#define MAVLINK_V2_HEADER_SIZE 10u
static inline uint16_t mavlink_crc_accumulate(uint16_t crc, uint8_t byte)
{
    (void)byte;
    return crc;
}
size_t wire_encode(uint32_t message_id, uint8_t crc_extra, const uint8_t *payload,
                   size_t length, uint8_t sequence, uint8_t *out, size_t capacity);
#endif
