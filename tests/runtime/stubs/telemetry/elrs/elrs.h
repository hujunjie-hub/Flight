#ifndef TEST_ELRS_H
#define TEST_ELRS_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
bool elrs_open(void);
size_t elrs_read(uint8_t *buffer, size_t capacity);
uint32_t elrs_poll_channels(uint16_t out_channels[16], uint8_t *out_link_quality);
bool elrs_send_bind(void);
#endif
