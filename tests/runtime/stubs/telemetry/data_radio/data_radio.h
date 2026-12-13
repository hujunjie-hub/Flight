#ifndef TEST_DATA_RADIO_H
#define TEST_DATA_RADIO_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
bool data_radio_open(void);
bool data_radio_close(void);
bool data_radio_stop(void);
size_t data_radio_read(uint8_t *buffer, size_t capacity);
bool data_radio_tx_busy(void);
size_t data_radio_write(const uint8_t *data, size_t length);
#endif
