#ifndef PG7_LED_H
#define PG7_LED_H

#include <stdint.h>

typedef enum {
    PG7_LED_OFF,
    PG7_LED_SLOW_FLASH,
    PG7_LED_DOUBLE_FLASH,
    PG7_LED_FAST_FLASH,
} Pg7LedPattern;

/* Owned by one task. Update from a monotonic clock without waiting. */
void pg7_led_init(void);
void pg7_led_update(Pg7LedPattern pattern, uint64_t now_us);

#endif
