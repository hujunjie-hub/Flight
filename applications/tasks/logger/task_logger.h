#ifndef TASK_LOGGER_H
#define TASK_LOGGER_H

#include <stdint.h>

/* Free KiB on the mounted SD card, or UINT32_MAX when the logger has not
 * measured it (card absent or not mounted). */
uint32_t task_logger_free_kib(void);

#endif
