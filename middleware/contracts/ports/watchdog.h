#ifndef FLIGHT_WATCHDOG_H
#define FLIGHT_WATCHDOG_H

#include <stdbool.h>

/* The supervisor owns the device. True means this refresh succeeded. */
bool watchdog_keepalive(void);

#endif
