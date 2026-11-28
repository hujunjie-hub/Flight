#ifndef UM982_DEVICE_H
#define UM982_DEVICE_H

#include <stdbool.h>
#include <stdint.h>
#include <rtdevice.h>

rt_device_t um982_open(void);
/* Request the native navigation logs on one receiver port. The Unicore port
 * token is optional (omitted = the port the command arrived on), but naming it
 * explicitly keeps the request deterministic while the physical port number is
 * being proven on the target. Continue a partially queued request before
 * starting another TX message. */
bool um982_request_navigation_logs(rt_device_t device, const char *port, rt_size_t *offset);
bool um982_rx_losses(uint32_t *overwritten, uint32_t *errors);

#endif
