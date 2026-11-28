/* Host transport double for the GNSS adapter tests.
 *
 * The tests drive the real sensor_gnss.c / um982.c / unicore_ascii.c code
 * through the public rt_device read path: frames are queued here and consumed
 * by sensor_gnss_poll() exactly like the DMA receive path on target. No HAL,
 * RTOS or UART hardware is involved. */
#ifndef GNSS_HOST_STUBS_H
#define GNSS_HOST_STUBS_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Drop any queued bytes and command bookkeeping. */
void gnss_host_uart_reset(void);
/* Queue one complete ASCII log line (NUL-terminated; CR/LF included by the
 * caller). The queue is bounded; overflow aborts the test through assert. */
void gnss_host_uart_push(const char *frame);
/* Number of write transactions observed on the GNSS UART (log requests and
 * RTCM bytes); used to prove the request path stays bounded. */
unsigned gnss_host_uart_writes(void);
/* Make rt_device_control(RT_SERIAL_CTRL_GET_CONFIG) succeed/fail. */
void gnss_host_uart_set_config_ok(int ok);

#ifdef __cplusplus
}
#endif

#endif /* GNSS_HOST_STUBS_H */
