#ifndef ACTUATOR_DEVICE_H
#define ACTUATOR_DEVICE_H

#include "base_types/common_base.h"

Status actuator_device_start(void);
Status actuator_device_close(void);
Status actuator_device_inhibit_checked(void);
void actuator_device_inhibit(void);
uint32_t actuator_device_faults(void);
Status actuator_device_commit(const uint16_t commands[4], uint64_t *actual_apply_us);
/* Nonblocking poll: STATUS_NOT_READY while the submitted DShot frame is in flight. */
Status actuator_device_poll_apply(uint64_t *actual_apply_us);

#ifdef FLIGHT_BENCH_DSHOT_STOP_WAVEFORM
void actuator_device_bench_waveform_step(void);
#endif
#ifdef FLIGHT_BENCH_DSHOT_REAL_ADAPTER
#include <stdbool.h>
bool flight_bench_dshot_output_active(void);
#endif

#endif
