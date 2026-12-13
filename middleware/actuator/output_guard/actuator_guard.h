#ifndef ACTUATOR_GUARD_H
#define ACTUATOR_GUARD_H
#include "ports/port_api.h"
EXTERN_C_BEGIN
enum { ACTUATOR_GUARD_DISARMED, ACTUATOR_GUARD_ARMING_IDLE, ACTUATOR_GUARD_ACTIVE, ACTUATOR_GUARD_HOLD_GRACE,
       ACTUATOR_GUARD_SAFE_ACTION, ACTUATOR_GUARD_FAULT_LATCHED };
enum { ACTUATOR_DSHOT_STOP = 0u, ACTUATOR_DSHOT_MIN_THROTTLE = 48u, ACTUATOR_DSHOT_MAX_THROTTLE = 2047u };
/* All calls have one serialized owner, except permit publication. The lock
 * protects permit updates and the final check with nonblocking submission.
 * The inhibit and fault counter callbacks must also be nonblocking. */
typedef struct {
  void (*lock)(void);
  void (*unlock)(void);
  void (*inhibit)(void);
  /* Nonblocking submission under the permit lock; never wait for DMA/ISR. */
  Status (*commit)(const uint16_t commands[4], uint64_t *actual_apply_us);
  /* Nonblocking completion poll. STATUS_NOT_READY means the submitted frame is in flight. */
  Status (*poll_apply)(uint64_t *actual_apply_us);
  uint32_t (*fault_count)(void);
} ActuatorDriver;
Status actuator_guard_set_driver(const ActuatorDriver *driver);
/* Mission owner only, after a local M4 revocation failed admission. */
void actuator_guard_hold_failed_revocation(uint32_t permit_epoch);
#ifdef FLIGHT_HOST_TEST
/* Deterministic pre-commit fault injection for host regression tests only. */
void actuator_guard_test_set_before_commit_hook(void (*hook)(void));
#endif
/* Call at the 400 Hz frame boundary, independently of incoming demands. */
Status actuator_guard_frame_boundary(uint64_t now_us);
uint32_t actuator_guard_state(void);
/* Ground stop: accept a certificate that authorises a bounded ramp to zero
 * thrust, then apply it at the following frame boundaries and DISARM once zero
 * is confirmed. Returns STATUS_OK when the transaction is accepted, not when the
 * ramp has finished; poll actuator_get_commit_receipt() for
 * ACTUATOR_RECEIPT_ZERO_TARGET_APPLIED. */
Status actuator_guard_ground_stop(const GroundStopCertificate *certificate,
                                  uint64_t now_us);
/* HIL adapter support: configured per-motor thrust range in newtons. Read-only;
 * it grants no output capability and never stages or commits a demand. */
Status actuator_guard_get_thrust_limits(float min_n[4], float max_n[4]);
EXTERN_C_END
#endif
