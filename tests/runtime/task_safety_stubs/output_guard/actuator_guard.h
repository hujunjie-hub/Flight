#ifndef TEST_TASK_SAFETY_ACTUATOR_GUARD_H
#define TEST_TASK_SAFETY_ACTUATOR_GUARD_H
#include "runtime_internal.h"
Status actuator_stop(void);
Status actuator_guard_ground_stop(const GroundStopCertificate *certificate,
                                  uint64_t now_us);
Status actuator_apply(const ActuatorDemand *demand, const ActuationPermit *permit,
                      ActuatorStatus *status);
Status actuator_guard_frame_boundary(uint64_t now_us);
Status actuator_poll(uint64_t now_us, ActuatorStatus *status);
Status actuator_get_capability(ActuatorCapability *capability);
Status actuator_get_commit_receipt(ActuatorCommitReceipt *receipt);
#endif
