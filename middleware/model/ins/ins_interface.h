#ifndef INS_INTERFACE_H
#define INS_INTERFACE_H
#include <stdbool.h>
#include "ports/port_api.h"
EXTERN_C_BEGIN
/* Optional event drain; reset events never replace the new snapshot epochs. */
Status ins_take_reset_event(StateResetEvent *event);
void ins_sim_config(ProductEstimatorConfig *config);
/* Enable before the owner starts. Runtime meters shadow work in a 400 us /
 * 5 ms server; each indivisible numerical step still needs target WCET proof. */
Status ins_set_replay_budget(uint32_t budget_us, uint32_t period_us);
/* Serialized owner only. Follow a successful propagation with an update before
 * copying the snapshot and capability together for the control loop. */
Status ins_push_imu_for_update(const ImuSample *sample);
/* Only the navigation owner may supply the timestamp of a Runtime FIFO entry. */
Status ins_push_queued_measurement(const SensorMeasurement *sample, uint64_t admitted_at_us);
/* Serialized M3 owner query. Unchanged evidence needs no copy or clock read. */
Status ins_get_new_sensor_consistency(uint32_t sensor_instance_id, uint32_t previous_sequence,
                                      SensorConsistencyEvidence *output);
/* The navigation owner may defer auxiliary work for one update when the
 * scheduler reserves a control window. Both outputs come from that update. */
Status ins_update_control_state(uint64_t now_us, bool defer_aiding,
                                NavigationSnapshot *snapshot, NavigationCapability *capability);
/* Serialized M3-owner query. A late first position fix is staged, not fused
 * into an unanchored local frame. M4 must authorize the origin rebuild. */
Status ins_get_pending_origin(ContractHeader *candidate,uint32_t *next_origin_id);
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_HOST_TEST)
/* Serialized Host owner entry for an M4-authorized ground reinitialization. */
Status ins_model_recover_host_gnss_disagreement(const EstimatorResetRequest *request,
                                                uint32_t state_epoch, uint32_t origin_id);
#endif
EXTERN_C_END
#endif
