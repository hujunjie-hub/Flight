#ifndef RUNTIME_H
#define RUNTIME_H
#include "ports/port_api.h"
#include <stdbool.h>
#ifdef __cplusplus
extern "C" {
#endif
/* Starts the modules and the statically configured RT-Thread tasks. */
int runtime_start(void);
/* Requests a fail-closed stop. May be called by a Runtime task; completion
 * is then deferred to the main-thread service owner. */
Status runtime_stop(void);
/* Main-thread coordinator: retries teardown only while lifecycle is STOPPING.
 * It is a no-op while RUNNING or STOPPED and never starts/stops a flight by itself. */
Status runtime_service(void);

/* These entry points copy typed input into bounded mailboxes. Only a trusted
 * protocol adapter may call them; they do not grant authority or ARM. */
#if defined(FLIGHT_BENCH_CLOSED_LOOP) || defined(FLIGHT_HOST_SIL)
Status runtime_submit_operator(const OperatorInput *input);
#endif
Status runtime_submit_measurement(const SensorMeasurement *measurement);
/* Native safety driver input. Submit one independently timed sample per call:
 * ENERGY_STATE with an optional BATTERY_FRACTION, or GROUND_CONTACT. */
Status runtime_submit_fms_safety_observation(const ProductFmsInputExtension *observation);
#if defined(FLIGHT_M5_HOST_PLANNER) || defined(FLIGHT_GCS_SIGNING_ENABLED) || \
    defined(FLIGHT_HOST_SIL) || (defined(FLIGHT_HOST_TEST) && defined(FLIGHT_M5_SOFTWARE_TEST))
/* Trusted in-process ingress. M4 authorizes the submitted requests.
 * Commit and candidate are queued together for the same Mission cycle. */
Status runtime_submit_mission(const MissionUploadCandidate *candidate,
                              const OperationRequest *commit);
Status runtime_submit_operation_request(const OperationRequest *request);
#endif
#if defined(FLIGHT_M5_HOST_PLANNER) || defined(FLIGHT_GCS_SIGNING_ENABLED)
Status runtime_get_mission_status(MissionStatus *status);
#endif
#ifdef FLIGHT_GCS_SIGNING_ENABLED
Status runtime_get_gcs_ack(uint32_t session, uint32_t request, CommandAck *ack);
#endif
#ifdef FLIGHT_M5_HOST_PLANNER
/* In-process obstacle producer. A full slot is reported so the producer can retry. */
Status runtime_submit_obstacle_observations(const ProductObstacleObservation *observations,
                                            uint16_t count);
#endif
/* Session tuning entry point: applies a controller payload only while the FMS
 * reports DISARMED. Returns STATUS_NOT_PERMITTED while armed. */
Status runtime_apply_controller_parameters(const ProductControllerConfigPayload *payload);
/* Overlay the ground safety parameter group onto the FMS configuration before
 * the FMS is initialized. Call after the tuning journal has been restored. */
void runtime_apply_ground_safety(ProductFmsConfigPayload *payload);
typedef struct {
  uint32_t started, provisional_parameters, imu_batches, imu_rejected;
  uint32_t measurement_rejected, nav_updates, control_updates, control_rejected;
  uint32_t planning_updates, mpc_updates, queue_overruns, deadline_misses;
  /* M6 acceptance counters: every MPC job is classified by the status the
   * outer loop returned, and the covered time accumulates only for accepted
   * jobs so a fallback window can never be counted as coverage. */
  uint32_t mpc_solved, mpc_rejected;
  uint64_t mpc_covered_us;
  uint32_t event_drops, log_event_drops, sd_write_errors, sd_unmount_errors;
  uint32_t critical_event_drops, nor_io_errors;
  bool sd_recording, nor_recording;
  Status navigation_status, control_status, planning_status, last_error;
  uint64_t last_imu_us, last_navigation_us;
} RuntimeStats;
void runtime_get_stats(RuntimeStats *out);
/* Copies only; telemetry never borrows an algorithm's mutable storage. */
Status runtime_get_navigation(NavigationSnapshot *nav, NavigationCapability *cap);
Status runtime_get_fms(FmsStateSnapshot *fms, PreArmCheckResult *prearm);
/* Latest ground-station origin and home target snapshots (freshness checked by
 * the caller). Used by the mission upload to convert global waypoints. */
Status runtime_get_origin(NavigationOriginSnapshot *origin);
Status runtime_get_home(ProductHomeTargetSnapshot *home);
bool runtime_bench_inhibit_active(void);
/* Integration diagnostics, not public Port/ABI types. Snapshots are owned by
 * the runtime; the event FIFO is volatile RAM, never a durable flight log. */
typedef struct {
  uint32_t sensor_instance_id,policy_epoch,reason_code,gap_count,reject_count;
  uint16_t health_state,use_state;
} RuntimeSensorHealth;
typedef struct {
  uint64_t time_us,boot_id;
  uint32_t event_id,reason_code,authority_epoch,directive_epoch,permit_epoch;
  uint16_t source_id,reason_namespace;
  uint8_t severity;
  uint32_t time_epoch;
} RuntimeEvent;
enum {
  RUNTIME_EVENT_FMS_FAILSAFE = 1u, /* reason_code holds FMS_EVIDENCE_* bits */
  RUNTIME_EVENT_FAULT_SUMMARY = 2u, /* reason_code holds RuntimeFaultId */
  RUNTIME_EVENT_SUPERVISOR = 3u
};
enum {
  RUNTIME_SUPERVISOR_TASK_EXIT = 1u,
  RUNTIME_SUPERVISOR_CLOCK_FAILED = 2u,
  RUNTIME_SUPERVISOR_WATCHDOG_FAILED = 3u,
  RUNTIME_SUPERVISOR_HEARTBEAT_BASE = 16u /* add RuntimeOwner */
};
Status runtime_get_sensor_health(unsigned index,RuntimeSensorHealth *out);
/* Derived sensor-quality metrics published in FCU_SENSOR_METRICS. Fields whose
 * validity bit is clear are not computed on this product revision. */
typedef struct {
  uint64_t updated_us;
  uint32_t validity_mask;             /* runtime.h RUNTIME_METRIC_* bits */
  float attitude_error_deg;           /* estimator attitude 1-sigma magnitude */
  float gyro_bias_stability_dps;      /* stationary gyro variance */
  float mag_interference_gauss;       /* |B| deviation from the boot reference */
  float baro_drift_m_per_min;         /* baro-vs-INS vertical drift */
  float vibration_rms_g;              /* high-pass specific-force RMS */
} RuntimeSensorMetrics;
#define RUNTIME_METRIC_GYRO_STABILITY (1u << 0)
#define RUNTIME_METRIC_MAG_INTERFERENCE (1u << 1)
#define RUNTIME_METRIC_BARO_DRIFT (1u << 2)
#define RUNTIME_METRIC_VIBRATION (1u << 3)
/* Wire validity bit 4 is reserved for constellation totals. */
#define RUNTIME_METRIC_ATTITUDE_ERROR (1u << 5)
#define RUNTIME_METRIC_ALL_BITS 0x2Fu
Status runtime_get_sensor_metrics(RuntimeSensorMetrics *out);
void runtime_merge_sensor_metrics(const RuntimeSensorMetrics *metrics);
Status runtime_get_control(ControlCapability *cap,ControlHealth *health,ActuatorDemand *demand,
    uint32_t *reference_id);
Status runtime_take_event(RuntimeEvent *event);
#ifdef __cplusplus
}
#endif
#endif
