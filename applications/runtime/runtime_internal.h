#ifndef RUNTIME_INTERNAL_H
#define RUNTIME_INTERNAL_H

#include "runtime.h"
#include "sample_normalization/sensor_sample.h"
#include <rtthread.h>

#if defined(BSP_USING_FLIGHT_DRIVERS) && \
    !defined(FLIGHT_BENCH_CLOSED_LOOP) && !defined(FLIGHT_SIM_LINK)
#define FLIGHT_NATIVE_RC_INPUT 1
#endif

typedef enum {
    RUNTIME_OWNER_SENSOR,
    RUNTIME_OWNER_MISSION,
    RUNTIME_OWNER_MPC,
    RUNTIME_OWNER_ACTUATOR,
    RUNTIME_OWNER_COMMUNICATION,
#ifdef FLIGHT_SIM_LINK
    RUNTIME_OWNER_SIM,
#endif
    RUNTIME_OWNER_COUNT
} RuntimeOwner;

enum {
    RUNTIME_SENSOR_COUNT = 4,
    RUNTIME_MEASUREMENT_CAPACITY = 8
};

/* Mission publishes this plan under the data mutex. Navigation and actuator
 * evidence come from their respective owners. */
typedef struct {
  MotionReference reference;
  PilotControlReference pilot_control_reference;
  GuidanceStatus guidance_status;
  VehicleDirective directive;
  SafetyEnvelope envelope;
  AuthorityStatus authority;
  ActuationPermit permit;
  ControlModelView model;
} ControlPlan;
typedef struct {
  ControlPlan plan;
  NavigationSnapshot nav;
  ActuatorStatus actuator;
  ActuatorCapability actuator_cap;
} ControlBundle;
typedef struct {
  struct rt_mutex mutex;
  struct rt_semaphore imu_event;
  struct rt_semaphore plan_event;
  struct rt_semaphore mpc_event;
#ifdef FLIGHT_LOGGER_ENABLE
  ImuSample log_imu;
#endif
  ContractHeader origin_candidate;
  uint32_t next_origin_id;
  EstimatorResetRequest origin_reset;
  uint8_t have_origin_reset;
  NavigationSnapshot nav;
  MagSample latest_mag;
  NavigationCapability nav_cap;
  ActuatorStatus actuator;
  ActuatorCapability actuator_cap;
  ActuatorCommitReceipt receipt;
  ControlCapability control_cap;
  ControlHealth control_health;
  NmpcFeedback nmpc_feedback;
  uint32_t control_reference_id;
  RuntimeSensorHealth sensors[RUNTIME_SENSOR_COUNT];
  RuntimeSensorMetrics metrics;
  ControlPlan control_plan;
  GroundStopCertificate ground_stop_certificate;
  ProductFmsInputExtension fms_energy;
  ProductFmsInputExtension fms_contact;
  uint32_t bundle_revision;
  uint32_t plan_revision;
  ActuatorDemand demand;
  OperatorInput operator_input;
#ifdef FLIGHT_NATIVE_RC_INPUT
  CommunicationLinkStatus rc_link;
#endif
  MissionUploadCandidate mission;
  FmsStateSnapshot fms;
  LandedStateSnapshot landed;
  PreArmCheckResult prearm;
  uint32_t fms_failsafe_evidence;
  FaultSummary fault_summary;
#if defined(FLIGHT_M5_HOST_PLANNER) || defined(FLIGHT_GCS_SIGNING_ENABLED)
  MissionStatus mission_status;
#endif
#ifdef FLIGHT_GCS_SIGNING_ENABLED
  CommandAck gcs_ack;
  struct {
    ContractHeader header;
    ProductGeofenceSnapshot fences[PRODUCT_MAX_GEOFENCE_POLYGONS];
    uint16_t count;
    bool pending;
    Status result;
  } gcs_fence;
#endif
  NavigationOriginSnapshot gcs_origin;
#ifdef FLIGHT_M5_HOST_PLANNER
  ProductObstacleObservation obstacle_observations[PRODUCT_MAX_GUIDANCE_OBSERVATIONS_PER_UPDATE];
  uint16_t obstacle_count;
#endif
  uint8_t have_operator, mission_slot_state, have_demand, bundle_ready;
} RuntimeData;

extern RuntimeData runtime_data;
#if defined(FLIGHT_INA228) && !defined(FLIGHT_SIM_LINK) && \
    (!defined(FLIGHT_HOST_TEST) || defined(FLIGHT_POWER_TASK_TEST))
void runtime_power_telemetry(uint16_t *voltage_mv, int16_t *current_ca, uint8_t *energy_state);
#endif
extern RuntimeStats runtime_stats;
#ifdef FLIGHT_GCS_SIGNING_ENABLED
bool runtime_gcs_provision_load(void);
void runtime_gcs_persistence_step(void);
#endif

int runtime_data_init(uint64_t start_us);
Status runtime_data_deinit(void);
bool runtime_data_quiesce(void);
int runtime_data_lock(rt_int32_t wait);
void runtime_data_unlock(void);
/* Claim under the runtime-data mutex; release after FMS returns. */
const MissionUploadCandidate *runtime_data_claim_mission(void);
Status runtime_data_release_mission(void);
#ifdef FLIGHT_NATIVE_RC_INPUT
void runtime_data_publish_native_rc(const OperatorInput *input,
                                    const CommunicationLinkStatus *link);
#endif
void runtime_data_mark_heartbeat(RuntimeOwner owner, uint64_t now);
uint64_t runtime_data_get_heartbeat(RuntimeOwner owner);
void runtime_data_record_event(unsigned source, unsigned ns, unsigned reason,
                              unsigned severity, uint64_t now);
void runtime_data_set_event_epochs(const FmsStateSnapshot *snapshot);
#ifdef FLIGHT_LOGGER_ENABLE
bool runtime_data_take_log_event(RuntimeEvent *event);
#endif
#ifdef FLIGHT_NOR_LOG_ENABLE
void runtime_calibration_storage_load(void);
void runtime_calibration_storage_queue(void);
void runtime_calibration_storage_step(void);
void runtime_calibration_storage_print(void);
void runtime_tuning_storage_load(uint32_t config_hash);
void runtime_tuning_storage_queue(void);
void runtime_tuning_storage_step(void);
/* 0: no local edits, 1: pending, 2: saved and verified, 3: write failed. */
unsigned runtime_tuning_storage_status(uint32_t *revision);
bool runtime_data_take_critical_event(RuntimeEvent *event);
bool runtime_nor_writes_allowed(void);
#endif
int runtime_data_header_is_current(const ContractHeader *header, uint64_t now);
/* Caller holds the runtime data mutex. */
bool runtime_data_fms_safety_observation(ProductFmsInputExtension *out, uint64_t now);
typedef enum {
    RUNTIME_FAULT_NONE = 0,
    RUNTIME_FAULT_ACTUATOR_REPORTED = 1,
    RUNTIME_FAULT_CONTROL_FAILED = 2,
    RUNTIME_FAULT_ENERGY_CRITICAL = 3,
    RUNTIME_FAULT_RC_LINK_LOST = 4,
    RUNTIME_FAULT_CONTROL_DEGRADED = 5,
    RUNTIME_FAULT_NAV_DEGRADED = 6,
    RUNTIME_FAULT_ENERGY_LOW = 7,
    RUNTIME_FAULT_RC_LINK_DEGRADED = 8
} RuntimeFaultId;
bool runtime_build_fault_summary(const FmsInputView *input, FaultSummary *summary);
unsigned runtime_data_take_requests(OperationRequest *out);
bool runtime_data_take_measurement(SensorMeasurement *out, uint64_t *admitted_at_us);
void runtime_data_controller_input(const ControlBundle *bundle,
                                   const ActuatorCommitReceipt *receipt,
                                   ControllerInput *input, uint64_t now);

static inline uint64_t runtime_now_us(void)
{
    uint64_t now = 0u;
    (void)clock_now_us(&now);
    return now;
}

int runtime_prepare_start(void);
void runtime_cancel_start(void);
int runtime_start_cancelled(void);
int runtime_mark_running(void);
int runtime_initialize(void);
/* ISR-safe. Publishes stop without joining tasks or releasing resources. */
void runtime_request_stop(void);
void runtime_record_shutdown_fault(unsigned reason, uint64_t now);
#ifdef FLIGHT_NOR_LOG_ENABLE
bool runtime_read_shutdown_fault(RuntimeEvent *event);
bool runtime_clear_shutdown_fault(void);
#endif
/* The startup owner calls this after cancelling initialization. */
Status runtime_rollback_start(void);
int runtime_shutdown_pending(void);
int runtime_running(void);
/* The single NMPC owner may reserve only a bounded interval from auxiliary M3 replay. */
void runtime_set_mpc_replay_window(uint64_t end_us);
bool runtime_mpc_replay_window_active(uint64_t now_us);
bool runtime_planning_replay_window_active(void);
/* Keep storage retry waits interruptible by the normal Runtime stop flag. */
static inline void runtime_delay_while_running(uint32_t delay_ms)
{
    while (delay_ms && runtime_running()) {
        const uint32_t slice = delay_ms > 50u ? 50u : delay_ms;
        rt_thread_mdelay(slice);
        delay_ms -= slice;
    }
}
int task_manager_can_start(void);
int task_manager_unexpected_exit(void);
Status task_manager_stop(void);
#ifdef FLIGHT_RUNTIME_TARGET_VALIDATION
void task_manager_target_validation_reset(void);
void task_manager_target_validation_get(rt_uint32_t *total,
                                        rt_uint32_t *idle,
                                        rt_uint32_t *non_idle,
                                        rt_uint32_t *expected);
#endif
Status task_sensor_prepare(const sensor_imu_config_t *imu,
                           const ProductEstimatorConfigPayload *estimator,
                           const ClockInstant *clock);
Status runtime_calibration_init(sensor_imu_config_t *imu);
Status runtime_parameters_init(const ProductControllerConfigPayload *defaults);
bool runtime_set_tuning_parameter(unsigned index, float value);
bool runtime_calibration_mag_ready(void);

#if defined(FLIGHT_BENCH_MOUNT_ALIGN)
/* Bench-only measured mounting alignment (env FLIGHT_BENCH_MOUNT_ALIGN=1; see
 * work/audit-closedloop/mount-align.md). The IMU fast task calls this for every
 * decoded sample before estimator_push_imu(). It returns true for every sample
 * that was decoded before the measured rotation was installed (the whole
 * stationary window, including the sample that completes it); the caller then
 * withholds that sample from the estimator, so static alignment never
 * initialises on un-aligned (inverted) specific force. Once the rotation is
 * installed the hook returns false forever; on rejection identity is kept
 * (fail-closed), a warning is logged, and false is returned from then on. */
bool runtime_calibration_bench_align_feed(const ImuSample *sample);
/* Replace the measured bench base rotation. runtime_refresh_calibration()
 * composes the level trim on top of it (trim * bench * base), so CAL_*
 * parameter-store updates can never overwrite it. Finite orthonormal input,
 * thread context only. */
void runtime_calibration_set_bench_rotation(const float rotation[3][3]);
#endif

#endif
