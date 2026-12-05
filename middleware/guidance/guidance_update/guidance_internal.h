/*
 * M5 Guidance: minimum-jerk reference generation, preview resampling,
 * dynamics/geofence/time validation and the READY/ACTIVE reference lifecycle.
 *
 * The default image uses obstacle source NONE. The optional planner builds a
 * rolling map and validates avoidance previews before handing them to M6.
 */
#ifndef GUIDANCE_INTERNAL_H
#define GUIDANCE_INTERNAL_H

#include "ports/port_api.h"
#include "messages/message_ids.h"
#include "geofence_geometry/geofence_geometry.h"

#define GUIDANCE_PREVIEW_US PRODUCT_PREVIEW_STEP_US
#define GUIDANCE_PREVIEW_POINTS PRODUCT_PREVIEW_COUNT
#define GUIDANCE_REF_TTL_US 200000u
#define GUIDANCE_VALIDATE_SUBSAMPLES 8u
#define GUIDANCE_TIME_BIN_US 200000u
#define GUIDANCE_MAX_TIME_BINS 31u
#define GUIDANCE_MAX_DURATION_US (GUIDANCE_TIME_BIN_US * GUIDANCE_MAX_TIME_BINS)
#define GUIDANCE_MAX_DURATION_S ((float)GUIDANCE_MAX_DURATION_US * 1e-6f)
CONTRACT_STATIC_ASSERT(GUIDANCE_MAX_DURATION_US == 6200000u,
                       "M5 planning horizon must remain 6.2 seconds");
/* FMAT-0008: a landing reference that stops exactly on the Home plane hovers
 * above the landing surface whenever the vertical estimate drifted, so the land
 * detector could never confirm LANDED. Both landing builders descend through
 * the plane by this bounded probe; the ground contact model stops the airframe. */
#define GUIDANCE_LANDING_PROBE_M 0.25f
/* The native FMT-SIM acceptance checks the complete final 0.50 m band;
 * cap approach descent there at 0.40 m/s before entering the tighter brake band. */
#define GUIDANCE_LANDING_CAPTURE_HEIGHT_M 0.50f
#define GUIDANCE_LANDING_APPROACH_MAX_VERTICAL_SPEED_MPS 0.40f
/* FMS LandDetector requires |vertical speed| <= 0.15 m/s; keep the final
 * 0.20 m reference at 0.12 m/s to leave tracking margin. */
#define GUIDANCE_LANDING_MAX_VERTICAL_SPEED_MPS 0.12f
/* The Host/SIL contact oracle asserts physical contact within 6 cm. */
#define GUIDANCE_LANDING_CONTACT_HEIGHT_M 0.06f
/* M5 completes horizontal alignment and braking before starting the final
 * vertical descent. The 0.15 m/s target leaves margin to M4's 0.20 m/s
 * ground-stability limit and is shared by the contact-hold handoff. */
#define GUIDANCE_LANDING_APPROACH_MAX_HORIZONTAL_ERROR_M 0.15f
#define GUIDANCE_LANDING_FINAL_MAX_HORIZONTAL_ERROR_M 0.30f
#define GUIDANCE_LANDING_APPROACH_MAX_HORIZONTAL_SPEED_MPS 0.15f
/* A corroborated contact observation (ground-contact evidence plus the vehicle
 * at or below the Home plane) stops horizontal pursuit immediately. The bound
 * only rejects a clearly invalid hint on a still-flying airframe; it is not an
 * acceptance gate, and M4 alone still decides LANDED and DISARM. */
#define GUIDANCE_LANDING_CONTACT_HOLD_MAX_HORIZONTAL_SPEED_MPS 0.60f
#define GUIDANCE_LANDING_CONTACT_HOLD_MAX_VERTICAL_SPEED_MPS 0.30f
/* Start the final low-speed brake band before entering contact range. */
#define GUIDANCE_LANDING_BRAKE_HEIGHT_M 0.20f
/* Margin for M6's 20 ms float-boundary reconstruction of the landing curve. */
#define GUIDANCE_PREVIEW_JERK_MARGIN 0.75f
/* After reaching the Home plane at zero vertical speed, M5 executes one bounded
 * 4 s rest-to-rest probe below it. This remains inside the 6.2 s planning horizon. */
#define GUIDANCE_LANDING_PROBE_DURATION_S 4.0f
/* Retained as a conservative per-update descent increment for future consumers. */
#define GUIDANCE_LANDING_STEP_M 0.03f
#define GUIDANCE_MAX_DURATION_ATTEMPTS 16u
#define GUIDANCE_VALIDATION_WORK_UNITS 256u
#define GUIDANCE_VALIDATION_MAX_DEPTH 5u

#define GUIDANCE_MIN_JERK_MAX_SEGMENTS 8u
#define GUIDANCE_MIN_JERK_MAX_VARIABLES (2u * (GUIDANCE_MIN_JERK_MAX_SEGMENTS - 1u))

/* GuidanceFeasibility.violated_constraint_id (02 §4) */
enum {
  GUIDANCE_PLAN_CONSTRAINT_NONE = 0,
  GUIDANCE_PLAN_CONSTRAINT_DYNAMICS = 1,
  GUIDANCE_PLAN_CONSTRAINT_SPEED = 2,
  GUIDANCE_PLAN_CONSTRAINT_ACCELERATION = 3,
  GUIDANCE_PLAN_CONSTRAINT_JERK = 4,
  GUIDANCE_PLAN_CONSTRAINT_TILT = 5,
  GUIDANCE_PLAN_CONSTRAINT_THRUST = 6,
  GUIDANCE_PLAN_CONSTRAINT_GEOFENCE = 7,
  GUIDANCE_PLAN_CONSTRAINT_COLLISION = 8,
  GUIDANCE_PLAN_CONSTRAINT_TIME = 9,
  GUIDANCE_PLAN_CONSTRAINT_CAPACITY = 10
};

/* GuidanceReasonCode subset used by M5 (02 §9). */
#define GUIDANCE_PLAN_REASON_NONE 0x0000u
#define GUIDANCE_PLAN_REASON_INPUT_STALE 0x0601u
#define GUIDANCE_PLAN_REASON_EPOCH_MISMATCH 0x0602u
#define GUIDANCE_PLAN_REASON_OBSTACLE_INVALID 0x0604u
#define GUIDANCE_PLAN_REASON_OBSTACLE_UNKNOWN 0x0605u
#define GUIDANCE_PLAN_REASON_GEOFENCE_INVALID 0x0606u
#define GUIDANCE_PLAN_REASON_GEOFENCE_VIOLATION 0x0607u
#define GUIDANCE_PLAN_REASON_CLEARANCE_UNPROVEN 0x060Au
#define GUIDANCE_PLAN_REASON_BUDGET_EXCEEDED 0x060Cu
#define GUIDANCE_PLAN_REASON_NUMERIC 0x060Du
#define GUIDANCE_PLAN_REASON_ENVELOPE_INVALID 0x060Eu
#define GUIDANCE_PLAN_REASON_REFERENCE_EXPIRED 0x060Fu

typedef struct {
  double c[6]; /* retain boundary accuracy when reconstructing 20 ms intervals */
} GuidanceQuintic;

/*
 * Caller-owned fixed workspace for the optional minimum-jerk kernel.
 * H723/NONE does not instantiate this object. H is stored as three lower
 * off-diagonals plus the diagonal (block-tridiagonal, scalar bandwidth 3).
 */
typedef struct {
  double hessian[GUIDANCE_MIN_JERK_MAX_VARIABLES][4];
  double gradient[GUIDANCE_MIN_JERK_MAX_VARIABLES];
  double solution[GUIDANCE_MIN_JERK_MAX_VARIABLES];
  double trial[4];
  double plus[4];
  double knot_velocity[GUIDANCE_MIN_JERK_MAX_SEGMENTS + 1u];
  double knot_acceleration[GUIDANCE_MIN_JERK_MAX_SEGMENTS + 1u];
  uint8_t active_local[4];
  uint8_t global_index[4];
  GuidanceQuintic candidate[GUIDANCE_MIN_JERK_MAX_SEGMENTS][3];
} GuidanceMinimumJerkWorkspace;
CONTRACT_STATIC_ASSERT(sizeof(GuidanceMinimumJerkWorkspace) <= 2304u,
                       "M5 minimum-jerk workspace exceeds fixed memory budget");

typedef struct {
  uint8_t valid;
  uint16_t kind;             /* GuidanceReferenceKind */
  uint32_t authority_epoch;
  uint32_t directive_epoch;
  uint32_t envelope_epoch;
  uint32_t state_epoch;
  uint32_t origin_id;
  uint64_t boot_id;
  uint32_t time_epoch;
  uint32_t mission_epoch;
  uint32_t current_item_id;
  uint64_t execution_token;
  float target_ned[3];
  float target_yaw_rad;
} GuidanceRefContext;

typedef struct {
  uint8_t initialized;
  ProductGuidanceConfig config;
  GuidanceRefContext ctx;
  uint32_t ref_id;
  uint32_t ref_epoch;
  uint32_t id_next;
  uint32_t epoch_next;
  uint8_t active;
  ModuleHealth health;
  uint32_t reject_count;
  uint32_t validation_failures;
  uint64_t last_state_time_us;
  uint64_t last_evaluation_time_us;
  uint64_t plan_start_us;
  float plan_duration_s;
  GuidanceQuintic plan[4];          /* N/E/D and unwrapped yaw */
  uint8_t plan_valid;
#ifdef FLIGHT_M5_HOST_PLANNER
  uint8_t avoidance_leg_active;
  float avoidance_leg_goal[3];
#endif
  uint8_t landing_stage;
  uint8_t landing_hold;
  float hold_position_ned_m[3];
  float hold_yaw_rad;
  uint8_t pilot_valid;
  float pilot_yaw_rad;
  float pilot_height_up_m;
  float pilot_vertical_up_mps;
  uint32_t sequence;
  uint32_t violation_offset_us;
} GuidanceState;

void guidance_quintic_solve(float p0, float v0, float a0, float pf, float tf, GuidanceQuintic *q);
float guidance_quintic_eval(const GuidanceQuintic *q, float t, uint8_t derivative);
float guidance_quintic_jerk(const GuidanceQuintic *q, float t);
void guidance_quintic_boundary(float p0, float v0, float a0, float p1, float v1, float a1,
                          float duration, GuidanceQuintic *out);
uint8_t guidance_minimum_jerk_optimize(
    const float knot_position[GUIDANCE_MIN_JERK_MAX_SEGMENTS + 1u][3],
    const float segment_duration_s[GUIDANCE_MIN_JERK_MAX_SEGMENTS],
    uint8_t segment_count,
    const float start_velocity[3], const float start_acceleration[3],
    const float end_velocity[3], const float end_acceleration[3],
    GuidanceMinimumJerkWorkspace *workspace,
    GuidanceQuintic output[GUIDANCE_MIN_JERK_MAX_SEGMENTS][3],
    double *initial_cost, double *optimized_cost);
uint8_t guidance_quintic_bounds(const GuidanceQuintic *q, float t0, float t1, uint8_t derivative,
                           float *lower, float *upper);
uint8_t guidance_validate_reference(const GuidanceInput *in, const ProductGuidanceConfig *config,
                                const MotionReference *ref, uint16_t *reason,
                                uint16_t *constraint, uint32_t *violation_offset_us);
uint8_t guidance_curve_dynamics(const GuidanceQuintic q[4], float t0, float t1,
                           const SafetyEnvelope *envelope,
                           const ProductGuidanceConfig *config, uint16_t *constraint);
uint8_t guidance_landing_speed_ok(const GuidanceInput *in, const GuidanceQuintic *down,
                                   float t0, float t1);
uint8_t guidance_has_landing_plane(const GuidanceInput *in);
uint8_t guidance_plan_fences(const GuidanceInput *in, const ProductGuidanceConfig *config,
                         const GuidanceQuintic q[4], float duration);
uint8_t guidance_header_ok(const ContractHeader *h, const ContractHeader *nav, uint16_t type, uint64_t now);
uint64_t guidance_deadline(const GuidanceInput *in, uint16_t kind);
Status guidance_prepare_input(const GuidanceInput *in, const GuidanceState *state, uint16_t kind);
uint8_t guidance_home_ok(const GuidanceInput *in);
uint8_t guidance_handoff_acceleration(const GuidanceState *state, const GuidanceInput *in,
                                       const GuidanceRefContext *next, float acceleration[3]);
Status guidance_build_trajectory(GuidanceState *state, const GuidanceInput *in, GuidanceOutput *out,
                             const float *handoff_acceleration, uint16_t *reason, uint16_t *constraint);
Status guidance_build_pilot(GuidanceState *state, const GuidanceInput *in, GuidanceOutput *out);
Status guidance_build_vertical_land(GuidanceState *state, const GuidanceInput *in, GuidanceOutput *out,
                                    const float *handoff_acceleration, uint16_t *reason,
                                    uint16_t *constraint);
void guidance_publish_header(const GuidanceInput *in, GuidanceState *state, ContractHeader *header,
                          uint16_t type, uint16_t kind);
void guidance_fill_trajectory_identity(const GuidanceState *state, MotionReference *reference);
#ifdef FLIGHT_M5_HOST_PLANNER
void guidance_rebind_reference(GuidanceState *state);
void m5_advanced_reset(void);
void m5_advanced_update_map(const ProductGuidanceConfig *config, const GuidanceInput *input);
uint64_t m5_advanced_deadline(const GuidanceState *state, const GuidanceInput *input,
                              uint16_t *reason, uint16_t *constraint);
Status m5_advanced_verify_reference(GuidanceState *state, const GuidanceInput *input,
                                    MotionReference *reference, uint64_t deadline,
                                    uint16_t *reason, uint16_t *constraint);
uint8_t m5_advanced_detour_running(const GuidanceState *state, const GuidanceInput *input);
uint8_t m5_advanced_detour_bound(const GuidanceState *state);
Status m5_advanced_trajectory(GuidanceState *state, const GuidanceInput *input,
                              const float goal[3], float yaw, MotionReference *reference,
                              uint64_t deadline, uint16_t *reason, uint16_t *constraint);
#endif
void guidance_quintic_hermite_eval(float p0, float v0, float a0, float p1, float v1, float a1,
                              float h, float s, float *p, float *v);
float guidance_wrap_pi(float angle);
float guidance_yaw_from_quat(const float q_wxyz[4]);
void guidance_quat_from_rpy(float roll, float pitch, float yaw, float q_wxyz[4]);

uint8_t guidance_geofence_point_ok(const ProductGeofenceSnapshot *fences, uint16_t count,
                              const float p_ned[3], float home_down_m);

#endif /* GUIDANCE_INTERNAL_H */
