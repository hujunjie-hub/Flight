#ifdef FLIGHT_M5_HOST_PLANNER

#include <math.h>
#include <string.h>
#include "trajectory_planning/m5_path_smoother.h"
#include "trajectory_planning/m5_trajectory_safety.h"

/* The Mission task owns the map, the cached path and all planning workspaces. */
static struct {
  M5LocalMap map;
  M5AstarWorkspace search;
  M5AstarPath path;
  M5TimeScaledPath timed_path;
  GuidanceMinimumJerkWorkspace optimizer;
  M5SmoothedTrajectory trajectory;
  M5TrajectorySafetyWorkspace safety;
  uint64_t start_us;
  uint32_t reference_epoch;
} planner;

void m5_advanced_reset(void)
{
  planner.map.initialized = 0u;
  planner.reference_epoch = 0u;
}

void m5_advanced_update_map(const ProductGuidanceConfig *config, const GuidanceInput *in)
{
  const ProductGuidanceConfigPayload *p = &config->payload;
  M5LocalMap *map = &planner.map;
  const NavigationSnapshot *nav = in->navigation;
  const uint64_t now = in->evaluation_time_us;
  if (p->obstacle_source_mode == 0u) return;
  if (!map->initialized || !map->valid || map->origin_id != nav->origin_id ||
      map->state_epoch != nav->state_epoch || map->boot_id != nav->header.boot_id ||
      map->time_epoch != nav->header.time_epoch) {
    map->initialized = 0u;
    if (in->observation_count == 0u ||
        m5_local_map_init(map, nav, now, p->vehicle_radius_m, p->clearance_margin_m,
                          p->uncertainty_inflation_factor,
                          p->max_dynamic_prediction_us) != STATUS_OK)
      return;
  }
  (void)m5_local_map_ingest(map, nav, in->observations, in->observation_count, now);
}

static uint64_t planner_now(void *context)
{
  (void)context;
  uint64_t now;
  return clock_now_us(&now) == STATUS_OK ? now : UINT64_MAX;
}

static void build_goal_hold(const M5AstarRequest *request)
{
  M5SmoothedTrajectory *curve = &planner.trajectory;
  float duration_s = 0.4f;
  memset(curve, 0, sizeof(*curve));
  curve->segment_count = 1u;
  curve->total_duration_us = curve->segment_duration_us[0] = 400000u;
  for (unsigned i = 0u; i < 3u; ++i) {
    const float p = request->start_position_ned_m[i];
    guidance_quintic_boundary(p, request->start_velocity_ned_mps[i],
        request->start_acceleration_ned_mps2[i], p, 0.0f, 0.0f, duration_s,
        &curve->position[0][i]);
  }
  guidance_quintic_boundary(request->start_yaw_rad, 0.0f, 0.0f,
      request->start_yaw_rad, 0.0f, 0.0f, duration_s, &curve->yaw[0]);
}

static M5PlannerResult build_candidate(const GuidanceState *s, const GuidanceInput *in,
                                        const float goal[3], float yaw, uint64_t deadline)
{
  const NavStateCore *nav = &in->navigation->core;
  float arrival_radius = GUIDANCE_LANDING_APPROACH_MAX_HORIZONTAL_ERROR_M;
  if (in->directive->operation_code == PRODUCT_OP_MISSION) {
    const AuthorizedMissionSnapshot *mission = in->authorized_mission;
    arrival_radius = mission->mission.waypoints[mission->current_item_index].acceptance_radius_m;
  }
  /* The detour can stop at a nearby lattice point. A continuous reference
   * then closes the gap, and M4 still checks the authorized acceptance. */
  const float *p = nav->position_ned_m;
  const float distance = hypotf(hypotf(goal[0] - p[0], goal[1] - p[1]), goal[2] - p[2]);
  const float cell_half_diagonal = 0.8660254f * M5_MAP_CELL_SIZE_M;
  arrival_radius = fmaxf(arrival_radius, fminf(cell_half_diagonal, 0.5f * distance));
  M5AstarRequest request = {
    .map = &planner.map, .navigation = in->navigation, .guidance_config = &s->config,
    .safety_envelope = in->safety_envelope, .goal_yaw_rad = yaw,
    .acceptance_radius_m = arrival_radius, .terminal_speed_max_mps = 0.0f,
    .yaw_tolerance_rad = 0.2f, .evaluation_time_us = in->evaluation_time_us,
    .planning_deadline_monotonic_us = deadline, .monotonic_now = planner_now, .rolling_preview = 1u,
    .start_yaw_rad = guidance_yaw_from_quat(nav->q_nb_wxyz),
  };
  memcpy(request.start_position_ned_m, nav->position_ned_m, sizeof(request.start_position_ned_m));
  memcpy(request.start_velocity_ned_mps, nav->velocity_ned_mps, sizeof(request.start_velocity_ned_mps));
  memcpy(request.start_acceleration_ned_mps2, nav->acceleration_ned_mps2,
         sizeof(request.start_acceleration_ned_mps2));
  memcpy(request.goal_position_ned_m, goal, sizeof(request.goal_position_ned_m));

  M5AstarStats stats;
  M5PlannerResult result = m5_kinodynamic_astar_plan(&request, &planner.search, &planner.path, &stats);
  if (result != M5_PLANNER_OK) return result;
  if (planner.path.segment_count == 0u) {
    build_goal_hold(&request);
  } else {
    /* Retime with rest-to-rest knots before proposing a smooth curve. Keep
     * the full time-indexed path when a moving track affects the search. */
    for (unsigned i = 1u; i < planner.path.segment_count; ++i)
      memset(planner.path.velocity_ned_mps[i], 0, sizeof(planner.path.velocity_ned_mps[i]));
    const uint8_t can_stop_early = !m5_local_map_has_tracks(&planner.map);
    for (;;) {
      const M5TimeScalerResult timing = m5_time_scaler_build(&planner.path, &s->config, in->safety_envelope,
              in->navigation, in->evaluation_time_us, &planner.timed_path);
      if (timing == M5_TIME_SCALER_OK) break;
      if (timing != M5_TIME_SCALER_CAPACITY_EXCEEDED || !can_stop_early ||
          planner.path.segment_count == 1u)
        return M5_PLANNER_TRAJECTORY_REJECTED;
      if (planner_now(NULL) >= deadline) return M5_PLANNER_DEADLINE_MISSED;
      /* Stop at an intermediate knot when the full detour cannot fit one
       * planning window. The original target stays active for the next leg. */
      --planner.path.segment_count;
      planner.path.total_cost_s = (float)planner.path.offset_us[planner.path.segment_count] * 1e-6f;
    }
    if (planner_now(NULL) >= deadline) return M5_PLANNER_DEADLINE_MISSED;
    const M5SmootherResult smooth = m5_path_smoother_build(&planner.timed_path,
        &planner.map, in->navigation, in->evaluation_time_us,
        &planner.optimizer, &planner.trajectory);
    if (smooth != M5_SMOOTHER_OK && smooth != M5_SMOOTHER_FALLBACK)
      return M5_PLANNER_TRAJECTORY_REJECTED;
  }
  planner.start_us = in->control_time_us;
  return planner_now(NULL) < deadline ? M5_PLANNER_OK : M5_PLANNER_DEADLINE_MISSED;
}

static void sample_preview(const GuidanceState *s, const GuidanceInput *in, MotionReference *reference)
{
  const M5SmoothedTrajectory *curve = &planner.trajectory;
  for (unsigned i = 0u; i <= GUIDANCE_PREVIEW_POINTS; ++i) {
    MotionReferencePoint *point = i ? &reference->points[i - 1u] : &reference->anchor;
    uint64_t elapsed_us = in->control_time_us - planner.start_us + i * GUIDANCE_PREVIEW_US;
    const uint8_t ended = elapsed_us >= curve->total_duration_us;
    if (ended) elapsed_us = curve->total_duration_us;
    unsigned segment = 0u;
    while (segment + 1u < curve->segment_count && elapsed_us >= curve->segment_duration_us[segment]) {
      elapsed_us -= curve->segment_duration_us[segment++];
    }
    const float t = (float)elapsed_us * 1e-6f;
    ProductMotionPoint *p = &point->point;
    for (unsigned axis = 0u; axis < 3u; ++axis) {
      const GuidanceQuintic *q = &curve->position[segment][axis];
      p->position_ned_m[axis] = guidance_quintic_eval(q, t, 0u);
      p->velocity_ned_mps[axis] = ended ? 0.0f : guidance_quintic_eval(q, t, 1u);
      p->acceleration_ned_mps2[axis] = ended ? 0.0f : guidance_quintic_eval(q, t, 2u);
    }
    p->yaw_rad = guidance_wrap_pi(guidance_quintic_eval(&curve->yaw[segment], t, 0u));
    p->yaw_rate_radps = ended ? 0.0f : guidance_quintic_eval(&curve->yaw[segment], t, 1u);
    point->offset_us = i * GUIDANCE_PREVIEW_US;
    point->valid_mask = p->valid_mask = 0x1Fu;
  }
  guidance_fill_trajectory_identity(s, reference);
}

Status m5_advanced_verify_reference(GuidanceState *s, const GuidanceInput *in,
                                    MotionReference *reference, uint64_t deadline,
                                    uint16_t *reason, uint16_t *constraint)
{
  const M5TrajectorySafetyInput input = {
    .candidate_reference = reference, .map = &planner.map, .navigation = in->navigation,
    .directive = in->directive, .safety_envelope = in->safety_envelope,
    .geofences = in->geofences, .geofence_count = in->geofence_count, .rolling_lease = 1u,
    .expected_map_revision = planner.map.map_revision, .response_delay_us = 10000u,
    .max_dynamic_obstacle_accel_mps2 = M5_SAFETY_MAX_DYNAMIC_ACCEL_MPS2,
    .evaluation_time_us = in->evaluation_time_us,
  };
  M5TrajectorySafetyResult safety;
  const M5TrajectorySafetyStatus status = m5_trajectory_safety_validate(&input, &planner.safety, &safety);
  const uint64_t now = planner_now(NULL);
  if (now < in->evaluation_time_us || now >= deadline ||
      status == M5_SAFETY_BUDGET_EXCEEDED) {
    *reason = GUIDANCE_PLAN_REASON_BUDGET_EXCEEDED;
    *constraint = GUIDANCE_PLAN_CONSTRAINT_TIME;
    return STATUS_OUT_OF_RANGE;
  }
  if (status != M5_SAFETY_PASS || safety.valid_until_us <= now) {
    *reason = GUIDANCE_PLAN_REASON_CLEARANCE_UNPROVEN;
    *constraint = GUIDANCE_PLAN_CONSTRAINT_COLLISION;
    s->violation_offset_us = safety.first_violation_offset_us;
    return STATUS_OUT_OF_RANGE;
  }
  reference->header.valid_until_us = safety.valid_until_us;
  return STATUS_OK;
}

uint64_t m5_advanced_deadline(const GuidanceState *s, const GuidanceInput *in,
                              uint16_t *reason, uint16_t *constraint)
{
  const uint64_t now = in->evaluation_time_us;
  if (!s->config.payload.obstacle_source_mode || planner.map.degraded ||
      !m5_local_map_is_ready(&planner.map, in->navigation, now)) {
    *reason = GUIDANCE_PLAN_REASON_OBSTACLE_UNKNOWN;
    *constraint = GUIDANCE_PLAN_CONSTRAINT_COLLISION;
    return 0u;
  }
  const uint64_t lease = guidance_deadline(in, GUIDANCE_REFERENCE_TRAJECTORY);
  const uint64_t budget = s->config.payload.planning_deadline_us;
  return lease > now && lease - now > budget ? now + budget : lease;
}

uint8_t m5_advanced_detour_bound(const GuidanceState *s)
{
  return planner.reference_epoch == s->ref_epoch;
}

uint8_t m5_advanced_detour_running(const GuidanceState *s, const GuidanceInput *in)
{
  return m5_advanced_detour_bound(s) && in->control_time_us >= planner.start_us &&
      in->control_time_us - planner.start_us < planner.trajectory.total_duration_us;
}

static Status verify_detour(GuidanceState *s, const GuidanceInput *in,
                            MotionReference *reference, uint64_t deadline,
                            uint16_t *reason, uint16_t *constraint)
{
  sample_preview(s, in, reference);
  guidance_publish_header(in, s, &reference->header, MSG_MOTION_REFERENCE, GUIDANCE_REFERENCE_TRAJECTORY);
  if (!guidance_validate_reference(in, &s->config, reference, reason, constraint, &s->violation_offset_us))
    return STATUS_OUT_OF_RANGE;
  return m5_advanced_verify_reference(s, in, reference, deadline, reason, constraint);
}

Status m5_advanced_trajectory(GuidanceState *s, const GuidanceInput *in,
                              const float goal[3], float yaw, MotionReference *reference,
                              uint64_t deadline, uint16_t *reason, uint16_t *constraint)
{
  if (m5_advanced_detour_running(s, in)) {
    const Status status = verify_detour(s, in, reference, deadline, reason, constraint);
    if (status == STATUS_OK || *reason == GUIDANCE_PLAN_REASON_BUDGET_EXCEEDED) return status;
  }
  planner.reference_epoch = 0u;
  s->violation_offset_us = 0u;
  const M5PlannerResult result = build_candidate(s, in, goal, yaw, deadline);
  if (result != M5_PLANNER_OK) {
    *reason = result == M5_PLANNER_DEADLINE_MISSED ? GUIDANCE_PLAN_REASON_BUDGET_EXCEEDED :
              result == M5_PLANNER_CAPACITY_EXCEEDED ? GUIDANCE_PLAN_REASON_BUDGET_EXCEEDED :
              GUIDANCE_PLAN_REASON_CLEARANCE_UNPROVEN;
    *constraint = result == M5_PLANNER_DEADLINE_MISSED ? GUIDANCE_PLAN_CONSTRAINT_TIME :
                  result == M5_PLANNER_CAPACITY_EXCEEDED ? GUIDANCE_PLAN_CONSTRAINT_CAPACITY :
                  GUIDANCE_PLAN_CONSTRAINT_COLLISION;
    return STATUS_OUT_OF_RANGE;
  }
  if (verify_detour(s, in, reference, deadline, reason, constraint) != STATUS_OK)
    return STATUS_OUT_OF_RANGE;
  /* Tie each replacement path to a new actuation permit. */
  guidance_rebind_reference(s);
  guidance_fill_trajectory_identity(s, reference);
  s->plan_valid = 0u;
  planner.reference_epoch = s->ref_epoch;
  return STATUS_OK;
}

#endif /* FLIGHT_M5_HOST_PLANNER */
