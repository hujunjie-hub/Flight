#include <math.h>
#include <string.h>
#include "guidance_update/guidance_internal.h"
#ifdef FLIGHT_M5_HOST_PLANNER
#include "fms_contract/fms_contract.h"
#endif

enum { LANDING_APPROACH = 1, LANDING_DESCENT = 2, LANDING_BRAKE = 3,
       LANDING_FINAL = 4, LANDING_PROBE = 5 };
enum { LANDING_HOLD_NONE, LANDING_HOLD_HORIZONTAL, LANDING_HOLD_COMPLETE };

static uint8_t finite3(const float v[3])
{ return (uint8_t)(isfinite(v[0]) && isfinite(v[1]) && isfinite(v[2])); }

static uint8_t route_operation(const GuidanceInput *in)
{
    const uint16_t operation = in->directive->operation_code;
    return operation == PRODUCT_OP_MISSION || operation == PRODUCT_OP_RETURN;
}

/* M5 time is quantized upward to the 200 ms planning lattice, capped at 31 bins. */
static float quantize_duration_up(float seconds)
{
    double ticks;
    if (!isfinite(seconds) || seconds <= 0.0f) return INFINITY;
    {
        const double time_bin_s = (double)GUIDANCE_TIME_BIN_US * 1e-6;
        ticks = ceil((double)seconds / time_bin_s - 2e-7);
        if (!isfinite(ticks) || ticks < 1.0 || ticks > GUIDANCE_MAX_TIME_BINS) return INFINITY;
        return (float)(ticks * time_bin_s);
    }
}

static uint8_t target(const GuidanceInput *in, GuidanceState *s, float p[3], float *yaw)
{
    const ProductDirectivePayload *d = &in->directive->payload;
    memcpy(p, s->ctx.target_ned, sizeof(s->ctx.target_ned)); *yaw = s->ctx.target_yaw_rad;
    uint8_t use_waypoint = in->directive->operation_code == PRODUCT_OP_MISSION;
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_HOST_TEST)
    if (in->directive->policy_id == 2u && (d->target_valid_mask & PRODUCT_DIRECTIVE_TARGET_POSITION))
        use_waypoint = 0u;
#endif
    if (use_waypoint) {
        const ProductMissionWaypoint *w = &in->authorized_mission->mission.waypoints[
            in->authorized_mission->current_item_index];
        memcpy(p, w->position_ned_m, sizeof(w->position_ned_m)); *yaw = w->yaw_rad;
    } else if (d->target_valid_mask & PRODUCT_DIRECTIVE_TARGET_POSITION) {
        memcpy(p, d->target_position_ned_m, sizeof(d->target_position_ned_m));
        if (d->target_valid_mask & PRODUCT_DIRECTIVE_TARGET_YAW) *yaw = d->target_yaw_rad;
    } else if (in->directive->operation_code == PRODUCT_OP_RETURN) {
        if (!guidance_home_ok(in)) return 0;
        memcpy(p, d->home.position_ned_m, sizeof(d->home.position_ned_m));
    } else if (in->directive->operation_code == PRODUCT_OP_LAND ||
               in->directive->operation_code == PRODUCT_OP_SAFE_ACTION) {
        if (!guidance_home_ok(in)) return 0; /* origin zero is not ground */
        p[2] = d->home.position_ned_m[2];
    }
    return (uint8_t)(finite3(p) && isfinite(*yaw));
}

static void apply_horizontal_hold(const GuidanceState *s, ProductMotionPoint *p)
{
    for (unsigned axis = 0; axis < 2u; ++axis) {
        p->position_ned_m[axis] = s->hold_position_ned_m[axis];
        p->velocity_ned_mps[axis] = 0.0f;
        p->acceleration_ned_mps2[axis] = 0.0f;
    }
    p->yaw_rad = s->hold_yaw_rad;
    p->yaw_rate_radps = 0.0f;
}

static void sample(const GuidanceState *s, uint64_t when, ProductMotionPoint *p)
{
    unsigned axis;
    float t = when > s->plan_start_us ? (float)(when-s->plan_start_us)*1e-6f : 0;
    uint8_t ended = t >= s->plan_duration_s;
    if (s->landing_hold == LANDING_HOLD_COMPLETE) {
        memcpy(p->position_ned_m, s->hold_position_ned_m, sizeof(p->position_ned_m));
        memset(p->velocity_ned_mps, 0, sizeof(p->velocity_ned_mps));
        memset(p->acceleration_ned_mps2, 0, sizeof(p->acceleration_ned_mps2));
        p->yaw_rad = s->hold_yaw_rad; p->yaw_rate_radps = 0; p->valid_mask = 0x1Fu;
        return;
    }
    t = fminf(t, s->plan_duration_s);
    for (axis = 0; axis < 3; ++axis) {
        p->position_ned_m[axis] = guidance_quintic_eval(&s->plan[axis], t, 0);
        p->velocity_ned_mps[axis] = ended ? 0 : guidance_quintic_eval(&s->plan[axis], t, 1);
        p->acceleration_ned_mps2[axis] = ended ? 0 : guidance_quintic_eval(&s->plan[axis], t, 2);
    }
    p->yaw_rad = guidance_wrap_pi(guidance_quintic_eval(&s->plan[3], t, 0));
    p->yaw_rate_radps = ended ? 0 : guidance_quintic_eval(&s->plan[3], t, 1); p->valid_mask = 0x1Fu;
    if (s->landing_hold == LANDING_HOLD_HORIZONTAL)
        apply_horizontal_hold(s, p);
}

uint8_t guidance_handoff_acceleration(const GuidanceState *s, const GuidanceInput *in,
                                      const GuidanceRefContext *next, float acceleration[3])
{
    const GuidanceRefContext *previous = &s->ctx;
    if (in->directive->policy_id != 2u || !previous->valid || !s->active || !s->plan_valid ||
        previous->kind != GUIDANCE_REFERENCE_TRAJECTORY ||
        (next->kind != GUIDANCE_REFERENCE_TRAJECTORY &&
         next->kind != GUIDANCE_REFERENCE_ALTITUDE_AUTOMATIC) ||
        previous->boot_id != next->boot_id || previous->time_epoch != next->time_epoch ||
        previous->state_epoch != next->state_epoch || previous->origin_id != next->origin_id ||
        in->control_time_us <= s->last_state_time_us || in->control_time_us - s->last_state_time_us > 40000u ||
        !(in->navigation->core.valid_mask & NAV_VALID_ACCELERATION))
        return 0u;

    const float *raw = in->navigation->core.acceleration_ned_mps2;
    if (!finite3(raw) || hypotf(hypotf(raw[0], raw[1]), raw[2]) > 6.0f)
        return 0u;

    ProductMotionPoint point;
    sample(s, in->control_time_us, &point);
    memcpy(acceleration, point.acceleration_ned_mps2, sizeof(point.acceleration_ned_mps2));
    return 1u;
}

static uint8_t landing_confirmed(const GuidanceInput *in)
{
    return (uint8_t)(in->landed_state != NULL &&
        guidance_header_ok(&in->landed_state->header, &in->navigation->header,
                          MSG_LANDED_STATE_SNAPSHOT, in->evaluation_time_us) &&
        in->landed_state->state == LANDED_STATE_LANDED);
}

static uint8_t landing_contact_observed(const GuidanceInput *in)
{
    return (uint8_t)(in->landed_state != NULL &&
        guidance_header_ok(&in->landed_state->header, &in->navigation->header,
                          MSG_LANDED_STATE_SNAPSHOT, in->evaluation_time_us) &&
        in->landed_state->state == LANDED_STATE_UNKNOWN &&
        (in->landed_state->evidence_mask & LANDED_EVIDENCE_GROUND_CONTACT) != 0u);
}

/* Corroborated ground contact: an advisory contact bit is only trusted when the
 * airframe is at or below the Home plane and the reported velocity is still in
 * a landing-relevant band. M4's LANDED evidence remains authoritative. */
static uint8_t landing_contact_settled(const GuidanceInput *in)
{
    const float *position = in->navigation->core.position_ned_m;
    const float *velocity = in->navigation->core.velocity_ned_mps;
    const uint32_t mask = NAV_VALID_HORIZONTAL_VELOCITY | NAV_VALID_VERTICAL_VELOCITY;
    const float home_down = in->directive->payload.home.position_ned_m[2];

    if (!finite3(position) || !finite3(velocity) ||
        (in->navigation->core.valid_mask & mask) != mask)
        return 0u;
    /* Above the Home plane the advisory hint cannot be physical contact; do not
     * stop the return early on a transient bit (same class as the RETURN
     * handoff regression). */
    if (position[2] < home_down - GUIDANCE_LANDING_CONTACT_HEIGHT_M)
        return 0u;
    return (uint8_t)(
        hypotf(velocity[0], velocity[1]) <=
            GUIDANCE_LANDING_CONTACT_HOLD_MAX_HORIZONTAL_SPEED_MPS &&
        fabsf(velocity[2]) <= GUIDANCE_LANDING_CONTACT_HOLD_MAX_VERTICAL_SPEED_MPS);
}

static void update_landing_hold(const GuidanceInput *in, GuidanceState *s)
{
    const float *position = in->navigation->core.position_ned_m;
    const float home_down = in->directive->payload.home.position_ned_m[2];
    const uint8_t confirmed = landing_confirmed(in);
    const uint8_t contact = landing_contact_observed(in);

    if (!finite3(position))
        return;
    if (s->landing_hold == LANDING_HOLD_NONE) {
        if (!confirmed && !(contact && landing_contact_settled(in)))
            return;
        s->hold_position_ned_m[0] = position[0];
        s->hold_position_ned_m[1] = position[1];
        s->hold_yaw_rad = guidance_yaw_from_quat(in->navigation->core.q_nb_wxyz);
    } else if (!confirmed && !contact &&
               position[2] < home_down - GUIDANCE_LANDING_CONTACT_HEIGHT_M) {
        /* A bounce that clears the contact band restarts final approach. */
        s->landing_hold = LANDING_HOLD_NONE;
        s->landing_stage = LANDING_FINAL;
        return;
    }
    if (confirmed) {
        if (s->landing_hold != LANDING_HOLD_COMPLETE)
            s->hold_position_ned_m[2] = position[2];
        s->landing_hold = LANDING_HOLD_COMPLETE;
    } else {
        /* Contact advice can arrive above the plane. Keep the bounded
         * vertical probe active until M4 confirms sustained contact. */
        s->landing_hold = LANDING_HOLD_HORIZONTAL;
        s->landing_stage = LANDING_PROBE;
    }
}

static void landing_stage_target(const GuidanceInput *in, GuidanceState *s, float goal[3])
{
    const float home_down = in->directive->payload.home.position_ned_m[2];
    const float approach_down = home_down - 0.6f;
    const float brake_down = home_down - GUIDANCE_LANDING_BRAKE_HEIGHT_M;
    const float final_down = home_down + GUIDANCE_LANDING_PROBE_M;
    const float *position = in->navigation->core.position_ned_m;
    const float *velocity = in->navigation->core.velocity_ned_mps;
    const uint8_t plan_complete = (uint8_t)(s->plan_valid &&
        in->control_time_us >= s->plan_start_us &&
        (in->control_time_us - s->plan_start_us) * 1e-6f >= s->plan_duration_s);

    if (s->landing_stage == 0u) {
        const float horizontal_error = hypotf(position[0] - goal[0], position[1] - goal[1]);
        const float horizontal_speed = hypotf(velocity[0], velocity[1]);
        if (horizontal_error > GUIDANCE_LANDING_APPROACH_MAX_HORIZONTAL_ERROR_M ||
            horizontal_speed > GUIDANCE_LANDING_APPROACH_MAX_HORIZONTAL_SPEED_MPS)
            s->landing_stage = LANDING_APPROACH;
        else if (position[2] < approach_down)
            s->landing_stage = LANDING_DESCENT;
        else if (position[2] < brake_down)
            s->landing_stage = LANDING_BRAKE;
        else if (position[2] < home_down)
            s->landing_stage = LANDING_FINAL;
        else
            s->landing_stage = LANDING_PROBE;
    }

    if (s->landing_stage == LANDING_APPROACH) {
        if (plan_complete &&
            hypotf(position[0] - goal[0], position[1] - goal[1]) <=
                GUIDANCE_LANDING_APPROACH_MAX_HORIZONTAL_ERROR_M &&
            hypotf(velocity[0], velocity[1]) <=
                GUIDANCE_LANDING_APPROACH_MAX_HORIZONTAL_SPEED_MPS &&
            fabsf(position[2] - s->ctx.target_ned[2]) <= 0.20f &&
            fabsf(velocity[2]) <= 0.20f) {
            if (position[2] < approach_down)
                s->landing_stage = LANDING_DESCENT;
            else if (position[2] < brake_down)
                s->landing_stage = LANDING_BRAKE;
            else if (position[2] < home_down)
                s->landing_stage = LANDING_FINAL;
            else
                s->landing_stage = LANDING_PROBE;
        }
        if (s->landing_stage == LANDING_APPROACH) {
            /* First align and brake horizontally at the current altitude.
             * Do not combine a long XY return with the vertical descent. */
            goal[2] = s->ctx.target_ned[2];
            return;
        }
    }

    if (s->landing_stage == LANDING_DESCENT) {
        if (plan_complete &&
            hypotf(position[0] - goal[0], position[1] - goal[1]) <=
                GUIDANCE_LANDING_APPROACH_MAX_HORIZONTAL_ERROR_M &&
            hypotf(velocity[0], velocity[1]) <=
                GUIDANCE_LANDING_APPROACH_MAX_HORIZONTAL_SPEED_MPS &&
            fabsf(position[2] - approach_down) <= 0.20f &&
            fabsf(velocity[2]) <= 0.20f)
            s->landing_stage = LANDING_BRAKE;
        if (s->landing_stage == LANDING_DESCENT) {
            /* Descend vertically to the 0.60 m approach shelf only after the
             * horizontal return has settled over Home. */
            goal[2] = approach_down;
            return;
        }
    }

    if (s->landing_stage == LANDING_BRAKE) {
        if (plan_complete &&
            hypotf(position[0] - goal[0], position[1] - goal[1]) <=
                GUIDANCE_LANDING_APPROACH_MAX_HORIZONTAL_ERROR_M &&
            hypotf(velocity[0], velocity[1]) <=
                GUIDANCE_LANDING_APPROACH_MAX_HORIZONTAL_SPEED_MPS &&
            fabsf(position[2] - brake_down) <= 0.10f &&
            fabsf(velocity[2]) <= GUIDANCE_LANDING_MAX_VERTICAL_SPEED_MPS)
            s->landing_stage = LANDING_FINAL;
        if (s->landing_stage == LANDING_BRAKE) {
            goal[2] = brake_down;
            return;
        }
    }

    if (s->landing_stage == LANDING_FINAL) {
        /* The completed reference is already at the Home plane. Continue
         * into the bounded probe once the aircraft has settled inside the
         * braking band. Allow limited drift after the stricter alignment
         * gate that admitted final descent, while still targeting Home. */
        if (plan_complete &&
            hypotf(position[0] - goal[0], position[1] - goal[1]) <=
                GUIDANCE_LANDING_FINAL_MAX_HORIZONTAL_ERROR_M &&
            hypotf(velocity[0], velocity[1]) <=
                GUIDANCE_LANDING_APPROACH_MAX_HORIZONTAL_SPEED_MPS &&
            position[2] >= brake_down &&
            fabsf(velocity[2]) <= GUIDANCE_LANDING_MAX_VERTICAL_SPEED_MPS)
            s->landing_stage = LANDING_PROBE;
        if (s->landing_stage == LANDING_FINAL) {
            goal[2] = home_down;
            return;
        }
    }

    if (s->landing_stage == LANDING_PROBE) {
        if (s->plan_valid && !(plan_complete && s->ctx.target_ned[2] < final_down)) {
            /* Keep the 4 s rest-to-rest contact probe fixed until completion. */
            goal[2] = s->ctx.target_ned[2];
        } else if (position[2] >= final_down) {
            goal[2] = position[2];
        } else {
            /* The completed Home-plane reference is the probe's zero-velocity
             * start state; plan() preserves that boundary when changing target. */
            goal[2] = final_down;
        }
    }
}

static uint8_t plan(GuidanceState *s, const GuidanceInput *in, const float goal[3], float yaw,
                    const ProductGuidanceConfig *planning_config,
                    const float *handoff_acceleration, uint16_t *reason, uint16_t *constraint)
{
    const ProductGuidanceConfigPayload *cfg = &planning_config->payload;
    const ProductSafetyEnvelopePayload *e = &in->safety_envelope->vehicle_extension;
    ProductMotionPoint start;
    GuidanceQuintic q[4];
    /* One M5 planning request is bounded to 6.2 s / 31 time bins.
       M4 must split longer mission and return legs into authorized waypoints;
       M5 never silently stretches a local planning horizon. */
    const float max_duration = GUIDANCE_MAX_DURATION_S;
    /* The SIL landing schedule can use every candidate on the bounded lattice.
     * The H723 policy retains its existing geometric search budget. */
    const uint8_t search_each_bin = in->directive->policy_id == 2u &&
        guidance_has_landing_plane(in);
    const unsigned max_attempts = search_each_bin ? GUIDANCE_MAX_TIME_BINS :
        GUIDANCE_MAX_DURATION_ATTEMPTS;
    float duration = 0.2f;
    unsigned axis, attempt;
    memset(&start, 0, sizeof(start));
    if (s->plan_valid) sample(s, in->control_time_us, &start);
    else {
        memcpy(start.position_ned_m, in->navigation->core.position_ned_m, sizeof(start.position_ned_m));
        memcpy(start.velocity_ned_mps, in->navigation->core.velocity_ned_mps, sizeof(start.velocity_ned_mps));
        if (handoff_acceleration != NULL)
            memcpy(start.acceleration_ned_mps2, handoff_acceleration, sizeof(start.acceleration_ned_mps2));
        else if (in->navigation->core.valid_mask & NAV_VALID_ACCELERATION)
            memcpy(start.acceleration_ned_mps2, in->navigation->core.acceleration_ned_mps2,
                   sizeof(start.acceleration_ned_mps2));
        start.yaw_rad = guidance_yaw_from_quat(in->navigation->core.q_nb_wxyz);
        if (s->landing_hold == LANDING_HOLD_HORIZONTAL)
            apply_horizontal_hold(s, &start);
    }
    if (!finite3(start.acceleration_ned_mps2)) { *reason = GUIDANCE_PLAN_REASON_NUMERIC; return 0; }
    for (axis = 0; axis < 3; ++axis) {
        float d = fabsf(goal[axis]-start.position_ned_m[axis]);
        duration = fmaxf(duration, d/fminf(cfg->max_velocity_ned_mps[axis], e->max_velocity_ned_mps[axis]));
        duration = fmaxf(duration, sqrtf(d/fminf(cfg->max_acceleration_ned_mps2[axis], e->max_acceleration_ned_mps2[axis])));
        duration = fmaxf(duration, cbrtf(d/fminf(cfg->max_jerk_ned_mps3[axis], e->max_jerk_ned_mps3[axis])));
    }
    duration = fmaxf(duration, fabsf(guidance_wrap_pi(yaw-start.yaw_rad))/in->safety_envelope->max_yaw_rate_radps);
    if (guidance_has_landing_plane(in) && s->landing_stage == LANDING_PROBE &&
        goal[2] > start.position_ned_m[2] + 1e-3f)
        duration = fmaxf(duration, GUIDANCE_LANDING_PROBE_DURATION_S);
    duration = quantize_duration_up(duration);
    for (attempt = 0; attempt < max_attempts && duration <= max_duration + 1e-5f; ++attempt) {
        uint8_t feasible = 1;
        unsigned interval;
        for (axis = 0; axis < 3; ++axis)
            guidance_quintic_solve(start.position_ned_m[axis], start.velocity_ned_mps[axis],
                start.acceleration_ned_mps2[axis], goal[axis], duration, &q[axis]);
        guidance_quintic_solve(start.yaw_rad, start.yaw_rate_radps, 0,
            start.yaw_rad+guidance_wrap_pi(yaw-start.yaw_rad), duration, &q[3]);
        /* Subdivision tightens the convex-hull bound without replacing it by samples. */
        for (interval = 0; interval < 16; ++interval) {
            const float t0 = duration * interval / 16;
            const float t1 = duration * (interval + 1u) / 16;
            if (!guidance_curve_dynamics(q, t0, t1, in->safety_envelope, planning_config, constraint)) {
                feasible = 0; break;
            }
            if (search_each_bin && s->landing_stage != LANDING_APPROACH) {
                /* Leave a margin between the source polynomial and the
                 * consumer's rounded Hermite reconstruction at the join to
                 * the terminal hold. The published guard keeps its limits. */
                for (axis = 0; axis < 3; ++axis) {
                    const float limit = GUIDANCE_PREVIEW_JERK_MARGIN *
                        fminf(cfg->max_jerk_ned_mps3[axis], e->max_jerk_ned_mps3[axis]);
                    float lo, hi;
                    if (!guidance_quintic_bounds(&q[axis], t0, t1, 3, &lo, &hi) ||
                        fmaxf(fabsf(lo), fabsf(hi)) > limit) {
                        *constraint = GUIDANCE_PLAN_CONSTRAINT_JERK;
                        feasible = 0;
                        break;
                    }
                }
                if (!feasible) break;
            }
            if (!guidance_landing_speed_ok(in, &q[2], t0, t1)) {
                *constraint = GUIDANCE_PLAN_CONSTRAINT_SPEED;
                feasible = 0; break;
            }
        }
        if (feasible) {
            if (!guidance_plan_fences(in, planning_config, q, duration)) {
                *reason = GUIDANCE_PLAN_REASON_GEOFENCE_VIOLATION; *constraint = GUIDANCE_PLAN_CONSTRAINT_GEOFENCE; return 0;
            }
            memcpy(s->plan, q, sizeof(q)); s->plan_start_us = in->control_time_us;
            s->plan_duration_s = duration; s->plan_valid = 1;
            memcpy(s->ctx.target_ned, goal, sizeof(s->ctx.target_ned)); s->ctx.target_yaw_rad = yaw;
            return 1;
        }
        if (duration >= max_duration) break;
        {
            const double bin_s = (double)GUIDANCE_TIME_BIN_US * 1e-6;
            const float next_duration = search_each_bin ?
                (float)((lround(duration / bin_s) + 1) * bin_s) :
                quantize_duration_up(duration * 1.25f);
            /* Do not skip the final 6.2 s bin when geometric growth overshoots it. */
            duration = (!isfinite(next_duration) || next_duration > max_duration)
                ? max_duration : next_duration;
        }
    }
    *reason = GUIDANCE_PLAN_REASON_ENVELOPE_INVALID;
    if (*constraint == GUIDANCE_PLAN_CONSTRAINT_NONE) *constraint = GUIDANCE_PLAN_CONSTRAINT_TIME;
    return 0;
}

void guidance_fill_trajectory_identity(const GuidanceState *s, MotionReference *r)
{
    r->reference_id = s->ref_id; r->reference_epoch = s->ref_epoch;
    r->state_epoch = s->ctx.state_epoch; r->origin_id = s->ctx.origin_id;
    r->authority_epoch = s->ctx.authority_epoch; r->directive_epoch = s->ctx.directive_epoch;
    r->mission_epoch = s->ctx.mission_epoch; r->current_item_id = s->ctx.current_item_id;
    r->execution_token = s->ctx.execution_token; r->reference_kind = GUIDANCE_REFERENCE_TRAJECTORY;
    r->point_count = GUIDANCE_PREVIEW_POINTS;
}

#ifdef FLIGHT_M5_HOST_PLANNER
static void avoidance_route_goal(GuidanceState *s, const GuidanceInput *in, float goal[3])
{
    const float *position = in->navigation->core.position_ned_m;
    if (s->avoidance_leg_active) {
        const float *leg = s->avoidance_leg_goal;
        const float remaining = hypotf(hypotf(leg[0] - position[0], leg[1] - position[1]),
                                      leg[2] - position[2]);
        if (remaining > 0.30f) {
            memcpy(goal, leg, sizeof(s->avoidance_leg_goal));
            return;
        }
        s->avoidance_leg_active = 0u;
    }
    const float distance = hypotf(hypotf(goal[0] - position[0], goal[1] - position[1]),
                                 goal[2] - position[2]);
    /* Keep intermediate legs inside the local map and the finite time lattice. */
    const float limit = fminf(2.5f, 2.5f * in->safety_envelope->max_linear_speed_mps);
    if (distance > limit && limit > 0.30f) {
        for (unsigned axis = 0u; axis < 3u; ++axis)
            goal[axis] = position[axis] + (goal[axis] - position[axis]) * (limit / distance);
        memcpy(s->avoidance_leg_goal, goal, sizeof(s->avoidance_leg_goal));
        s->avoidance_leg_active = 1u;
    }
}
#endif

Status guidance_build_trajectory(GuidanceState *s, const GuidanceInput *in, GuidanceOutput *out,
                            const float *handoff_acceleration, uint16_t *reason, uint16_t *constraint)
{
    MotionReference *r = &out->reference;
    uint32_t step_us = route_operation(in) ? PRODUCT_ROUTE_PREVIEW_STEP_US : GUIDANCE_PREVIEW_US;
    float goal[3], yaw;
    unsigned i;
    GuidanceInput limited;
    SafetyEnvelope envelope;
    ProductGuidanceConfig planning_config = s->config;
    const uint8_t has_landing_plane = guidance_has_landing_plane(in);
    uint8_t landing_approach = 0u;
    uint8_t reserve_route_jerk = 0u;
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_HOST_TEST)
    reserve_route_jerk = in->directive->policy_id == 2u && route_operation(in) && !has_landing_plane;
#endif
    *reason = GUIDANCE_PLAN_REASON_NONE; *constraint = GUIDANCE_PLAN_CONSTRAINT_NONE; s->violation_offset_us = 0;
#ifndef FLIGHT_M5_HOST_PLANNER
    if (in->directive->operation_code == PRODUCT_OP_MISSION &&
        (in->authorized_mission->mission.flags & PRODUCT_MISSION_REQUIRES_OBSTACLE_AVOIDANCE)) {
        *reason = GUIDANCE_PLAN_REASON_OBSTACLE_UNKNOWN; *constraint = GUIDANCE_PLAN_CONSTRAINT_COLLISION; return STATUS_UNSUPPORTED;
    }
#endif
    float route_speed = 0.0f;
    uint8_t limit_route_speed = in->directive->operation_code == PRODUCT_OP_MISSION;
    if (limit_route_speed) {
        route_speed = in->authorized_mission->mission.waypoints[
            in->authorized_mission->current_item_index].speed_limit_mps;
    }
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_HOST_TEST)
    if (in->directive->policy_id == 2u && in->directive->operation_code == PRODUCT_OP_RETURN &&
        (in->directive->payload.target_valid_mask & PRODUCT_DIRECTIVE_TARGET_POSITION)) {
        if (!guidance_home_ok(in)) {
            *reason = GUIDANCE_PLAN_REASON_GEOFENCE_INVALID;
            *constraint = GUIDANCE_PLAN_CONSTRAINT_GEOFENCE;
            return STATUS_INVALID_ARGUMENT;
        }
        /* Short same-height return legs must settle before M4 advances. */
        route_speed = 1.5f;
        limit_route_speed = 1u;
    }
#endif
    if (limit_route_speed) {
        envelope = *in->safety_envelope; limited = *in;
        envelope.max_linear_speed_mps = fminf(envelope.max_linear_speed_mps, route_speed);
        for (i = 0; i < 3; ++i) envelope.vehicle_extension.max_velocity_ned_mps[i] =
            fminf(envelope.vehicle_extension.max_velocity_ned_mps[i], route_speed);
        limited.safety_envelope = &envelope; in = &limited;
    }
    if ((in->geofence_count && !guidance_home_ok(in)) || !target(in, s, goal, &yaw)) {
        *reason = GUIDANCE_PLAN_REASON_GEOFENCE_INVALID; *constraint = GUIDANCE_PLAN_CONSTRAINT_GEOFENCE; return STATUS_INVALID_ARGUMENT;
    }
    if (has_landing_plane) {
        update_landing_hold(in, s);
        if (s->landing_hold != LANDING_HOLD_COMPLETE)
            landing_stage_target(in, s, goal);
    }
#ifdef FLIGHT_M5_HOST_PLANNER
    const VehicleDirective *directive = in->directive;
    const uint8_t position_hold = directive->payload.flight_phase == FLIGHT_PHASE_CRUISE &&
        (directive->operation_code == PRODUCT_OP_HOLD ||
         (directive->operation_code == PRODUCT_OP_PILOT &&
          directive->guidance_mode_code == PRODUCT_GUIDANCE_MODE_POS_HOLD));
    const uint8_t automatic_avoidance = directive->operation_code == PRODUCT_OP_MISSION || position_hold ||
        (directive->operation_code == PRODUCT_OP_RETURN &&
         (!has_landing_plane || s->landing_stage == LANDING_APPROACH));
    const uint8_t detour_bound = automatic_avoidance && m5_advanced_detour_bound(s);
    uint64_t avoidance_deadline = 0u;
    if (automatic_avoidance) {
        avoidance_deadline = m5_advanced_deadline(s, in, reason, constraint);
        if (avoidance_deadline == 0u) return STATUS_NOT_READY;
        if (route_operation(in)) {
            if (m5_advanced_detour_running(s, in) && s->avoidance_leg_active)
                memcpy(goal, s->avoidance_leg_goal, sizeof(s->avoidance_leg_goal));
            else
                avoidance_route_goal(s, in, goal);
        }
        if (m5_advanced_detour_running(s, in)) goto detour;
        reserve_route_jerk = 1u;
    }
#endif
    if (s->landing_hold == LANDING_HOLD_COMPLETE) {
        memcpy(goal, s->hold_position_ned_m, sizeof(goal));
        yaw = s->hold_yaw_rad;
    } else {
        const uint8_t horizontal_hold = s->landing_hold == LANDING_HOLD_HORIZONTAL;
        if (horizontal_hold) {
            goal[0] = s->hold_position_ned_m[0];
            goal[1] = s->hold_position_ned_m[1];
            yaw = s->hold_yaw_rad;
        }
        landing_approach = has_landing_plane && s->landing_stage == LANDING_APPROACH;
        /* Preserve the tighter envelope for the near-ground segments. */
        if (has_landing_plane &&
            (s->landing_stage == LANDING_BRAKE || s->landing_stage == LANDING_FINAL ||
             s->landing_stage == LANDING_PROBE)) {
            for (i = 0; i < 3; ++i)
                planning_config.payload.max_jerk_ned_mps3[i] *= GUIDANCE_PREVIEW_JERK_MARGIN;
        }
        if (landing_approach || reserve_route_jerk) {
            /* A rolling preview interval can straddle the transition to
             * rest. Reserve jerk in the source curve for the reconstruction
             * from rounded position, velocity and acceleration. */
            for (i = 0; i < 3; ++i)
                planning_config.payload.max_jerk_ned_mps3[i] = GUIDANCE_PREVIEW_JERK_MARGIN *
                    fminf(planning_config.payload.max_jerk_ned_mps3[i],
                          in->safety_envelope->vehicle_extension.max_jerk_ned_mps3[i]);
        }
        /* A horizontal latch is applied directly to the published preview.
         * Replan the probe only when its vertical target changes. */
        if (!s->plan_valid || goal[2] != s->ctx.target_ned[2] ||
            (!horizontal_hold && (goal[0] != s->ctx.target_ned[0] ||
                                  goal[1] != s->ctx.target_ned[1] || yaw != s->ctx.target_yaw_rad)))
            if (!plan(s, in, goal, yaw, &planning_config, handoff_acceleration, reason, constraint)) {
#ifdef FLIGHT_M5_HOST_PLANNER
                if (automatic_avoidance && *constraint != GUIDANCE_PLAN_CONSTRAINT_GEOFENCE)
                    goto detour;
#endif
                return STATUS_OUT_OF_RANGE;
            }
    }
    /* Keep the wider spacing through hold/land at a distant waypoint. At 8 m
     * the float position quantum doubles, and 20 ms Hermite intervals can
     * turn that rounding into excessive jerk even on a smooth stop. */
    for (i = 0; i < 3; ++i) {
        if (fabsf(goal[i]) >= 8.0f || fabsf(in->navigation->core.position_ned_m[i]) >= 8.0f)
            step_us = PRODUCT_ROUTE_PREVIEW_STEP_US;
    }
#ifdef FLIGHT_M5_HOST_PLANNER
    if (automatic_avoidance) step_us = GUIDANCE_PREVIEW_US;
#endif
    guidance_fill_trajectory_identity(s, r);
    for (i = 0; i <= GUIDANCE_PREVIEW_POINTS; ++i) {
        MotionReferencePoint *p = i == 0 ? &r->anchor : &r->points[i-1];
        p->offset_us = i * step_us; p->valid_mask = 0x1Fu;
        sample(s, in->control_time_us+p->offset_us, &p->point);
    }
    if (!guidance_validate_reference(in, (landing_approach || reserve_route_jerk) ? &s->config : &planning_config,
                                     r, reason, constraint, &s->violation_offset_us)) {
#ifdef FLIGHT_M5_HOST_PLANNER
        if (automatic_avoidance && *constraint != GUIDANCE_PLAN_CONSTRAINT_GEOFENCE)
            goto detour;
#endif
        return STATUS_OUT_OF_RANGE;
    }
    guidance_publish_header(in, s, &r->header, MSG_MOTION_REFERENCE, GUIDANCE_REFERENCE_TRAJECTORY);
#ifdef FLIGHT_M5_HOST_PLANNER
    if (automatic_avoidance) {
        const Status proof = m5_advanced_verify_reference(s, in, r, avoidance_deadline, reason, constraint);
        if (proof != STATUS_OK) {
            if (*reason == GUIDANCE_PLAN_REASON_BUDGET_EXCEEDED) return proof;
            goto detour;
        }
        if (detour_bound) {
            guidance_rebind_reference(s);
            guidance_fill_trajectory_identity(s, r);
        }
    }
#endif
    return STATUS_OK;

#ifdef FLIGHT_M5_HOST_PLANNER
detour:
    return m5_advanced_trajectory(s, in, goal, yaw, r, avoidance_deadline, reason, constraint);
#endif
}
