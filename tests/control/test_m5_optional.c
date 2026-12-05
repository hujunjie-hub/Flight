#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "guidance_update/guidance_internal.h"
#include "guidance_update/guidance.h"
#include "fms_contract/fms_contract.h"

static uint64_t now_us = 3000000u;

Status clock_now_us(uint64_t *now)
{
    *now = now_us;
    return STATUS_OK;
}

static ContractHeader header(uint16_t message, uint16_t source, uint64_t ttl_us)
{
    return (ContractHeader){
        .boot_id = 1u, .time_epoch = 1u, .profile_id = PRODUCT_PROFILE_ID,
        .schema_major = CONTRACT_SCHEMA_MAJOR, .schema_minor = CONTRACT_SCHEMA_MINOR,
        .message_type = message, .source_id = source, .frame_id = FRAME_LOCAL_NED,
        .validity_flags = VALIDITY_PAYLOAD_VALID | VALIDITY_TIME_VALID,
        .timestamp_sample_us = now_us, .timestamp_publish_us = now_us,
        .valid_until_us = now_us + ttl_us,
    };
}

static void refresh_inputs(GuidanceInput *input, NavigationSnapshot *nav, VehicleDirective *dir,
                           SafetyEnvelope *envelope, AuthorityStatus *authority,
                           AuthorizedMissionSnapshot *mission)
{
    input->control_time_us = input->evaluation_time_us = now_us;
    nav->header = header(MSG_NAVIGATION_SNAPSHOT, SOURCE_M3, 5000u);
    dir->header = header(MSG_VEHICLE_DIRECTIVE, SOURCE_M4, 100000u);
    dir->directive_expires_at_us = dir->header.valid_until_us;
    envelope->header = header(MSG_SAFETY_ENVELOPE, SOURCE_M4, 200000u);
    authority->header = header(MSG_AUTHORITY_STATUS, SOURCE_M4, 200000u);
    mission->header = header(MSG_AUTHORIZED_MISSION_SNAPSHOT, SOURCE_M4, 500000u);
    mission->mission_expires_at_us = mission->header.valid_until_us;
}

static void check_landing_probe(const ProductGuidanceConfig *config,
                                NavigationSnapshot nav, VehicleDirective dir,
                                SafetyEnvelope envelope, AuthorityStatus authority,
                                AuthorizedMissionSnapshot mission, uint8_t contact_hint)
{
    LandedStateSnapshot landed = {.state = LANDED_STATE_IN_AIR};
    GuidanceOutput output;
    dir.operation_code = PRODUCT_OP_RETURN;
    dir.payload.home = (ProductHomeTargetSnapshot){
        .validity = PRODUCT_HOME_VALID, .frame_id = FRAME_LOCAL_NED,
        .origin_id = nav.origin_id, .state_epoch = nav.state_epoch,
        .home_expires_at_us = now_us + 10000000u,
    };
    nav.core.position_ned_m[0] = 0.10f;
    nav.core.position_ned_m[1] = 0.0f;
    nav.core.position_ned_m[2] = contact_hint ? -0.05f : -0.09f;
    for (unsigned axis = 0; axis < 3u; ++axis) {
        nav.core.velocity_ned_mps[axis] = 0.0f;
        nav.core.acceleration_ned_mps2[axis] = 0.0f;
    }
    GuidanceInput input = {.navigation = &nav, .directive = &dir, .safety_envelope = &envelope,
        .authority_status = &authority, .landed_state = &landed, .authorized_mission = &mission};
    const uint16_t policy = dir.policy_id;
    dir.policy_id = 1u;
    dir.operation_code = PRODUCT_OP_LAND;
    dir.guidance_mode_code = PRODUCT_GUIDANCE_MODE_ALT_HOLD;
    const GuidanceQuintic near_ground_fast = {.c = {-0.10, 0.25}};
    input.evaluation_time_us = now_us;
    assert(!guidance_landing_speed_ok(&input, &near_ground_fast, 0.0f, 0.2f));
    dir.policy_id = policy;
    dir.operation_code = PRODUCT_OP_RETURN;
    dir.guidance_mode_code = PRODUCT_GUIDANCE_MODE_TRAJECTORY;
    assert(guidance_init(config) == STATUS_OK);
    for (unsigned tick = 0; tick <= 200u; ++tick) {
        now_us += PRODUCT_PREVIEW_STEP_US;
        refresh_inputs(&input, &nav, &dir, &envelope, &authority, &mission);
        landed.header = header(MSG_LANDED_STATE_SNAPSHOT, SOURCE_M4, 100000u);
        if (contact_hint && tick == 1u) {
            landed.state = LANDED_STATE_UNKNOWN;
            landed.evidence_mask = LANDED_EVIDENCE_GROUND_CONTACT;
        }
        if (contact_hint && tick == 2u)
            nav.core.position_ned_m[0] += 0.02f;
        if (!contact_hint && tick == 1u)
            nav.core.position_ned_m[0] = 0.31f;
        if (!contact_hint && tick == 80u)
            nav.core.position_ned_m[0] = 0.26f;
        assert(guidance_update(&input, &output) == STATUS_OK);
        assert(output.guidance_status.guidance_state == GUIDANCE_STATE_READY);
        if (tick > 0u) {
            const ProductMotionPoint *last = &output.reference.points[PRODUCT_PREVIEW_COUNT - 1u].point;
            if (contact_hint) {
                assert(last->position_ned_m[0] == 0.10f && last->velocity_ned_mps[0] == 0.0f);
            } else if (tick == 79u) {
                assert(last->position_ned_m[2] <= 1e-5f);
            }
            assert(fabsf(last->velocity_ned_mps[2]) <= GUIDANCE_LANDING_MAX_VERTICAL_SPEED_MPS);
        }
    }
    assert(output.reference.anchor.point.position_ned_m[2] > 0.0f);

    now_us += PRODUCT_PREVIEW_STEP_US;
    refresh_inputs(&input, &nav, &dir, &envelope, &authority, &mission);
    landed.header = header(MSG_LANDED_STATE_SNAPSHOT, SOURCE_M4, 100000u);
    landed.state = LANDED_STATE_LANDED;
    nav.core.position_ned_m[2] = -0.01f;
    assert(guidance_update(&input, &output) == STATUS_OK);
    assert(output.guidance_status.guidance_state == GUIDANCE_STATE_READY);
    assert(output.reference.anchor.point.position_ned_m[0] == (contact_hint ? 0.10f : 0.26f));
    assert(output.reference.anchor.point.position_ned_m[2] == -0.01f);
    assert(output.reference.anchor.point.velocity_ned_mps[2] == 0.0f);
    assert(guidance_stop() == STATUS_OK);
}

#ifdef FLIGHT_M5_HOST_PLANNER
static void check_automatic_avoidance(const ProductGuidanceConfig *config,
                                      NavigationSnapshot nav, VehicleDirective dir,
                                      SafetyEnvelope envelope, AuthorityStatus authority,
                                      AuthorizedMissionSnapshot mission,
                                      ProductObstacleObservation rays[4])
{
    const uint16_t operations[] = {PRODUCT_OP_MISSION, PRODUCT_OP_PILOT, PRODUCT_OP_HOLD, PRODUCT_OP_RETURN};
    const float off_grid_goal[] = {0.57f, 0.25f, 0.25f};
    AuthorizedOperatorInput pilot = {
        .authority_epoch = dir.authority_epoch, .authority_class = 1u,
        .input_layout_id = PRODUCT_OPERATOR_INPUT_LAYOUT_ID, .selected_source_id = 1u,
        .payload.throttle_norm = 0.5f,
    };
    authority.authority_owner = 1u;
    authority.selected_source_id = pilot.selected_source_id;
    nav.core.valid_mask |= NAV_VALID_BODY_RATE;
    dir.policy_id = 1u;
    dir.payload.flight_phase = FLIGHT_PHASE_CRUISE;
    dir.payload.target_valid_mask = PRODUCT_DIRECTIVE_TARGET_POSITION;
    for (unsigned axis = 0u; axis < 3u; ++axis) {
        nav.core.position_ned_m[axis] = 0.25f;
        nav.core.velocity_ned_mps[axis] = 0.0f;
        nav.core.acceleration_ned_mps2[axis] = 0.0f;
        dir.payload.target_position_ned_m[axis] = off_grid_goal[axis];
        mission.mission.waypoints[0].position_ned_m[axis] = off_grid_goal[axis];
    }
    mission.mission.flags = 0u;
    mission.mission.waypoints[0].acceptance_radius_m = 0.10f;
    GuidanceInput input = {.navigation = &nav, .directive = &dir, .authority_status = &authority,
        .safety_envelope = &envelope, .authorized_operator_input = &pilot};
    GuidanceOutput output;
    for (unsigned i = 0u; i < sizeof(operations) / sizeof(operations[0]); ++i) {
        dir.operation_code = operations[i];
        dir.guidance_mode_code = i == 0u || i == 3u ? PRODUCT_GUIDANCE_MODE_TRAJECTORY :
                                                    PRODUCT_GUIDANCE_MODE_POS_HOLD;
        input.authorized_mission = i == 0u ? &mission : NULL;
        input.observations = NULL;
        input.observation_count = 0u;
        now_us += PRODUCT_PREVIEW_STEP_US;
        refresh_inputs(&input, &nav, &dir, &envelope, &authority, &mission);
        pilot.header = header(MSG_AUTHORIZED_OPERATOR_INPUT, SOURCE_M4, 500000u);
        assert(guidance_init(config) == STATUS_OK);
        assert(guidance_update(&input, &output) == STATUS_OK);
        assert(output.guidance_status.guidance_state == GUIDANCE_STATE_REJECTED);
        assert(output.guidance_status.reason_code == GUIDANCE_PLAN_REASON_OBSTACLE_UNKNOWN);
        assert(output.reference.point_count == 0u);

        for (unsigned ray = 0u; ray < 4u; ++ray)
            rays[ray].header = header(MSG_PRODUCT_OBSTACLE_OBSERVATION, SOURCE_COMPANION, 500000u);
        input.observations = rays;
        input.observation_count = 4u;
        assert(guidance_update(&input, &output) == STATUS_OK);
        assert(output.guidance_status.guidance_state == GUIDANCE_STATE_READY);
        assert(output.reference.point_count == PRODUCT_PREVIEW_COUNT);
        assert(output.reference.points[PRODUCT_PREVIEW_COUNT - 1u].point.position_ned_m[0] > 0.25f);
        assert(guidance_stop() == STATUS_OK);
    }

    input.observations = NULL;
    input.observation_count = 0u;
    dir.operation_code = PRODUCT_OP_PILOT;
    const uint16_t direct_modes[] = {PRODUCT_GUIDANCE_MODE_RATE, PRODUCT_GUIDANCE_MODE_ATTITUDE};
    assert(guidance_init(config) == STATUS_OK);
    for (unsigned i = 0u; i < sizeof(direct_modes) / sizeof(direct_modes[0]); ++i) {
        dir.guidance_mode_code = direct_modes[i];
        ++dir.directive_epoch;
        now_us += PRODUCT_PREVIEW_STEP_US;
        refresh_inputs(&input, &nav, &dir, &envelope, &authority, &mission);
        pilot.header = header(MSG_AUTHORIZED_OPERATOR_INPUT, SOURCE_M4, 500000u);
        assert(guidance_update(&input, &output) == STATUS_OK);
        assert(output.guidance_status.guidance_state == GUIDANCE_STATE_READY);
        assert(output.guidance_status.reference_kind != GUIDANCE_REFERENCE_TRAJECTORY);
    }
    assert(guidance_stop() == STATUS_OK);
    puts("M5 automatic protection in mission, position hold, and return; direct pilot modes PASS");

    /* A confirmed obstacle invalidates the straight preview while adjacent
     * observed rows provide room for a detour. */
    ProductObstacleObservation scene[8];
    for (unsigned i = 0u; i < 8u; ++i) {
        scene[i] = rays[i % 4u];
        scene[i].header = header(MSG_PRODUCT_OBSTACLE_OBSERVATION, SOURCE_COMPANION, 500000u);
        scene[i].observation_id = i + 1u;
        scene[i].ray_end_ned_m[0] = 2.25f;
        scene[i].ray_start_ned_m[1] = scene[i].ray_end_ned_m[1] =
            -0.75f + 0.5f * (float)(i / 2u);
    }
    dir.operation_code = PRODUCT_OP_MISSION;
    dir.guidance_mode_code = PRODUCT_GUIDANCE_MODE_TRAJECTORY;
    dir.payload.target_valid_mask = 0u;
    mission.directive_epoch = dir.directive_epoch;
    mission.mission.waypoints[0].position_ned_m[0] = 1.25f;
    nav.core.position_ned_m[0] = 0.37f;
    input.authorized_mission = &mission;
    input.observations = scene;
    input.observation_count = 8u;
    assert(guidance_init(config) == STATUS_OK);
    assert(guidance_update(&input, &output) == STATUS_OK);
    assert(output.guidance_status.guidance_state == GUIDANCE_STATE_READY);
    const uint32_t clear_reference_epoch = output.reference.reference_epoch;
    assert(output.reference.points[PRODUCT_PREVIEW_COUNT - 1u].point.position_ned_m[0] > 0.38f);

    scene[7] = (ProductObstacleObservation){
        .header = header(MSG_PRODUCT_OBSTACLE_OBSERVATION, SOURCE_COMPANION, 500000u),
        .observation_id = 8u, .sensor_instance_id = 1u, .source_health_epoch = 1u,
        .origin_id = 1u, .state_epoch = 1u, .confidence_0_to_1 = 1.0f,
        .observation_kind = PRODUCT_OBS_OCCUPIED_PRIMITIVE, .shape_kind = PRODUCT_OBS_SHAPE_POINT,
        .obstacle_center_ned_m = {0.75f, 0.25f, 0.25f},
    };
    assert(guidance_update(&input, &output) == STATUS_OK);
    if (output.guidance_status.guidance_state != GUIDANCE_STATE_READY)
        fprintf(stderr, "M5 detour rejected: %u/%u\n", output.guidance_status.reason_code,
                output.feasibility.violated_constraint_id);
    assert(output.guidance_status.guidance_state == GUIDANCE_STATE_READY);
    assert(output.reference.reference_epoch != clear_reference_epoch);
    uint8_t moved_laterally = 0u;
    uint8_t reached = 0u;
    for (unsigned tick = 0u; tick < 560u && !reached; ++tick) {
        const ProductMotionPoint next = output.reference.points[0].point;
        for (unsigned axis = 0u; axis < 3u; ++axis) {
            nav.core.position_ned_m[axis] = next.position_ned_m[axis];
            nav.core.velocity_ned_mps[axis] = next.velocity_ned_mps[axis];
            nav.core.acceleration_ned_mps2[axis] = next.acceleration_ned_mps2[axis];
        }
        moved_laterally |= fabsf(next.position_ned_m[1] - 0.25f) > 0.20f;
        reached = hypotf(next.position_ned_m[0] - 1.25f, next.position_ned_m[1] - 0.25f) <= 0.10f &&
            hypotf(next.velocity_ned_mps[0], next.velocity_ned_mps[1]) < 0.02f;
        now_us += PRODUCT_PREVIEW_STEP_US;
        refresh_inputs(&input, &nav, &dir, &envelope, &authority, &mission);
        for (unsigned i = 0u; i < 8u; ++i)
            scene[i].header = header(MSG_PRODUCT_OBSTACLE_OBSERVATION, SOURCE_COMPANION, 500000u);
        assert(guidance_update(&input, &output) == STATUS_OK);
        if (output.guidance_status.guidance_state != GUIDANCE_STATE_READY)
            fprintf(stderr, "M5 detour rejected at tick %u: %u/%u\n", tick,
                    output.guidance_status.reason_code, output.feasibility.violated_constraint_id);
        assert(output.guidance_status.guidance_state == GUIDANCE_STATE_READY);
    }
    if (!moved_laterally || !reached)
        fprintf(stderr, "M5 final detour position %.3f %.3f (lateral %u)\n",
                nav.core.position_ned_m[0], nav.core.position_ned_m[1], moved_laterally);
    assert(moved_laterally && reached);
    assert(guidance_stop() == STATUS_OK);
    puts("M5 ordinary mission replaces blocked straight reference with a lateral detour: PASS");
}
#endif

int main(void)
{
    ProductGuidanceConfig config;
    guidance_default_config(&config);
#ifndef FLIGHT_M5_HOST_PLANNER
    assert(config.payload.obstacle_source_mode == 0u);
    config.payload.obstacle_source_mode = 2u;
    assert(guidance_init(&config) == STATUS_UNSUPPORTED);
    guidance_default_config(&config);
#endif
    config.payload.vehicle_radius_m = 0.10f;
    config.payload.clearance_margin_m = 0.02f;
    NavigationSnapshot nav = {.state_epoch = 1u, .origin_id = 1u};
    VehicleDirective dir = {.operation_code = PRODUCT_OP_MISSION, .policy_id = 2u,
        .guidance_mode_code = PRODUCT_GUIDANCE_MODE_TRAJECTORY, .state_epoch = 1u,
        .directive_epoch = 1u, .authority_epoch = 1u, .safety_envelope_id = 1u};
    SafetyEnvelope envelope = {.safety_envelope_id = 1u, .envelope_epoch = 1u,
        .max_linear_speed_mps = 4.0f, .max_linear_accel_mps2 = 20.0f,
        .max_yaw_rate_radps = 2.0f, .max_angular_rate_radps = 4.0f};
    AuthorityStatus authority = {.authority_epoch = 1u};
    AuthorizedMissionSnapshot mission = {.state_epoch = 1u, .origin_id = 1u,
        .authority_epoch = 1u, .directive_epoch = 1u, .mission_epoch = 1u,
        .current_item_id = 1u, .execution_token = 1u};
    GuidanceInput input = {.navigation = &nav, .directive = &dir,
        .authority_status = &authority, .safety_envelope = &envelope,
        .authorized_mission = &mission, .control_time_us = now_us, .evaluation_time_us = now_us};
    GuidanceOutput output;
    refresh_inputs(&input, &nav, &dir, &envelope, &authority, &mission);
    nav.core.valid_mask = NAV_VALID_ATTITUDE | NAV_VALID_HORIZONTAL_POSITION |
        NAV_VALID_VERTICAL_POSITION | NAV_VALID_HORIZONTAL_VELOCITY |
        NAV_VALID_VERTICAL_VELOCITY | NAV_VALID_ACCELERATION;
    nav.core.q_nb_wxyz[0] = 1.0f;
    for (unsigned i = 0u; i < 3u; ++i) {
        nav.core.position_ned_m[i] = 0.25f;
        envelope.vehicle_extension.max_velocity_ned_mps[i] = config.payload.max_velocity_ned_mps[i];
        envelope.vehicle_extension.max_acceleration_ned_mps2[i] = config.payload.max_acceleration_ned_mps2[i];
        envelope.vehicle_extension.max_jerk_ned_mps3[i] = config.payload.max_jerk_ned_mps3[i];
        envelope.vehicle_extension.max_body_rate_frd_radps[i] = 4.0f;
    }
    envelope.vehicle_extension.valid_mask = 0x7Fu;
    envelope.vehicle_extension.max_tilt_rad = 1.2f;
    envelope.vehicle_extension.min_total_thrust_n = 4.0f;
    envelope.vehicle_extension.max_total_thrust_n = 30.0f;
    mission.mission.waypoint_count = 1u;
    mission.mission.flags = PRODUCT_MISSION_REQUIRES_OBSTACLE_AVOIDANCE;
    mission.mission.waypoints[0] = (ProductMissionWaypoint){.waypoint_id = 1u,
        .position_ned_m = {0.75f, 0.25f, 0.25f}, .speed_limit_mps = 4.0f,
        .acceptance_radius_m = 0.15f};
    assert(guidance_init(&config) == STATUS_OK);
    assert(guidance_update(&input, &output) == STATUS_OK);
    assert(output.guidance_status.guidance_state == GUIDANCE_STATE_REJECTED);
    assert(output.guidance_status.reason_code == GUIDANCE_PLAN_REASON_OBSTACLE_UNKNOWN);
    assert(output.reference.point_count == 0u);

#ifdef FLIGHT_M5_HOST_PLANNER
    ProductObstacleObservation rays[4] = {0};
    for (unsigned i = 0u; i < 4u; ++i) {
        ProductObstacleObservation *ray = &rays[i];
        ray->header = header(MSG_PRODUCT_OBSTACLE_OBSERVATION, SOURCE_COMPANION, 500000u);
        ray->observation_id = i + 1u;
        ray->sensor_instance_id = ray->source_health_epoch = ray->origin_id = ray->state_epoch = 1u;
        ray->observation_kind = PRODUCT_OBS_FREE_SPACE_RAY;
        ray->confidence_0_to_1 = 1.0f;
        ray->ray_start_ned_m[0] = -0.75f;
        ray->ray_end_ned_m[0] = 1.75f;
        ray->ray_start_ned_m[1] = ray->ray_end_ned_m[1] = 0.22f + 0.02f * i;
        ray->ray_start_ned_m[2] = ray->ray_end_ned_m[2] = 0.25f;
    }
    input.observations = rays;
    input.observation_count = 4u;
    assert(guidance_update(&input, &output) == STATUS_OK);
    if (output.guidance_status.guidance_state != GUIDANCE_STATE_READY)
        fprintf(stderr, "M5 preview rejected: reason %u, constraint %u, offset %u\n",
            output.guidance_status.reason_code, output.feasibility.violated_constraint_id,
            (unsigned)output.feasibility.earliest_violation_offset_us);
    assert(output.guidance_status.guidance_state == GUIDANCE_STATE_READY);
    assert(output.reference.point_count == PRODUCT_PREVIEW_COUNT);
    const ProductMotionPoint *last = &output.reference.points[PRODUCT_PREVIEW_COUNT - 1u].point;
    assert(fabsf(last->position_ned_m[0] - nav.core.position_ned_m[0]) > 1e-5f ||
           fabsf(last->velocity_ned_mps[0]) > 1e-5f);
    assert(output.reference.header.valid_until_us == dir.directive_expires_at_us);
    assert(output.guidance_status.reference_expires_at_us == dir.directive_expires_at_us);
    const uint32_t reference_epoch = output.reference.reference_epoch;

    ActuationPermit permit = {.header = header(MSG_ACTUATION_PERMIT, SOURCE_M4, 100000u),
        .permit_epoch = 1u, .permit_flags = PERMIT_SCOPE_CONTROL_ACTIVE,
        .reference_epoch = reference_epoch, .authority_epoch = dir.authority_epoch,
        .directive_epoch = dir.directive_epoch, .state_epoch = nav.state_epoch,
        .output_policy_id = dir.policy_id, .permit_expires_at_us = now_us + 100000u};
    input.active_permit = &permit;
    input.observations = NULL;
    input.observation_count = 0u;
    assert(guidance_update(&input, &output) == STATUS_OK);
    assert(output.reference.reference_epoch == reference_epoch);
    assert(output.guidance_status.guidance_state == GUIDANCE_STATE_ACTIVE);
    input.active_permit = NULL;

    int reached = 0;
    input.observations = rays;
    input.observation_count = 4u;
    for (unsigned tick = 0u; tick < 310u && !reached; ++tick) {
        const ProductMotionPoint next = output.reference.points[0].point;
        for (unsigned i = 0u; i < 3u; ++i) {
            nav.core.position_ned_m[i] = next.position_ned_m[i];
            nav.core.velocity_ned_mps[i] = next.velocity_ned_mps[i];
            nav.core.acceleration_ned_mps2[i] = next.acceleration_ned_mps2[i];
        }
        now_us += PRODUCT_PREVIEW_STEP_US;
        refresh_inputs(&input, &nav, &dir, &envelope, &authority, &mission);
        for (unsigned i = 0u; i < 4u; ++i)
            rays[i].header = header(MSG_PRODUCT_OBSTACLE_OBSERVATION, SOURCE_COMPANION, 500000u);
        assert(guidance_update(&input, &output) == STATUS_OK);
        if (output.guidance_status.guidance_state != GUIDANCE_STATE_READY)
            fprintf(stderr, "M5 rolling preview rejected at tick %u, reason %u, constraint %u\n",
                tick, output.guidance_status.reason_code, output.feasibility.violated_constraint_id);
        assert(output.guidance_status.guidance_state == GUIDANCE_STATE_READY);
        reached = fabsf(nav.core.position_ned_m[0] - 0.75f) <= 0.15f &&
                  fabsf(nav.core.velocity_ned_mps[0]) < 0.01f;
    }
    assert(reached);

    input.observations = NULL;
    input.observation_count = 0u;
    now_us += 500001u;
    refresh_inputs(&input, &nav, &dir, &envelope, &authority, &mission);
    ++dir.directive_epoch;
    mission.directive_epoch = dir.directive_epoch;
    assert(guidance_update(&input, &output) == STATUS_OK);
    assert(output.guidance_status.guidance_state == GUIDANCE_STATE_REJECTED);
    assert(output.reference.point_count == 0u);

    for (unsigned i = 0u; i < 4u; ++i)
        rays[i].header = header(MSG_PRODUCT_OBSTACLE_OBSERVATION, SOURCE_COMPANION, 500000u);
    input.observations = rays;
    input.observation_count = 4u;
    assert(guidance_update(&input, &output) == STATUS_OK);
    assert(output.guidance_status.guidance_state == GUIDANCE_STATE_READY);

    ProductObstacleObservation obstacle = {
        .header = header(MSG_PRODUCT_OBSTACLE_OBSERVATION, SOURCE_COMPANION, 500000u),
        .observation_id = 5u, .sensor_instance_id = 1u, .source_health_epoch = 1u,
        .origin_id = 1u, .state_epoch = 1u, .confidence_0_to_1 = 1.0f,
        .observation_kind = PRODUCT_OBS_OCCUPIED_PRIMITIVE, .shape_kind = PRODUCT_OBS_SHAPE_SPHERE,
        .obstacle_half_extent_m = {0.2f, 0.2f, 0.2f},
    };
    for (unsigned i = 0u; i < 3u; ++i)
        obstacle.obstacle_center_ned_m[i] = nav.core.position_ned_m[i];
    const ProductObstacleObservation mixed_batch[] = {obstacle, rays[0], rays[1], rays[2], rays[3]};
    input.observations = mixed_batch;
    input.observation_count = sizeof(mixed_batch) / sizeof(mixed_batch[0]);
    assert(guidance_update(&input, &output) == STATUS_OK);
    assert(output.guidance_status.guidance_state == GUIDANCE_STATE_REJECTED);
    assert(output.reference.point_count == 0u);
#endif
    assert(guidance_stop() == STATUS_OK);
#ifdef FLIGHT_M5_HOST_PLANNER
    check_automatic_avoidance(&config, nav, dir, envelope, authority, mission, rays);
#endif
    check_landing_probe(&config, nav, dir, envelope, authority, mission, 1u);
    check_landing_probe(&config, nav, dir, envelope, authority, mission, 0u);
    puts("M5 optional guidance profile: PASS");
}
