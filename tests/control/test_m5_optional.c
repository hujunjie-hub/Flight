#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "guidance_update/guidance_internal.h"
#include "guidance_update/guidance.h"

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
    puts("M5 optional guidance profile: PASS");
}
