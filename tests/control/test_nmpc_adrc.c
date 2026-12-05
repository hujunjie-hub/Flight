#include "nmpc_fixture.h"
#include "attitude_rate_control/controller_internal.h"
#include "flight_state_machine/fms_internal.h"

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>

static uint64_t test_clock_us;

Status clock_now_us(uint64_t *now)
{
    *now = test_clock_us;
    return STATUS_OK;
}

Status clock_read(ClockInstant *instant)
{
    memset(instant, 0, sizeof(*instant));
    instant->boot_id = 1u;
    instant->time_epoch = 1u;
    instant->monotonic_us = test_clock_us;
    return STATUS_OK;
}

static void fixture_stamp(ContractHeader *header, uint32_t source)
{
    header->schema_major = CONTRACT_SCHEMA_MAJOR;
    header->schema_minor = CONTRACT_SCHEMA_MINOR;
    header->profile_id = PRODUCT_PROFILE_ID;
    header->source_id = source;
    header->clock_domain_id = CLOCK_DOMAIN_FCU_MONOTONIC;
    header->frame_id = FRAME_LOCAL_NED;
    header->boot_id = 1u;
    header->time_epoch = 1u;
    header->timestamp_sample_us = header->timestamp_publish_us = test_clock_us;
    header->valid_until_us = test_clock_us + 100000u;
    header->timestamp_quality = TIMESTAMP_QUALITY_HARDWARE_CAPTURED;
    header->timestamp_flags = TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED;
    header->validity_flags = VALIDITY_PAYLOAD_VALID | VALIDITY_TIME_VALID;
}

/* Simple rigid-body plant. The controller receives evolving state and
 * drives the plant through its four actual allocated thrust commands. */
static void step_control_plant(NavStateCore *nav, const ProductControllerConfigPayload *model,
                               const float motor_thrust_n[4])
{
    const float dt = 0.001f;
    float torque[3] = {0.018f, -0.012f, 0.007f};
    float thrust = 0.0f;
    for (unsigned motor = 0; motor < 4; ++motor) {
        const float force = motor_thrust_n[motor];
        thrust += force;
        torque[0] -= model->motor_position_frd_m[motor][1] * force;
        torque[1] += model->motor_position_frd_m[motor][0] * force;
        torque[2] += model->motor_yaw_torque_ratio_m[motor] * force;
    }
    float *rate = nav->body_rate_frd_radps;
    for (unsigned axis = 0; axis < 3; ++axis)
        rate[axis] += dt * (torque[axis] - 0.02f * rate[axis]) /
                     model->inertia_frd_kgm2[axis * 4u];

    float *q = nav->q_nb_wxyz;
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    const float p = rate[0], r = rate[1], s = rate[2];
    q[0] += 0.5f * dt * (-x*p - y*r - z*s);
    q[1] += 0.5f * dt * ( w*p + y*s - z*r);
    q[2] += 0.5f * dt * ( w*r + z*p - x*s);
    q[3] += 0.5f * dt * ( w*s + x*r - y*p);
    const float norm = sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3]);
    for (unsigned axis = 0; axis < 4; ++axis)
        q[axis] /= norm;
    const float down[3] = {
        2.0f * (q[1]*q[3] + q[0]*q[2]),
        2.0f * (q[2]*q[3] - q[0]*q[1]),
        1.0f - 2.0f * (q[1]*q[1] + q[2]*q[2])
    };
    for (unsigned axis = 0; axis < 3; ++axis) {
        float *velocity = &nav->velocity_ned_mps[axis];
        const float acceleration = (axis == 2u ? 9.80665f : 0.0f) -
            thrust / model->mass_kg * down[axis] - 0.25f * *velocity;
        nav->acceleration_ned_mps2[axis] = acceleration;
        nav->position_ned_m[axis] += dt * *velocity + 0.5f * dt * dt * acceleration;
        *velocity += dt * acceleration;
    }
}

static void test_control_entry_points(bool plant)
{
    static NmpcFixture fixture;
    static ControllerOutput output;
    VehicleDirective directive = {0};
    ActuationPermit permit = {0};
    AuthorityStatus authority = {0};
    GuidanceStatus guidance = {0};
    ActuatorStatus actuator = {0};
    ActuatorCapability capability = {0};
    ActuatorCommitReceipt receipt = {0};
    NmpcFeedback feedback;
    const OperatingPoint point = {0};
    assert(nmpc_fixture_init(&fixture) == STATUS_OK);
    nmpc_fixture_reference(&fixture, 0.4f, -0.3f);
    assert(control_backend_init(&fixture.config) == STATUS_OK);
    fixture.input.directive = &directive;
    fixture.input.authority_status = &authority;
    fixture.input.actuation_permit = &permit;
    fixture.input.guidance_status = &guidance;
    fixture.input.actuator_status = &actuator;
    fixture.input.actuator_capability = &capability;
    fixture.navigation.state_epoch = fixture.navigation.origin_id = 1u;
    fixture.reference.state_epoch = fixture.reference.origin_id = 1u;
    fixture.reference.reference_epoch = fixture.reference.directive_epoch =
        fixture.reference.authority_epoch = fixture.reference.reference_id = 1u;
    fixture.reference.reference_kind = GUIDANCE_REFERENCE_TRAJECTORY;
    guidance.state_epoch = guidance.origin_id = guidance.authority_epoch =
        guidance.directive_epoch = guidance.reference_epoch = guidance.reference_id = 1u;
    guidance.guidance_state = GUIDANCE_STATE_ACTIVE;
    guidance.reference_kind = GUIDANCE_REFERENCE_TRAJECTORY;
    authority.authority_epoch = 1u;
    directive.authority_epoch = directive.directive_epoch = directive.state_epoch = 1u;
    directive.operation_code = PRODUCT_OP_HOLD;
    fixture.envelope.envelope_epoch = fixture.envelope.safety_envelope_id = 1u;
    directive.safety_envelope_id = fixture.envelope.safety_envelope_id;
    permit.permit_epoch = permit.authority_epoch = permit.directive_epoch =
        permit.state_epoch = permit.reference_epoch = 1u;
    permit.permit_flags = PERMIT_SCOPE_CONTROL_ACTIVE;
    actuator.available_mask = capability.available_mask = 15u;
    actuator.actuator_layout_id = capability.actuator_layout_id = PRODUCT_ACTUATOR_LAYOUT_ID;
    for (unsigned motor = 0; motor < 4; ++motor) {
        capability.vehicle_extension.max_thrust_n[motor] = 8.0f;
        capability.vehicle_extension.max_slew_nps[motor] = 10000.0f;
    }

    unsigned solved = 0;
    const unsigned ticks = plant ? 8001u : 2061u;
    for (unsigned tick = 0; tick < ticks; ++tick) {
        test_clock_us = 2000000u + 1000u * tick;
        const unsigned phase = tick % 40u;
        test_clock_us += 5u * (phase <= 20u ? phase : 40u - phase);
        /* Every IMU interval is valid. Worker intervals alternate 20.1/19.9 ms. */
        fixture.input.control_time_us = fixture.input.evaluation_time_us = test_clock_us;
        fixture_stamp(&fixture.navigation.header, SOURCE_M3);
        fixture_stamp(&fixture.reference.header, SOURCE_M5);
        fixture_stamp(&guidance.header, SOURCE_M5);
        fixture_stamp(&directive.header, SOURCE_M4);
        fixture_stamp(&authority.header, SOURCE_M4);
        fixture_stamp(&permit.header, SOURCE_M4);
        fixture_stamp(&fixture.envelope.header, SOURCE_M4);
        fixture_stamp(&actuator.header, SOURCE_M7);
        fixture_stamp(&capability.header, SOURCE_M7);
        permit.permit_expires_at_us = directive.directive_expires_at_us =
            guidance.reference_expires_at_us = test_clock_us + 100000u;
        assert(control_backend_model_get_view(&point, 0.02f, &fixture.envelope,
                                              &fixture.model) == STATUS_OK);
        if (tick % 20u == 0u) {
            if (plant || tick <= 2000u) {
                assert(control_backend_outer_update(&fixture.input, &feedback) == STATUS_OK);
                assert(feedback.status == STATUS_OK && feedback.feasible_streak > 0u);
                ++solved;
            } else {
                fixture.reference.anchor.point.velocity_ned_mps[0] = 5.0f;
                nmpc_fixture_reference(&fixture, 0.4f, -0.3f);
                assert(control_backend_outer_update(&fixture.input, &feedback) == STATUS_OUT_OF_RANGE);
                assert(feedback.status == STATUS_OUT_OF_RANGE);
                assert(feedback.infeasible_streak == (tick - 2000u) / 20u);
            }
        }
        if (!plant)
            fixture.navigation.core.body_rate_frd_radps[0] = 0.04f * sinf(0.02f * tick);
        if (!plant && tick == 10u) {
            const ActuatorDemand *previous = &output.actuator_demand;
            fixture_stamp(&receipt.header, SOURCE_M7);
            receipt.commit_time_us = test_clock_us;
            receipt.receipt_expires_at_us = receipt.header.valid_until_us;
            receipt.result_code = ACTUATOR_RECEIPT_COMMITTED;
            receipt.applied_control_sequence = previous->control_sequence;
            receipt.permit_epoch = previous->permit_epoch;
            receipt.state_epoch = previous->state_epoch;
            receipt.reference_epoch = previous->reference_epoch;
            receipt.directive_epoch = previous->directive_epoch;
            receipt.authority_epoch = previous->authority_epoch + 1u;
            receipt.committed_demand = previous->demand;
            receipt.committed_demand.motor_thrust_n[0] += 0.1f;
            fixture.input.actuator_commit_receipt = &receipt;
        } else if (!plant && tick == 11u) {
            --receipt.authority_epoch;
        }
        if (plant && tick == 1001u) {
            fixture.navigation.header.valid_until_us = test_clock_us;
            assert(control_backend_update(&fixture.input, &output) == STATUS_STALE_DATA);
            assert(output.actuator_demand.demand.valid_mask == 0u);
            continue;
        }
        assert(control_backend_update(&fixture.input, &output) == STATUS_OK);
        assert(output.actuator_demand.demand.valid_mask == 15u);
        if (!plant && tick == 10u)
            assert(m6.last_receipt_sequence == 0u);
        if (!plant && tick == 11u) {
            assert(m6.last_receipt_sequence == receipt.applied_control_sequence);
            fixture.input.actuator_commit_receipt = NULL;
        }
        for (unsigned i = 0; i < 4; ++i)
            assert(isfinite(output.actuator_demand.demand.motor_thrust_n[i]));
        if (plant)
            step_control_plant(&fixture.navigation.core, &fixture.config.payload,
                               output.actuator_demand.demand.motor_thrust_n);
    }
    if (plant) {
        const float *position = fixture.navigation.core.position_ned_m;
        const float *velocity = fixture.navigation.core.velocity_ned_mps;
        const float error_m = hypotf(position[0] - 0.4f, position[1] + 0.3f);
        printf("M6 plant: %u solutions, horizontal error %.3f m, vertical error %.3f m, speed %.3f m/s\n",
               solved, error_m, fabsf(position[2]), hypotf(hypotf(velocity[0], velocity[1]), velocity[2]));
        assert(solved == 401u && error_m < 0.25f && fabsf(position[2]) < 0.2f);
        assert(hypotf(hypotf(velocity[0], velocity[1]), velocity[2]) < 0.2f);
    } else {
        assert(solved == 101u && feedback.infeasible_streak == 3u);
    }
    assert(control_backend_stop() == STATUS_OK);
}

static void test_nonlinear_plan(void)
{
    NmpcFixture fixture;
    NmpcResult result;
    const float zero[3] = {0};
    assert(nmpc_fixture_init(&fixture) == STATUS_OK);
    assert(nmpc_plan(&fixture.input, &fixture.config.payload, zero, 0, &result) == STATUS_OK);
    assert(fabsf(result.acceleration[0]) < 0.05f && fabsf(result.acceleration[2]) < 0.05f);

    nmpc_fixture_reference(&fixture, 2.0f, -1.5f);
    assert(nmpc_plan(&fixture.input, &fixture.config.payload, zero, 0, &result) == STATUS_OK);
    assert(result.acceleration[0] > 0.0f && result.acceleration[1] < 0.0f);
    for (unsigned i = 0; i < 3; ++i)
        assert(fabsf(result.acceleration[i]) <= 0.30001f);
    assert(result.constraint_violation <= 0.001f);

    test_clock_us = 2000000;
    assert(nmpc_plan(&fixture.input, &fixture.config.payload, zero, test_clock_us + 500u, &result) ==
           STATUS_OK);
    assert(result.constraint_violation <= 0.001f && result.step_norm == 0.0f);
    assert(nmpc_plan(&fixture.input, &fixture.config.payload, zero, test_clock_us, &result) ==
           STATUS_DEADLINE_MISSED);
    fixture.reference.anchor.point.velocity_ned_mps[0] = 5.0f;
    nmpc_fixture_reference(&fixture, 2.0f, 0.0f);
    assert(nmpc_plan(&fixture.input, &fixture.config.payload, zero, 0, &result) ==
           STATUS_OUT_OF_RANGE);

    float limited[3];
    const float excessive[3] = {35.0f, 50.0f, -42.0f};
    fixture.envelope.vehicle_extension.max_tilt_rad = 0.1f;
    assert(nmpc_limit_acceleration(excessive, zero, 0.2f, &fixture.envelope, 1.5f, limited) ==
           STATUS_OK);
    assert(hypotf(limited[0], limited[1]) <= tanf(0.1f) * (9.80665f - limited[2]) + 0.00001f);
}

static void test_adrc(void)
{
    RateAdrc observer = {0};
    const float inertia = 0.025f;
    const float disturbance = 0.12f;
    float rate = 0.0f;
    float torque = rate_adrc_torque(&observer, rate, inertia, 75.0f, 0.2f, 0.001f, 1);
    assert(torque == 0.0f);
    for (unsigned i = 0; i < 1400; ++i) {
        rate += 0.001f * (observer.previous_torque_nm + disturbance) / inertia;
        torque = rate_adrc_torque(&observer, rate, inertia, 75.0f, 0.2f, 0.001f, 0);
        observer.previous_torque_nm = torque - 0.12f * rate;
        assert(isfinite(torque) && fabsf(torque) <= 0.2f);
    }
    assert(fabsf(observer.disturbance_nm - disturbance) < 0.0005f);
    assert(fabsf(rate) < 0.002f);
}

static void test_sim_return_brakes_overshoot(void)
{
    NmpcFixture fixture;
    NmpcResult feedforward, landing;
    VehicleDirective directive = {0};
    const float previous[3] = {0};
    assert(nmpc_fixture_init(&fixture) == STATUS_OK);
    fixture.input.directive = &directive;
    fixture.navigation.core.position_ned_m[0] = -0.25f;
    fixture.navigation.core.velocity_ned_mps[0] = -0.6f;
    directive.policy_id = 2u;
    directive.operation_code = PRODUCT_OP_RETURN;
    directive.payload.target_valid_mask = PRODUCT_DIRECTIVE_TARGET_POSITION;
    assert(nmpc_plan(&fixture.input, &fixture.config.payload, previous, 0u, &feedforward) == STATUS_OK);
    directive.payload.target_valid_mask = 0u;
    assert(nmpc_plan(&fixture.input, &fixture.config.payload, previous, 0u, &landing) == STATUS_OK);
    assert(landing.acceleration[0] > 0.0f && landing.acceleration[0] <= 0.30001f);
    assert(landing.constraint_violation <= 0.001f && landing.acceleration[0] >= feedforward.acceleration[0]);
}

static void test_mission_recovers_a_missed_waypoint_stop(void)
{
    NmpcFixture fixture;
    NmpcResult feedforward, waypoint;
    VehicleDirective directive = {.policy_id = 1u};
    const float previous[3] = {0};
    assert(nmpc_fixture_init(&fixture) == STATUS_OK);
    fixture.input.directive = &directive;
    fixture.navigation.core.position_ned_m[0] = -0.25f;
    fixture.navigation.core.position_ned_m[2] = 0.24f;
    fixture.navigation.core.velocity_ned_mps[0] = -0.6f;
    fixture.navigation.core.velocity_ned_mps[2] = 0.05f;
    assert(nmpc_plan(&fixture.input, &fixture.config.payload, previous, 0u, &feedforward) == STATUS_OK);
    directive.operation_code = PRODUCT_OP_MISSION;
    assert(nmpc_plan(&fixture.input, &fixture.config.payload, previous, 0u, &waypoint) == STATUS_OK);
    assert(waypoint.acceleration[0] > 0.0f && waypoint.acceleration[2] < 0.0f);
    assert(waypoint.constraint_violation <= 0.001f && waypoint.cost < feedforward.cost);
}

static void test_stationary_target_corrects_on_first_move(void)
{
    NmpcFixture fixture;
    NmpcResult plan;
    const float previous[3] = {0};
    assert(nmpc_fixture_init(&fixture) == STATUS_OK);
    fixture.navigation.core.position_ned_m[0] = -0.50f;
    assert(nmpc_plan(&fixture.input, &fixture.config.payload, previous, 0u, &plan) == STATUS_OK);
    assert(plan.acceleration[0] >= 0.20f && plan.acceleration[0] <= 0.30001f);
    assert(plan.constraint_violation <= 0.001f);
}

static void test_stationary_landing_reduces_horizontal_drift(void)
{
    NmpcFixture fixture;
    NmpcResult cruise, landing;
    VehicleDirective directive = {.operation_code = PRODUCT_OP_RETURN, .policy_id = 1u};
    const float previous[3] = {0};
    assert(nmpc_fixture_init(&fixture) == STATUS_OK);
    fixture.input.directive = &directive;
    fixture.navigation.core.position_ned_m[0] = -0.25f;
    directive.payload.target_valid_mask = PRODUCT_DIRECTIVE_TARGET_POSITION;
    assert(nmpc_plan(&fixture.input, &fixture.config.payload, previous, 0u, &cruise) == STATUS_OK);
    directive.payload.target_valid_mask = 0u;
    assert(nmpc_plan(&fixture.input, &fixture.config.payload, previous, 0u, &landing) == STATUS_OK);
    assert(landing.acceleration[0] > cruise.acceleration[0] + 0.03f);
    assert(landing.acceleration[0] <= 0.30001f && landing.constraint_violation <= 0.001f);
}

static void test_contact_is_visible_before_landed_dwell(void)
{
    const uint32_t velocity_mask = NAV_VALID_HORIZONTAL_VELOCITY |
        NAV_VALID_VERTICAL_VELOCITY | NAV_VALID_ACCELERATION;
    FmsEngine engine = {0};
    NavigationSnapshot nav = {.core = {.valid_mask = velocity_mask}};
    NavigationCapability capability = {.capability_mask = velocity_mask};
    FmsInputs input = {.nav = &nav, .cap = &capability, .nav_ok = 1u, .cap_ok = 1u,
                       .ground_contact = GROUND_CONTACT_NO_CONTACT, .now_us = 1000000u};
    fms_land_init(&engine);
    fms_land_tick(&engine, &input);
    input.now_us += 200000u;
    fms_land_tick(&engine, &input);
    assert(engine.land.state == LANDED_STATE_IN_AIR);

    input.ground_contact = GROUND_CONTACT_CONTACT;
    input.now_us += 20000u;
    fms_land_tick(&engine, &input);
    assert(engine.land.state == LANDED_STATE_UNKNOWN);
    assert(engine.land.evidence_mask == LANDED_EVIDENCE_GROUND_CONTACT);
    input.now_us += 1980000u;
    fms_land_tick(&engine, &input);
    assert(engine.land.state == LANDED_STATE_UNKNOWN && engine.land.stable_ms == 0u);
    input.now_us += 20000u;
    fms_land_tick(&engine, &input);
    assert(engine.land.state == LANDED_STATE_LANDED && engine.land.stable_ms == 2000u);

    input.ground_contact = GROUND_CONTACT_NO_CONTACT;
    input.now_us += 20000u;
    fms_land_tick(&engine, &input);
    assert(engine.land.state != LANDED_STATE_LANDED);
}

static void test_fms_feedback(void)
{
    static FmsEngine engine;
    static NavigationSnapshot nav;
    static GuidanceStatus guidance;
    static FmsPolicy policy;
    policy.default_max_speed_mps = 8.0f;
    engine.policy = &policy;
    engine.clock.boot_id = 9u;
    engine.clock.time_epoch = 1u;
    engine.flight.arm_state = ARM_STATE_ARMED;
    engine.flight.flight_mode = FLIGHT_MODE_AUTO_MISSION;
    engine.flight.directive_epoch = 3u;
    engine.authority.epoch = 2u;
    nav.origin_id = nav.state_epoch = 6u;
    guidance.reference_epoch = 4u;
    FmsInputs input = {.nav = &nav, .nav_ok = 1u, .guidance_ok = 1u, .now_us = 1100000u};
    NmpcFeedback feedback = {.boot_id = 9u, .time_epoch = 1u, .state_epoch = 6u, .origin_id = 6u,
        .directive_epoch = 3u, .authority_epoch = 2u, .reference_epoch = 4u, .envelope_epoch = 1u,
        .job_sequence = 1u, .completed_us = 1095000u, .valid_until_us = 1195000u,
        .status = STATUS_OUT_OF_RANGE, .solver_status = CONTROL_SOLVER_PRIMAL_INFEASIBLE,
        .infeasible_streak = 3u};
    FmsInputView view = {.nmpc_feedback = &feedback, .guidance_status = &guidance,
        .presence_mask = FMS_INPUT_HAS_NMPC_FEEDBACK | FMS_INPUT_HAS_GUIDANCE_STATUS};
    feedback.boot_id = 1;
    fms_tracking_limits_update(&engine, &input, &view);
    assert(engine.tracking_envelope_epoch == 1u && engine.tracking_speed_scale == 1.0f);
    feedback.boot_id = 9;
    fms_tracking_limits_update(&engine, &input, &view);
    assert(engine.tracking_envelope_epoch == 2u && engine.tracking_speed_scale == 0.75f);
    fms_tracking_limits_update(&engine, &input, &view);
    assert(engine.tracking_envelope_epoch == 2u);
    feedback.envelope_epoch = 2u;
    feedback.job_sequence++;
    feedback.status = STATUS_OK;
    feedback.feasible_streak = 100u;
    fms_tracking_limits_update(&engine, &input, &view);
    assert(engine.tracking_envelope_epoch == 3u && engine.tracking_speed_scale == 0.875f);
    engine.flight.arm_state = ARM_STATE_DISARMED;
    fms_tracking_limits_update(&engine, &input, &view);
    assert(engine.tracking_envelope_epoch == 4u && engine.tracking_speed_scale == 1.0f);
}

static void test_sim_return_keeps_final_leg(void)
{
    static FmsEngine engine;
    static FmsPolicy policy;
    NavigationSnapshot nav = {0};
    FmsInputs input = {.nav = &nav, .nav_ok = 1u, .now_us = 1000000u};
    engine.policy = &policy;
    policy.arrival_dwell_us = 500000u;
    engine.config.payload.output_policy_id = 2u;
    engine.flight.arm_state = ARM_STATE_ARMED;
    engine.flight.flight_mode = FLIGHT_MODE_AUTO_RETURN;
    engine.flight.directive_epoch = 1u;
    engine.home.valid = 1u;
    nav.origin_id = nav.state_epoch = 1u;
    nav.core.valid_mask = NAV_VALID_HORIZONTAL_POSITION | NAV_VALID_VERTICAL_POSITION |
                         NAV_VALID_HORIZONTAL_VELOCITY | NAV_VALID_VERTICAL_VELOCITY;
    nav.core.position_ned_m[0] = 2.0f;
    nav.core.position_ned_m[2] = -2.0f;
    fms_route_segment_tick(&engine, &input);
    assert(engine.route.planned && !engine.route.active);

    nav.core.position_ned_m[0] = -4.5f;
    fms_route_segment_tick(&engine, &input);
    assert(!engine.route.active && engine.flight.directive_epoch == 1u);

    ++engine.flight.directive_epoch;
    fms_route_segment_tick(&engine, &input);
    assert(engine.route.active && engine.flight.directive_epoch == 3u);
    assert(engine.route.position_ned_m[0] == -2.25f);
    nav.core.position_ned_m[0] = -2.25f;
    engine.permit.active = 1u;
    engine.permit.scope = PERMIT_SCOPE_CONTROL_ACTIVE;
    engine.permit.directive_epoch = engine.flight.directive_epoch;
    fms_route_segment_tick(&engine, &input);
    assert(engine.route.active);
    input.now_us += policy.arrival_dwell_us;
    fms_route_segment_tick(&engine, &input);
    assert(engine.route.planned && !engine.route.active && engine.flight.directive_epoch == 4u);
}

int main(void)
{
    test_nonlinear_plan();
    test_adrc();
    test_fms_feedback();
    test_sim_return_keeps_final_leg();
    test_sim_return_brakes_overshoot();
    test_mission_recovers_a_missed_waypoint_stop();
    test_stationary_target_corrects_on_first_move();
    test_stationary_landing_reduces_horizontal_drift();
    test_contact_is_visible_before_landed_dwell();
    test_control_entry_points(false);
    test_control_entry_points(true);
    puts("PASS: NMPC constraints and cadence, ADRC disturbance rejection, FMS feedback and M6 ports");
    return 0;
}
