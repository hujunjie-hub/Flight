#ifndef FLIGHT_TEST_NMPC_FIXTURE_H
#define FLIGHT_TEST_NMPC_FIXTURE_H

#include <string.h>
#include "../../middleware/model/control/outer_loop/quad_x4/mpc_solver/nmpc.h"

typedef struct {
    ProductControllerConfig config;
    NavigationSnapshot navigation;
    MotionReference reference;
    SafetyEnvelope envelope;
    ControlModelView model;
    ControllerInput input;
} NmpcFixture;

static Status nmpc_fixture_init(NmpcFixture *fixture)
{
    memset(fixture, 0, sizeof(*fixture));
    control_backend_sim_config(&fixture->config);
    fixture->navigation.core.q_nb_wxyz[0] = 1.0f;
    fixture->navigation.core.valid_mask = 0xffu;
    ProductSafetyEnvelopePayload *bounds = &fixture->envelope.vehicle_extension;
    bounds->valid_mask = 0x7fu;
    bounds->max_tilt_rad = 0.5f;
    bounds->min_total_thrust_n = 4.0f;
    bounds->max_total_thrust_n = 30.0f;
    for (unsigned axis = 0; axis < 3; ++axis) {
        bounds->max_velocity_ned_mps[axis] = 4.0f;
        bounds->max_acceleration_ned_mps2[axis] = 3.0f;
        bounds->max_jerk_ned_mps3[axis] = 15.0f;
        bounds->max_body_rate_frd_radps[axis] = 2.0f;
    }
    fixture->input.navigation = &fixture->navigation;
    fixture->input.safety_envelope = &fixture->envelope;
    fixture->input.control_model_view = &fixture->model;
    fixture->input.reference = &fixture->reference;
    fixture->input.control_time_us = 1000000u;
    fixture->reference.header.timestamp_sample_us = fixture->input.control_time_us;
    fixture->reference.point_count = PRODUCT_PREVIEW_COUNT;
    fixture->reference.anchor.valid_mask = fixture->reference.anchor.point.valid_mask = 31u;
    for (unsigned i = 0; i < PRODUCT_PREVIEW_COUNT; ++i) {
        fixture->reference.points[i] = fixture->reference.anchor;
        fixture->reference.points[i].offset_us = (i + 1u) * PRODUCT_PREVIEW_STEP_US;
    }
    return control_backend_model_get_constraints(&fixture->envelope, &fixture->model.bounds);
}

static void nmpc_fixture_reference(NmpcFixture *fixture, float north, float east)
{
    fixture->reference.anchor.point.position_ned_m[0] = north;
    fixture->reference.anchor.point.position_ned_m[1] = east;
    for (unsigned i = 0; i < PRODUCT_PREVIEW_COUNT; ++i)
        fixture->reference.points[i].point = fixture->reference.anchor.point;
}

#endif
