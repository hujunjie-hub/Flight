#ifndef FLIGHT_NMPC_H
#define FLIGHT_NMPC_H

#include "control_backend.h"

enum { NMPC_PERIOD_US = 20000u, NMPC_DEADLINE_US = 2000u };

typedef struct {
    float acceleration[3];
    float constraint_violation;
    float cost;
    float step_norm;
} NmpcResult;

/* Single-owner workspace. Reset only when the worker is stopped. */
Status nmpc_plan(const ControllerInput *input,
                 const ProductControllerConfigPayload *config,
                 const float previous_accel[3], uint64_t deadline_us, NmpcResult *result);
Status nmpc_limit_acceleration(const float requested[3], const float previous[3], float dt,
                               const SafetyEnvelope *envelope, float mass_kg, float out[3]);

#endif
