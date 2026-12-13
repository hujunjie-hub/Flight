#ifndef SIL_QUAD_PLANT_H
#define SIL_QUAD_PLANT_H

#include "product_contract/product_contract.h"
#include <math.h>
#include <stdbool.h>

typedef struct {
    float position[3], velocity[3], acceleration[3];
    float attitude[4], rate[3], thrust[4];
    bool contact;
} SilQuadPlant;

/* Deterministic rigid body with motor lag, aerodynamic damping and a
 * flat contact plane. Only accepted simulated ESC frames drive it. */
static void sil_quad_step(SilQuadPlant *plant, const ProductControllerConfigPayload *config,
                          const float target_thrust[4], float dt)
{
    const float gravity = 9.80665f;
    float collective = 0.0f, torque[3] = {0};
    for (unsigned i = 0; i < 4u; ++i) {
        plant->thrust[i] += dt / (0.03f + dt) * (target_thrust[i] - plant->thrust[i]);
        collective += plant->thrust[i];
        torque[0] -= config->motor_position_frd_m[i][1] * plant->thrust[i];
        torque[1] += config->motor_position_frd_m[i][0] * plant->thrust[i];
        torque[2] += config->motor_yaw_torque_ratio_m[i] * plant->thrust[i];
    }
    for (unsigned i = 0; i < 3u; ++i)
        plant->rate[i] += dt * (torque[i] / config->inertia_frd_kgm2[4u*i] - 0.8f * plant->rate[i]);

    const float w = plant->attitude[0], x = plant->attitude[1];
    const float y = plant->attitude[2], z = plant->attitude[3];
    const float p = plant->rate[0], q = plant->rate[1], r = plant->rate[2];
    plant->attitude[0] += 0.5f * dt * (-x*p - y*q - z*r);
    plant->attitude[1] += 0.5f * dt * (w*p + y*r - z*q);
    plant->attitude[2] += 0.5f * dt * (w*q + z*p - x*r);
    plant->attitude[3] += 0.5f * dt * (w*r + x*q - y*p);
    float norm_sq = 0.0f;
    for (unsigned i = 0; i < 4u; ++i)
        norm_sq += plant->attitude[i] * plant->attitude[i];
    const float norm = sqrtf(norm_sq);
    for (unsigned i = 0; i < 4u; ++i)
        plant->attitude[i] /= norm;

    const float body_down[3] = {2.0f * (x*z + w*y), 2.0f * (y*z - w*x), 1.0f - 2.0f * (x*x + y*y)};
    for (unsigned i = 0; i < 3u; ++i) {
        plant->acceleration[i] = (i == 2u ? gravity : 0.0f) -
                                 collective / config->mass_kg * body_down[i] - 0.5f * plant->velocity[i];
        plant->velocity[i] += dt * plant->acceleration[i];
        plant->position[i] += dt * plant->velocity[i];
    }
    plant->contact = plant->position[2] >= 0.0f;
    if (plant->contact) {
        plant->position[2] = 0.0f;
        for (unsigned i = 0; i < 3u; ++i) {
            plant->velocity[i] = 0.0f;
            plant->acceleration[i] = 0.0f;
        }
    }
}

#endif
