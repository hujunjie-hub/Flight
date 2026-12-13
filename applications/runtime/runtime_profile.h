#ifndef FLIGHT_RUNTIME_PROFILE_H
#define FLIGHT_RUNTIME_PROFILE_H

#include "ports/port_api.h"
#include "sample_normalization/sensor_sample.h"
#include <stdbool.h>

/* Host SIL and the closed-loop bench exercise the M4->M5->M6->M7 chain
 * with SIM_CONTROLLED_STOP. A flight build uses BENCH_INHIBIT. */
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_BENCH_CLOSED_LOOP)
#define FLIGHT_OUTPUT_POLICY_ID 2u
#define FLIGHT_VERIFIED_INPUT_MASK ((1u << PREARM_ID_COUNT) - 1u)
#else
#define FLIGHT_OUTPUT_POLICY_ID 1u
#define FLIGHT_VERIFIED_INPUT_MASK 0u
#endif
#if defined(FLIGHT_MAG_AIDING_UNCALIBRATED) && FLIGHT_OUTPUT_POLICY_ID != 1u
#error "Uncalibrated magnetic aiding requires BENCH_INHIBIT"
#endif

typedef struct {
    ProductProfile profile;
    ProductEstimatorConfig estimator;
    ProductControllerConfig controller;
    ProductFmsConfig fms;
    ProductGuidanceConfig guidance;
    ProductActuatorConfig actuator;
    sensor_imu_config_t imu;
    uint32_t provisional;
} RuntimeConfig;

void runtime_profile_load_defaults(RuntimeConfig *config);
bool runtime_profile_matches(const RuntimeConfig *config);

#endif
