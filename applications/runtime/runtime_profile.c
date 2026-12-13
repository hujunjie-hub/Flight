#include "runtime_profile.h"
#include "runtime_internal.h"
#include "runtime_battery_config.h"
#include "sample_acquisition/sensor_input.h"
#include "ins_interface.h"
#include "control_interface.h"
#include "fms_interface.h"
#include "guidance_update/guidance.h"
#include <math.h>
#include <string.h>

#if defined(FLIGHT_HOST_SIL)
#if !defined(FLIGHT_HOST_TEST) || defined(__arm__) || defined(__thumb__)
#error "The Host SIL fixture requires a host test build"
#endif
void flight_sil_configure_controller(ProductControllerConfig *controller);
#endif

void runtime_profile_load_defaults(RuntimeConfig *out)
{
    memset(out, 0, sizeof(*out));
    out->provisional = 1u;
    out->profile = (ProductProfile){
        .product_profile_id = PRODUCT_PROFILE_ID,
        .profile_version = PRODUCT_CONTRACT_REVISION,
        .profile_hash = PRODUCT_PROFILE_ID,
        .nav_layout_id = PRODUCT_NAV_LAYOUT_ID,
        .motion_reference_layout_id = PRODUCT_MOTION_REFERENCE_LAYOUT_ID,
        .actuator_layout_id = PRODUCT_ACTUATOR_LAYOUT_ID,
        .fms_policy_id = fms_selected_policy_id(),
        .estimator_impl_id = PRODUCT_ESTIMATOR_IMPL_ID,
        .guidance_impl_id = PRODUCT_GUIDANCE_IMPL_ID,
        .controller_impl_id = PRODUCT_CONTROLLER_IMPL_ID,
        .actuator_adapter_id = PRODUCT_ACTUATOR_ADAPTER_ID,
        .control_model_id = PRODUCT_CONTROL_MODEL_ID,
    };
    ins_sim_config(&out->estimator);
    /* Use a provisional local origin until GNSS supplies a valid candidate. */
#ifdef FLIGHT_HOST_SIL
    out->estimator.payload.initial_origin_valid_mask = 3u;
#else
    out->estimator.payload.initial_origin_valid_mask = 1u;
#endif
    out->estimator.payload.initial_latitude_deg = 0;
    out->estimator.payload.initial_longitude_deg = 0;
    out->estimator.payload.initial_ellipsoid_height_m = 0;
    out->estimator.payload.aiding_mask &= ~PRODUCT_AIDING_MAG;
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_SIM_LINK)
    /* Virtual sensors carry their own field in body FRD and model variance. */
    out->estimator.payload.aiding_mask |= PRODUCT_AIDING_MAG;
#endif

    control_sim_config(&out->controller);
#ifdef FLIGHT_HOST_SIL
    flight_sil_configure_controller(&out->controller);
#endif
    fms_default_config(&out->fms);
    out->fms.payload.output_policy_id = FLIGHT_OUTPUT_POLICY_ID;
    out->fms.payload.verified_input_mask = FLIGHT_VERIFIED_INPUT_MASK;
    guidance_default_config(&out->guidance);
    out->guidance.payload.mass_kg = out->controller.payload.mass_kg;
    out->guidance.payload.gravity_mps2 = 9.80665f;
    out->actuator.profile_hash = out->profile.profile_hash;
    out->actuator.config_version = 1u;
    out->actuator.payload.output_policy_id = FLIGHT_OUTPUT_POLICY_ID;
    out->actuator.payload.esc_bit_rate = 300000u;
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_BENCH_CLOSED_LOOP)
    /* SIM_CONTROLLED_STOP requires the calibration identity and a monotone
     * thrust curve that BENCH_INHIBIT never reads. The bench dry-run fixture
     * uses a curve sized so a 5 N demand sits at its midpoint
     * and the guard's clamp/slew path is exercised. The flight image carries the
     * product calibration instead and never compiles this block. */
    out->actuator.calibration_hash = 1u;
    out->actuator.calibration_set_id = 1u;
    out->actuator.payload.calibration_version = 1u;
    for (unsigned motor = 0; motor < PRODUCT_ACTUATOR_COUNT; ++motor)
    {
        out->actuator.payload.motor_to_timer_channel[motor] = (uint8_t)(motor + 1u);
        out->actuator.payload.thrust_curve_count[motor] = 2u;
        out->actuator.payload.thrust_curve_n[motor][0] = 0.0f;
        out->actuator.payload.thrust_curve_n[motor][1] = 10.0f;
        out->actuator.payload.dshot_curve_code[motor][0] = 48u;
        out->actuator.payload.dshot_curve_code[motor][1] = 2047u;
        out->actuator.payload.min_thrust_n[motor] = 0.0f;
        out->actuator.payload.max_thrust_n[motor] = 10.0f;
        out->actuator.payload.max_slew_nps[motor] = 100.0f;
    }
#endif

    sensor_imu_default_encoding(&out->imu);
    out->imu.pipeline_delay_uncertainty_us = 1u;
    out->imu.calibration_version = 1u;
    for (unsigned axis = 0; axis < 3u; ++axis)
    {
        out->imu.gyro_scale[axis] = out->imu.accel_scale[axis] = 1;
        out->imu.gyro_misalignment[axis][axis] = out->imu.accel_misalignment[axis][axis] = 1;
        out->imu.install_rotation[axis][axis] = 1;
    }
}

bool runtime_profile_matches(const RuntimeConfig *candidate)
{
    const uint32_t profile_hash = candidate->profile.profile_hash;
    const float mass_kg = candidate->controller.payload.mass_kg;

    return candidate->provisional == 1u &&
        candidate->profile.product_profile_id == PRODUCT_PROFILE_ID &&
        candidate->profile.profile_version == PRODUCT_CONTRACT_REVISION &&
        profile_hash == PRODUCT_PROFILE_ID &&
        candidate->estimator.profile_hash == profile_hash && candidate->estimator.config_version &&
        candidate->controller.profile_hash == profile_hash && candidate->controller.config_version &&
        candidate->fms.profile_hash == profile_hash && candidate->fms.config_version &&
        candidate->guidance.profile_hash == profile_hash && candidate->guidance.config_version &&
        candidate->actuator.profile_hash == profile_hash && candidate->actuator.config_version &&
        candidate->fms.payload.verified_input_mask == FLIGHT_VERIFIED_INPUT_MASK &&
        candidate->fms.payload.output_policy_id == FLIGHT_OUTPUT_POLICY_ID &&
        candidate->actuator.payload.output_policy_id == FLIGHT_OUTPUT_POLICY_ID &&
        isfinite(mass_kg) && mass_kg > 0.0f && candidate->guidance.payload.mass_kg == mass_kg;
}

bool runtime_bench_inhibit_active(void)
{
#if defined(FLIGHT_HOST_SIL) || defined(FLIGHT_BENCH_CLOSED_LOOP)
    return false;
#else
    return FLIGHT_OUTPUT_POLICY_ID == 1u && runtime_running();
#endif
}

#ifdef FLIGHT_NOR_LOG_ENABLE
bool runtime_nor_writes_allowed(void)
{
#ifdef FLIGHT_BENCH_CLOSED_LOOP
    /* The closed-loop bench image still has no flight authorization, so the
     * NOR event journal remains the durable record even though the actuator
     * policy is SIM_CONTROLLED_STOP for the dry-run loop. */
    return runtime_running();
#else
    return runtime_bench_inhibit_active();
#endif
}
#endif
