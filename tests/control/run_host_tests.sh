#!/usr/bin/env sh
set -eu

root=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
cd "$root"
binary=$(mktemp)
trap 'rm -f "$binary"' EXIT HUP INT TERM

control=middleware/model/control
inner=$control/inner_loop/quad_x4
outer=$control/outer_loop/quad_x4
fms=middleware/model/fms/quad_x4

host_cc() {
    # Intentionally split the extra flags so CI can instrument the test binaries.
    # shellcheck disable=SC2086
    "${CC:-cc}" "$@" ${EXTRA_CFLAGS:-}
}

host_cc -std=c99 -O2 -Wall -Wextra -Werror -ffp-contract=off -DFLIGHT_HOST_TEST \
    -ffunction-sections -fdata-sections \
    -I middleware/contracts -I "$control" -I "$inner" \
    -I middleware/model/fms -I "$fms" \
    tests/control/test_nmpc_adrc.c \
    "$outer/mpc_solver/nmpc.c" \
    "$outer/mpc_solver/mpc.c" \
    "$outer/position_tracking/control_reference.c" \
    "$outer/position_tracking/position_control.c" \
    "$outer/prediction_model/control_model.c" \
    "$inner/attitude_rate_control/controller.c" \
    "$inner/attitude_rate_control/attitude_math.c" \
    "$inner/attitude_rate_control/rate_adrc.c" \
    "$inner/control_allocation/control_allocation.c" \
    "$inner/simulation_config/quad_x4_controller_sim_config.c" \
    "$fms/flight_safety/fms_safety.c" "$fms/flight_safety/actuation_permit.c" \
    "$fms/flight_state_machine/fms.c" \
    -Wl,--gc-sections -lm -o "$binary"
"$binary"

guidance=middleware/guidance
plan=$guidance/trajectory_planning
for variant in default advanced; do
    set --
    if [ "$variant" = advanced ]; then
        set -- -DFLIGHT_M5_HOST_PLANNER \
            "$plan/m5_advanced_guidance.c" "$plan/m5_local_map.c" \
            "$plan/m5_kinodynamic_astar.c" "$plan/m5_time_scaler.c" \
            "$plan/m5_path_smoother.c" "$plan/minimum_jerk_optimizer.c" \
            "$plan/m5_trajectory_safety.c"
    fi
    host_cc -std=c11 -O2 -Wall -Wextra -Werror -ffp-contract=off \
        -frounding-math -fexcess-precision=standard \
        -I middleware/contracts -I "$guidance" -I middleware/model/fms \
        tests/control/test_m5_optional.c \
        "$guidance/guidance_update/guidance.c" "$guidance/guidance_update/guidance_config.c" \
        "$guidance/guidance_update/guidance_input_checks.c" "$guidance/pilot_and_landing/pilot_and_landing.c" \
        "$plan/mission_trajectory.c" "$plan/trajectory_math.c" "$plan/trajectory_validation.c" \
        middleware/model/fms/geofence_geometry/geofence_geometry.c "$@" -lm -o "$binary"
    "$binary"
done

build_pipeline() {
host_cc -std=c11 -O2 -Wall -Wextra -Werror -ffp-contract=off \
    -frounding-math -fexcess-precision=standard -ffunction-sections -fdata-sections \
    -DFLIGHT_M5_SOFTWARE_TEST -DFLIGHT_HOST_TEST -DRT_TICK_PER_SECOND=1000 "$@" \
    -I applications/runtime -I applications/tasks -I tests/runtime/stubs \
    -I middleware/contracts -I middleware/sensor -I sensor_device -I "$guidance" \
    -I "$control" -I "$inner" -I middleware/model/fms -I "$fms" \
    -I middleware/actuator middleware/actuator/output_guard/actuator_guard.c \
    tests/control/test_m5_software_pipeline.c \
    applications/runtime/runtime_data.c applications/runtime/runtime_data_snapshot.c \
    applications/runtime/runtime_fault_summary.c \
    applications/tasks/mission/task_mission.c applications/tasks/mpc/task_mpc.c \
    applications/tasks/actuator/task_actuator.c \
    "$guidance/guidance_update/guidance.c" "$guidance/guidance_update/guidance_config.c" \
    "$guidance/guidance_update/guidance_input_checks.c" "$guidance/pilot_and_landing/pilot_and_landing.c" \
    "$plan/mission_trajectory.c" "$plan/trajectory_math.c" "$plan/trajectory_validation.c" \
    "$plan/m5_advanced_guidance.c" "$plan/m5_local_map.c" "$plan/m5_kinodynamic_astar.c" \
    "$plan/m5_time_scaler.c" "$plan/m5_path_smoother.c" "$plan/minimum_jerk_optimizer.c" \
    "$plan/m5_trajectory_safety.c" middleware/model/fms/geofence_geometry/geofence_geometry.c \
    "$fms/flight_state_machine/fms.c" "$fms/flight_policy/quad_x4_product_config.c" \
    "$fms/flight_policy/quad_x4_fms.c" \
    "$fms/flight_safety/fms_safety.c" "$fms/flight_safety/actuation_permit.c" "$fms/flight_safety/ground_stop_adapter.c" \
    "$fms/mission_lifecycle/mission_lifecycle.c" "$fms/operator_authority/operator_authority.c" \
    "$control/control_interface.c" "$outer/mpc_solver/nmpc.c" "$outer/mpc_solver/mpc.c" \
    "$outer/position_tracking/control_reference.c" "$outer/position_tracking/position_control.c" \
    "$outer/prediction_model/control_model.c" "$inner/attitude_rate_control/controller.c" \
    "$inner/attitude_rate_control/attitude_math.c" "$inner/attitude_rate_control/rate_adrc.c" \
    "$inner/control_allocation/control_allocation.c" "$inner/simulation_config/quad_x4_controller_sim_config.c" \
    -Wl,--gc-sections -lm -o "$binary"
}
# Synthetic pack thresholds exercise the native hardware qualification path.
build_pipeline -DFLIGHT_M5_HOST_PLANNER -DFLIGHT_POWER_TASK_TEST -DFLIGHT_INA228 \
    -DBSP_USING_HARD_I2C2 -DFLIGHT_REQUIRE_BATTERY_POLICY \
    -DFLIGHT_INA228_ADDRESS=0x40 -DFLIGHT_INA228_SHUNT_UOHM=500 \
    -DFLIGHT_BATTERY_ARM_MV=11000 -DFLIGHT_BATTERY_LOW_MV=10500 -DFLIGHT_BATTERY_CRITICAL_MV=10000 \
    applications/tasks/sensor/task_power.c sensor_device/pmu/ina228.c sensor_device/pmu/ina228_device.c \
    middleware/sensor/sample_acquisition/battery_voltage.c
"$binary"
"$binary" --onboard
"$binary" --position-hold-loss
"$binary" --position-hold-timeout
"$binary" --position-hold-actuator-fault
"$binary" --position-hold-fence-loss
"$binary" --native-safety-inputs
"$binary" --ina228-power-policy
"$binary" --revocation-retry
for scenario in actuator staged-actuator stale-power low-power expired-home navigation control-return; do
    "$binary" "--combined-$scenario"
done
build_pipeline
for scenario in land return mission fault; do
    "$binary" "--sil-$scenario"
done

host_cc -std=c99 -O2 -Wall -Wextra -Werror -Wno-unused-function \
    -I middleware/contracts -I middleware/param -I middleware/protocol \
    tests/control/test_parameter_restart.c middleware/param/parameter_store.c \
    -lm -o "$binary"
"$binary"

calibration_journal=middleware/storage/calibration_journal
host_cc -std=c99 -O2 -Wall -Wextra -Werror -I "$calibration_journal" \
    tests/control/test_calibration_journal.c "$calibration_journal/calibration_journal.c" \
    -o "$binary"
"$binary"
