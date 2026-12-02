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

"${CC:-cc}" -std=c99 -O2 -Wall -Wextra -Werror -ffp-contract=off -DFLIGHT_HOST_TEST \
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

"${CC:-cc}" -std=c99 -O2 -Wall -Wextra -Werror -Wno-unused-function \
    -I middleware/contracts -I middleware/param -I middleware/protocol \
    tests/control/test_parameter_restart.c middleware/param/parameter_store.c \
    -lm -o "$binary"
"$binary"

calibration_journal=middleware/storage/calibration_journal
"${CC:-cc}" -std=c99 -O2 -Wall -Wextra -Werror -I "$calibration_journal" \
    tests/control/test_calibration_journal.c "$calibration_journal/calibration_journal.c" \
    -o "$binary"
"$binary"
