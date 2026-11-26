#!/usr/bin/env bash
# Host build + test run for T191-C-M5 (M5 Guidance, QUAD_X4 NONE-obstacle slice).
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
while [[ ! -f "$root/SConstruct" ]]; do
  [[ "$root" != / ]] || { echo "Flight root not found" >&2; exit 1; }
  root="$(dirname "$root")"
done
cd "${root}"

out="build/m5_host"
mkdir -p "${out}"

cflags=(
  -std=c11 -Wall -Wextra -Werror
  -fno-fast-math -fno-unsafe-math-optimizations
  -ffp-contract=off -frounding-math -fexcess-precision=standard
  -DFLIGHT_HOST_TEST -DFLIGHT_M5_HOST_PLANNER -DFLIGHT_M5_SAFETY_TEST_API
  -Imiddleware/model/fms
  -Imiddleware/model/fms/quad_x4
  -Imiddleware/contracts
  -Imiddleware/guidance
  -Itests/guidance
  # M6 reference sampler: the real consumer curve used by S06-086 (MR-009).
  -Imiddleware/model/control
  -Imiddleware/model/control/inner_loop
  -Imiddleware/model/control/inner_loop/quad_x4
  -Imiddleware/model/control/outer_loop
)

consumer_src=middleware/model/control/outer_loop/quad_x4/position_tracking/control_reference.c
product_config_src=middleware/model/fms/quad_x4/flight_policy/quad_x4_product_config.c

gcc "${cflags[@]}" ${EXTRA_CFLAGS:-} \
  middleware/model/fms/geofence_geometry/geofence_geometry.c \
  "${product_config_src}" \
  middleware/guidance/*/*.c \
  "${consumer_src}" \
  tests/guidance/test_m5_main.c \
  -lm -o "${out}/m5_host_tests"

# Build an uninstrumented shared object for the independent Python Fraction
# oracle. The primary C suite above still runs with EXTRA_CFLAGS (including
# ASan/UBSan in the sanitizer job); loading an ASan DSO into Python would
# otherwise depend on runtime preload order.
gcc "${cflags[@]}" -fPIC -shared -Wl,--no-undefined \
  middleware/model/fms/geofence_geometry/geofence_geometry.c \
  "${product_config_src}" \
  middleware/guidance/*/*.c \
  "${consumer_src}" \
  tests/guidance/test_m5_main.c \
  -lm -o "${out}/libm5_safety_oracle.so"

"${out}/m5_host_tests"

# Run the focused MR-009 branch and consumer-path tests in the same CI job.
bash tests/guidance/run_mr009_focus.sh

python3 tests/guidance/verify_norm_bounds.py "${out}/libm5_safety_oracle.so"
python3 tests/guidance/verify_dynamic_prediction.py "${out}/libm5_safety_oracle.so"
python3 tests/guidance/verify_curve_eval_gap.py "${out}/libm5_safety_oracle.so"
python3 tests/guidance/verify_continuous_envelope.py "${out}/libm5_safety_oracle.so"
python3 tests/guidance/verify_time_quantization.py
python3 tests/guidance/verify_time_quantization_c.py "${out}/libm5_safety_oracle.so"
python3 tests/guidance/verify_time_error_detection.py "${out}/libm5_safety_oracle.so"
python3 tests/guidance/verify_consumer_time_matrix.py "${out}/libm5_safety_oracle.so"
python3 tests/guidance/verify_jerk_continuous.py "${out}/libm5_safety_oracle.so"
python3 tests/guidance/verify_time_conversion_injection.py "${out}/libm5_safety_oracle.so"
python3 tests/guidance/verify_differential_feasibility.py "${out}/libm5_safety_oracle.so"
python3 tests/guidance/verify_continuous_error_budget.py "${out}/libm5_safety_oracle.so"
python3 tests/guidance/verify_consumer_error_budget.py "${out}/libm5_safety_oracle.so"



