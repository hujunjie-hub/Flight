#!/bin/sh
# Host tests for the sensor layer: ADIS16505 payload codec, calibration
# service, capture-tick bracketing, replay boundaries and MAVLink HIL ingress.
set -eu

ROOT=$(CDPATH= cd -- "$(dirname "$0")/../.." && pwd)
CC=${CC:-cc}
CXX=${CXX:-c++}
OUT="$ROOT/build/validation/sensors"
mkdir -p "$OUT"
: > "$OUT/test.log"

run_test()
{
    local_status=0
    "$OUT/$1" > "$OUT/$1.log" 2>&1 || local_status=$?
    tee -a "$OUT/test.log" < "$OUT/$1.log"
    return "$local_status"
}

CFLAGS="-std=c11 -Wall -Wextra -Werror"
CXXFLAGS="-std=c++14 -Wall -Wextra -Werror"
if [ -n "${EXTRA_CFLAGS:-}" ]; then
    CFLAGS="$CFLAGS $EXTRA_CFLAGS"
    CXXFLAGS="$CXXFLAGS $EXTRA_CFLAGS"
fi

battery_config="$ROOT/applications/runtime/runtime_battery_config.h"
$CC -E -x c -include "$battery_config" /dev/null > /dev/null
if $CC -E -x c -include "$battery_config" -DFLIGHT_REQUIRE_BATTERY_POLICY \
    -DFLIGHT_INA228 -DBSP_USING_HARD_I2C2 /dev/null > "$OUT/battery_config.log" 2>&1; then
    echo "Battery qualification accepted missing thresholds" >&2
    exit 1
fi
grep -q 'Battery qualification requires' "$OUT/battery_config.log"
if $CC -E -x c -include "$battery_config" -DFLIGHT_REQUIRE_BATTERY_POLICY \
    -DFLIGHT_INA228 -DBSP_USING_HARD_I2C2 -DFLIGHT_BATTERY_ARM_MV=10000 \
    -DFLIGHT_BATTERY_LOW_MV=10500 -DFLIGHT_BATTERY_CRITICAL_MV=9000 \
    /dev/null > "$OUT/battery_config.log" 2>&1; then
    echo "Battery qualification accepted disordered thresholds" >&2
    exit 1
fi
grep -q 'Voltage policy requires' "$OUT/battery_config.log"

# ADIS16505-2 burst payload decoding: the driver header exposes a host-buildable
# subset under FLIGHT_DRIVER_CODEC_TEST, so no RT-Thread headers are pulled in.
# shellcheck disable=SC2086
$CC $CFLAGS -DFLIGHT_DRIVER_CODEC_TEST -I"$ROOT/sensor_device/imu" \
    "$ROOT/sensor_device/imu/adis16505.c" \
    "$ROOT/tests/sensors/test_adis16505_codec.c" \
    -lm -o "$OUT/test_adis16505_codec"

$CC $CFLAGS -I"$ROOT/sensor_device" "$ROOT/sensor_device/pmu/ina228.c" \
    "$ROOT/tests/sensors/test_ina228.c" -o "$OUT/test_ina228"

$CC $CFLAGS -I"$ROOT/middleware/contracts" -I"$ROOT/sensor_device/time_base" \
    "$ROOT/sensor_device/time_base/systime.c" "$ROOT/tests/sensors/test_systime.c" \
    -lm -o "$OUT/test_systime"

$CC $CFLAGS -I"$ROOT/middleware/sensor" -I"$ROOT/middleware/contracts" \
    -I"$ROOT/middleware/model/fms" "$ROOT/middleware/sensor/sample_acquisition/battery_voltage.c" \
    "$ROOT/tests/sensors/test_battery_voltage.c" -o "$OUT/test_battery_voltage"

$CC $CFLAGS -I"$ROOT/applications/runtime" -I"$ROOT/applications/tasks/sensor" \
    -I"$ROOT/middleware/sensor" -I"$ROOT/middleware/contracts" \
    "$ROOT/applications/tasks/sensor/task_sensor_metrics.c" "$ROOT/tests/sensors/test_sensor_metrics.c" \
    -lm -o "$OUT/test_sensor_metrics"

# Calibration service: FLIGHT_HOST_TEST selects the host spin lock and keeps the
# RT-Thread device layer out of the build.
# shellcheck disable=SC2086
$CC $CFLAGS -DFLIGHT_HOST_TEST -I"$ROOT/middleware/sensor" -I"$ROOT/middleware/contracts" \
    "$ROOT/middleware/sensor/calibration/sensor_calibration_service.c" \
    "$ROOT/tests/sensors/test_calibration_service.c" \
    -lm -o "$OUT/test_calibration_service"

# BMP585 capture-tick bracketing compiles the driver source directly and only
# needs the contract headers.
# shellcheck disable=SC2086
$CC $CFLAGS -I"$ROOT/middleware/contracts" \
    "$ROOT/tests/sensors/test_bmp585_timing.c" \
    -lm -o "$OUT/test_bmp585_timing"

# Replay checkpoint boundary: the full-rate profile sizes the replay history,
# and the estimator core provides the covariance boundary model.
INS="$ROOT/middleware/model/ins/kf_gins"
# shellcheck disable=SC2086
$CXX $CXXFLAGS -DFLIGHT_M3_FULL_RATE_AIDING \
    -I"$INS" -I"$INS/trimmed_core/include" -I"$ROOT/middleware/contracts" \
    "$ROOT/tests/sensors/test_replay_checkpoint_boundary.cpp" \
    "$INS/observation_replay/ins_replay.cpp" \
    "$INS"/trimmed_core/src/*.cpp \
    -lm -o "$OUT/test_replay_checkpoint_boundary"

run_test test_adis16505_codec
run_test test_ina228
run_test test_systime
run_test test_battery_voltage
run_test test_sensor_metrics
run_test test_calibration_service
run_test test_bmp585_timing
run_test test_replay_checkpoint_boundary

# shellcheck disable=SC2086
$CC $CFLAGS -I"$ROOT/middleware/sensor" \
    "$ROOT/middleware/sensor/source_health/sensor_integrity.c" \
    "$ROOT/tests/sensors/test_sensor_integrity_cadence.c" \
    -o "$OUT/test_sensor_integrity_cadence"
run_test test_sensor_integrity_cadence

# shellcheck disable=SC2086
$CC $CFLAGS -ffunction-sections -fdata-sections \
    -I"$ROOT/middleware/sensor" -I"$ROOT/middleware/contracts" \
    -I"$ROOT/middleware/protocol" -I"$ROOT/middleware/communication" -I"$ROOT/sensor_device" \
    "$ROOT/tests/sensors/test_hil_ingress.c" \
    "$ROOT/middleware/communication/sim/hil_link.c" \
    "$ROOT/middleware/protocol/mavlink/mavlink_hil.c" \
    "$ROOT/middleware/protocol/mavlink/mavlink_frame.c" \
    "$ROOT/middleware/sensor/sample_normalization/sensor_sample.c" \
    -Wl,--gc-sections -lm -o "$OUT/test_hil_ingress"
run_test test_hil_ingress
