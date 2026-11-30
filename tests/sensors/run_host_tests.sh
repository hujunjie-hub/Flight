#!/bin/sh
# Host tests for the sensor layer: ADIS16505 payload codec, calibration
# service, BMP585 capture-tick bracketing and M3 replay checkpoint boundary.
set -eu

ROOT=$(CDPATH= cd -- "$(dirname "$0")/../.." && pwd)
CC=${CC:-cc}
CXX=${CXX:-c++}
OUT="$ROOT/build/validation/sensors"
mkdir -p "$OUT"

CFLAGS="-std=c11 -Wall -Wextra -Werror"
CXXFLAGS="-std=c++14 -Wall -Wextra -Werror"
if [ -n "${EXTRA_CFLAGS:-}" ]; then
    CFLAGS="$CFLAGS $EXTRA_CFLAGS"
    CXXFLAGS="$CXXFLAGS $EXTRA_CFLAGS"
fi

# ADIS16505-2 burst payload decoding: the driver header exposes a host-buildable
# subset under FLIGHT_DRIVER_CODEC_TEST, so no RT-Thread headers are pulled in.
# shellcheck disable=SC2086
$CC $CFLAGS -DFLIGHT_DRIVER_CODEC_TEST -I"$ROOT/sensor_device/imu" \
    "$ROOT/sensor_device/imu/adis16505.c" \
    "$ROOT/tests/sensors/test_adis16505_codec.c" \
    -lm -o "$OUT/test_adis16505_codec"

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
    "$INS/observation_replay/ins_observation.cpp" \
    "$INS"/trimmed_core/src/*.cpp \
    -lm -o "$OUT/test_replay_checkpoint_boundary"

"$OUT/test_adis16505_codec" | tee "$OUT/test.log"
"$OUT/test_calibration_service" | tee -a "$OUT/test.log"
"$OUT/test_bmp585_timing" | tee -a "$OUT/test.log"
"$OUT/test_replay_checkpoint_boundary" | tee -a "$OUT/test.log"

# shellcheck disable=SC2086
$CC $CFLAGS -I"$ROOT/middleware/sensor" \
    "$ROOT/middleware/sensor/source_health/sensor_integrity.c" \
    "$ROOT/tests/sensors/test_sensor_integrity_cadence.c" \
    -o "$OUT/test_sensor_integrity_cadence"
"$OUT/test_sensor_integrity_cadence" | tee -a "$OUT/test.log"
