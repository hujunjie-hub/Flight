#!/bin/sh
set -eu

ROOT=$(CDPATH= cd -- "$(dirname "$0")/../.." && pwd)
CC=${CC:-cc}
OUT="$ROOT/build/validation/m7"
mkdir -p "$OUT"

CFLAGS="-std=c11 -Wall -Wextra -Werror -DFLIGHT_HOST_TEST=1"
CFLAGS="$CFLAGS -I$ROOT/middleware/actuator -I$ROOT/middleware/contracts"
CFLAGS="$CFLAGS -I$ROOT/sensor_device/time_base"
if [ -n "${EXTRA_CFLAGS:-}" ]; then
    CFLAGS="$CFLAGS $EXTRA_CFLAGS"
fi

# EXTRA_CFLAGS is intentionally word-split so the workflow can add ASan/UBSan.
# shellcheck disable=SC2086
$CC $CFLAGS \
    "$ROOT/middleware/actuator/output_guard/actuator_guard.c" \
    "$ROOT/sensor_device/time_base/systime.c" \
    "$ROOT/tests/actuation/test_actuator_guard.c" \
    -lm -o "$OUT/test_actuator_guard"

status=0
"$OUT/test_actuator_guard" > "$OUT/test.log" 2>&1 || status=$?
cat "$OUT/test.log"
exit "$status"
