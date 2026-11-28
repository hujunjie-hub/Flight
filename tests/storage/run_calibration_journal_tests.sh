#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
out=${OUT_DIR:-build/validation/calibration_journal}
mkdir -p "$out"
"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -O2 ${EXTRA_CFLAGS:-} \
  -Imiddleware/storage middleware/storage/calibration_journal/calibration_journal.c \
  tests/storage/test_calibration_journal.c -o "$out/test_calibration_journal"
"$out/test_calibration_journal"
