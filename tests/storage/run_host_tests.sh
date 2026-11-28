#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/../.."
out=${OUT_DIR:-build/validation/settings_journal}
mkdir -p "$out"
"${CC:-gcc}" -std=c11 -Wall -Wextra -Werror -O2 ${EXTRA_CFLAGS:-} \
  -Imiddleware/storage middleware/storage/settings_journal/settings_journal.c \
  tests/storage/test_settings_journal.c -o "$out/test_settings_journal"
"$out/test_settings_journal"
