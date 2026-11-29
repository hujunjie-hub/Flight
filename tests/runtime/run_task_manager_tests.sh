#!/bin/sh
set -eu

ROOT=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
BUILD_DIR=$(mktemp -d)
trap 'rm -rf "$BUILD_DIR"' EXIT INT TERM

build_and_run() {
    name=$1
    shift
    cc -std=c99 -Wall -Wextra -Werror \
        -I"$ROOT/tests/runtime/stubs" \
        -I"$ROOT/applications/tasks" \
        "$@" \
        "$ROOT/applications/tasks/task_manager.c" \
        "$ROOT/tests/runtime/test_task_manager.c" \
        -o "$BUILD_DIR/$name"
    "$BUILD_DIR/$name"
}

build_and_run production
build_and_run simulation -DFLIGHT_SIM_LINK
build_and_run storage -DFLIGHT_LOGGER_ENABLE -DFLIGHT_NOR_LOG_ENABLE
