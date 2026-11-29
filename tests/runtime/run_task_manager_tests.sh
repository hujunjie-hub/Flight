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
        "$ROOT/applications/runtime/runtime_service.c" \
        "$ROOT/tests/runtime/test_task_manager.c" \
        -o "$BUILD_DIR/$name"
    "$BUILD_DIR/$name"
}

build_and_run production
build_and_run simulation -DFLIGHT_SIM_LINK
build_and_run storage -DFLIGHT_LOGGER_ENABLE -DFLIGHT_NOR_LOG_ENABLE

build_and_run_data_radio() {
    cc -std=c99 -Wall -Wextra -Werror \
        -I"$ROOT/tests/runtime/stubs" \
        -I"$ROOT/sensor_device/telemetry/data_radio" \
        "$ROOT/sensor_device/telemetry/data_radio/data_radio.c" \
        "$ROOT/tests/runtime/test_data_radio.c" \
        -o "$BUILD_DIR/data_radio"
    "$BUILD_DIR/data_radio"
}

build_and_run_data_radio

build_and_run_telemetry_ownership() {
    cc -std=c99 -Wall -Wextra -Werror -DFLIGHT_SIM_LINK \
        -I"$ROOT/tests/runtime/stubs" \
        -I"$ROOT/middleware/communication" \
        "$ROOT/middleware/communication/telemetry_link/telemetry_link.c" \
        "$ROOT/tests/runtime/test_telemetry_link_ownership.c" \
        -o "$BUILD_DIR/telemetry_link"
    "$BUILD_DIR/telemetry_link" partial
    "$BUILD_DIR/telemetry_link" queue-failure
    "$BUILD_DIR/telemetry_link" close-retry
}

build_and_run_telemetry_ownership

build_and_run_task_owner_fail_closed() {
    cc -std=c99 -Wall -Wextra -Werror \
        -I"$ROOT/tests/runtime/task_safety_stubs" \
        -I"$ROOT/tests/runtime/stubs" \
        -I"$ROOT/applications/tasks" \
        "$ROOT/applications/tasks/actuator/task_actuator.c" \
        "$ROOT/applications/tasks/supervisor/task_supervisor.c" \
        "$ROOT/tests/runtime/test_task_owner_fail_closed.c" \
        -o "$BUILD_DIR/task_owner_fail_closed"
    "$BUILD_DIR/task_owner_fail_closed"
}

build_and_run_task_owner_fail_closed

build_and_run_runtime_service() {
    cc -std=c99 -Wall -Wextra -Werror \
        -I"$ROOT/tests/runtime/stubs" \
        -I"$ROOT/applications/runtime" \
        "$ROOT/applications/runtime/runtime_service.c" \
        "$ROOT/tests/runtime/test_runtime_service.c" \
        -o "$BUILD_DIR/runtime_service"
    "$BUILD_DIR/runtime_service"
}

build_and_run_runtime_service
