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
    "$BUILD_DIR/telemetry_link" queue-detach-failure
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

build_and_run_hil_serial_ownership() {
    cc -std=c99 -Wall -Wextra -Werror \
        -I"$ROOT/tests/runtime/stubs" "$@" \
        -I"$ROOT/sensor_device" \
        "$ROOT/sensor_device/telemetry/sim/hil_serial.c" \
        "$ROOT/tests/runtime/test_hil_serial_ownership.c" \
        -o "$BUILD_DIR/hil_serial_ownership"
    "$BUILD_DIR/hil_serial_ownership"
}
build_and_run_hil_serial_ownership
build_and_run_hil_serial_ownership -DFLIGHT_SIM_LINK_BAUD=460800u -DEXPECTED_HIL_BAUD=460800u
build_and_run_hil_serial_ownership -DRT_USB_DEVICE_CDC '-DFLIGHT_SIM_LINK_DEVICE="vcom"' \
    -I"$ROOT/rt-thread/components/drivers/include"

build_and_run_sensor_imu_ownership() {
    cc -std=c99 -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
        -I"$ROOT/tests/runtime/stubs" \
        -I"$ROOT/middleware/contracts" \
        -I"$ROOT/middleware/sensor" \
        -I"$ROOT/sensor_device" \
        -I"$ROOT/sensor_device/imu" \
        "$ROOT/middleware/sensor/sample_acquisition/sensor_imu.c" \
        "$ROOT/tests/runtime/test_sensor_imu_ownership.c" \
        -Wl,--gc-sections -o "$BUILD_DIR/sensor_imu_ownership"
    "$BUILD_DIR/sensor_imu_ownership"
}
build_and_run_sensor_imu_ownership

build_and_run_actuator_device_ownership() {
    cc -std=c99 -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
        -I"$ROOT/tests/runtime/stubs" \
        -I"$ROOT/middleware/actuator" \
        -I"$ROOT/sensor_device/actuator" \
        -I"$ROOT/middleware/contracts" \
        "$ROOT/middleware/actuator/device_adapter/actuator_device.c" \
        "$ROOT/tests/runtime/test_actuator_device_ownership.c" \
        -Wl,--gc-sections -o "$BUILD_DIR/actuator_device_ownership"
    "$BUILD_DIR/actuator_device_ownership"
}
build_and_run_actuator_device_ownership

build_and_run_runtime_data_lifecycle() {
    cc -std=c99 -Wall -Wextra -Werror \
        -DFLIGHT_RUNTIME_DATA_LIFECYCLE_TEST -DFLIGHT_LOGGER_ENABLE -DFLIGHT_NOR_LOG_ENABLE \
        -I"$ROOT/tests/runtime/stubs" \
        -I"$ROOT/tests/runtime" \
        "$ROOT/applications/runtime/runtime_data.c" \
        "$ROOT/tests/runtime/test_runtime_data_lifecycle.c" \
        -o "$BUILD_DIR/runtime_data_lifecycle"
    "$BUILD_DIR/runtime_data_lifecycle"
}
build_and_run_runtime_data_lifecycle

build_and_run_runtime_shutdown_fault_matrix() {
    cc -std=c99 -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
        -DFLIGHT_SIM_LINK -DFLIGHT_RUNTIME_SHUTDOWN_TEST \
        -I"$ROOT/applications/runtime" \
        -I"$ROOT/applications/tasks" \
        -I"$ROOT/middleware/communication" \
        -I"$ROOT/middleware/protocol" \
        -I"$ROOT/middleware/contracts" \
        -I"$ROOT/middleware/sensor" \
        -I"$ROOT/middleware/actuator" \
        -I"$ROOT/middleware/model/ins" \
        -I"$ROOT/middleware/model/control" \
        -I"$ROOT/middleware/model/fms" \
        -I"$ROOT/middleware/guidance" \
        -I"$ROOT/sensor_device" \
        -I"$ROOT/tests/runtime/stubs" \
        "$ROOT/applications/runtime/runtime.c" \
        "$ROOT/applications/runtime/runtime_service.c" \
        "$ROOT/tests/runtime/test_runtime_shutdown.c" \
        -Wl,--gc-sections -o "$BUILD_DIR/runtime_shutdown_fault_matrix"
    "$BUILD_DIR/runtime_shutdown_fault_matrix"
}
build_and_run_runtime_shutdown_fault_matrix

build_and_run_runtime_startup_fault_matrix() {
    cc -std=c99 -Wall -Wextra -Werror -pthread -ffunction-sections -fdata-sections \
        -DFLIGHT_SIM_LINK -DFLIGHT_RUNTIME_SHUTDOWN_TEST \
        -I"$ROOT/applications/runtime" \
        -I"$ROOT/applications/tasks" \
        -I"$ROOT/middleware/communication" \
        -I"$ROOT/middleware/protocol" \
        -I"$ROOT/middleware/contracts" \
        -I"$ROOT/middleware/sensor" \
        -I"$ROOT/middleware/actuator" \
        -I"$ROOT/middleware/model/ins" \
        -I"$ROOT/middleware/model/control" \
        -I"$ROOT/middleware/model/fms" \
        -I"$ROOT/middleware/guidance" \
        -I"$ROOT/sensor_device" \
        -I"$ROOT/tests/runtime/stubs" \
        "$ROOT/applications/runtime/runtime.c" \
        "$ROOT/applications/runtime/runtime_service.c" \
        "$ROOT/applications/tasks/task_manager.c" \
        "$ROOT/tests/runtime/test_runtime_startup.c" \
        -Wl,--gc-sections -o "$BUILD_DIR/runtime_startup_fault_matrix"
    "$BUILD_DIR/runtime_startup_fault_matrix"
}
build_and_run_runtime_startup_fault_matrix

build_and_run_hil_link_ownership() {
    cc -std=c99 -Wall -Wextra -Werror \
        -I"$ROOT/middleware/communication" \
        -I"$ROOT/middleware/protocol" \
        -I"$ROOT/middleware/contracts" \
        -I"$ROOT/sensor_device" \
        "$ROOT/middleware/communication/sim/hil_link.c" \
        "$ROOT/tests/runtime/test_hil_link_ownership.c" \
        -o "$BUILD_DIR/hil_link_ownership"
    "$BUILD_DIR/hil_link_ownership"
}
build_and_run_hil_link_ownership
