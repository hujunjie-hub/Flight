#!/bin/sh
set -eu

ROOT=$(CDPATH= cd -- "$(dirname -- "$0")/../.." && pwd)
BUILD_DIR=$(mktemp -d)
trap 'rm -rf "$BUILD_DIR"' EXIT INT TERM

cc() {
    # shellcheck disable=SC2086
    command "${CC:-cc}" "$@" ${EXTRA_CFLAGS:-}
}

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

cc -std=c99 -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
    -DFLIGHT_HOST_TEST -DFLIGHT_NOR_LOG_ENABLE -DRT_TICK_PER_SECOND=1000 \
    -I"$ROOT/applications/runtime" -I"$ROOT/middleware/protocol" \
    -I"$ROOT/tests/runtime/stubs" -include rtdevice.h \
    -I"$ROOT/applications/tasks" -I"$ROOT/board" -I"$ROOT/middleware/contracts" \
    -I"$ROOT/middleware/sensor" -I"$ROOT/sensor_device" -I"$ROOT/middleware/storage" \
    -I"$ROOT/middleware/model/fms" \
    -I"$ROOT/rt-thread/components/drivers/include" \
    "$ROOT/tests/runtime/test_event_journal.c" "$ROOT/applications/tasks/flash/task_flash.c" \
    "$ROOT/applications/runtime/runtime_shutdown_fault.c" \
    "$ROOT/middleware/storage/event_journal/event_journal.c" \
    "$ROOT/sensor_device/storage/W25Q64/nor_storage.c" -Wl,--gc-sections -o "$BUILD_DIR/event_journal"
"$BUILD_DIR/event_journal"

cc -std=c99 -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
    -DFLIGHT_NOR_LOG_ENABLE -I"$ROOT/applications/runtime" -I"$ROOT/tests/runtime/stubs" \
    -include rtdevice.h -I"$ROOT/board" -I"$ROOT/middleware/contracts" \
    -I"$ROOT/middleware/sensor" -I"$ROOT/sensor_device" -I"$ROOT/middleware/storage" \
    -I"$ROOT/middleware/model/fms" -I"$ROOT/middleware/model/control" -I"$ROOT/middleware/param" \
    -I"$ROOT/rt-thread/components/drivers/include" \
    "$ROOT/tests/runtime/test_calibration_storage_recovery.c" \
    "$ROOT/applications/runtime/runtime_calibration_storage.c" \
    "$ROOT/sensor_device/storage/W25Q64/nor_storage.c" \
    -Wl,--gc-sections -o "$BUILD_DIR/calibration_storage_recovery"
"$BUILD_DIR/calibration_storage_recovery"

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
        -I"$ROOT/middleware/contracts" \
        -I"$ROOT/applications/tasks" \
        "$ROOT/applications/tasks/actuator/task_actuator.c" \
        "$ROOT/applications/tasks/supervisor/task_supervisor.c" \
        "$ROOT/tests/runtime/test_task_owner_fail_closed.c" \
        -o "$BUILD_DIR/task_owner_fail_closed"
    "$BUILD_DIR/task_owner_fail_closed"
}

build_and_run_task_owner_fail_closed

cc -std=c99 -Wall -Wextra -Werror -DFLIGHT_HOST_TEST \
    -I"$ROOT/middleware/contracts" -I"$ROOT/tests/runtime/stubs" \
    -I"$ROOT/rt-thread/components/drivers/include" -include rtdevice.h \
    "$ROOT/libraries/HAL_Drivers/drivers/drv_wdt.c" \
    "$ROOT/tests/runtime/test_watchdog_device.c" -o "$BUILD_DIR/watchdog_device"
"$BUILD_DIR/watchdog_device"

build_and_run_runtime_service() {
    cc -std=c99 -Wall -Wextra -Werror \
        -I"$ROOT/tests/runtime/stubs" \
        -I"$ROOT/applications/runtime" \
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
    cc -std=c99 -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
        -DFLIGHT_LOGGER_ENABLE -DFLIGHT_NOR_LOG_ENABLE \
        -I"$ROOT/applications/runtime" -I"$ROOT/middleware/contracts" \
        -I"$ROOT/middleware/sensor" -I"$ROOT/middleware/model/fms" \
        -I"$ROOT/sensor_device" -I"$ROOT/tests/runtime/stubs" \
        "$ROOT/applications/runtime/runtime_data.c" \
        "$ROOT/tests/runtime/test_runtime_data_lifecycle.c" \
        -Wl,--gc-sections -o "$BUILD_DIR/runtime_data_lifecycle"
    "$BUILD_DIR/runtime_data_lifecycle"
}
build_and_run_runtime_data_lifecycle

cc -std=c99 -Wall -Wextra -Werror -D_DEFAULT_SOURCE -DFLIGHT_LOGGER_ENABLE \
    -I"$ROOT/applications/runtime" -I"$ROOT/applications/tasks" \
    -I"$ROOT/middleware/contracts" -I"$ROOT/middleware/protocol" -I"$ROOT/middleware/sensor" \
    -I"$ROOT/middleware/model/fms" -I"$ROOT/sensor_device" -I"$ROOT/tests/runtime/stubs" \
    "$ROOT/applications/tasks/logger/task_log_storage.c" \
    "$ROOT/applications/tasks/logger/task_logger.c" \
    "$ROOT/tests/runtime/test_log_storage_ownership.c" -o "$BUILD_DIR/log_storage_ownership"
"$BUILD_DIR/log_storage_ownership"

build_and_run_runtime_shutdown_fault_matrix() {
    cc -std=c99 -Wall -Wextra -Werror -ffunction-sections -fdata-sections \
        -DFLIGHT_SIM_LINK -DFLIGHT_RUNTIME_SHUTDOWN_TEST -DFLIGHT_LOGGER_ENABLE \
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
        "$ROOT/applications/runtime/runtime_profile.c" \
        "$ROOT/applications/runtime/runtime_resources.c" \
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
        "$ROOT/applications/runtime/runtime_profile.c" \
        "$ROOT/applications/runtime/runtime_resources.c" \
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


cc -std=c99 -Wall -Wextra -Werror -Wno-unused-function -ffunction-sections -fdata-sections \
    -DBSP_USING_FLIGHT_DRIVERS \
    -I"$ROOT/applications/runtime" -I"$ROOT/applications/tasks/communication" \
    -I"$ROOT/middleware/communication" -I"$ROOT/middleware/protocol" \
    -I"$ROOT/middleware/contracts" -I"$ROOT/middleware/sensor" \
    -I"$ROOT/middleware/param" -I"$ROOT/sensor_device" -I"$ROOT/tests/runtime/stubs" \
    "$ROOT/applications/tasks/communication/task_rc.c" \
    "$ROOT/sensor_device/telemetry/elrs/elrs.c" \
    "$ROOT/middleware/protocol/mavlink/mavlink_frame.c" \
    "$ROOT/middleware/param/parameter_store.c" "$ROOT/tests/runtime/test_native_rc_input.c" \
    -Wl,--gc-sections -lm -o "$BUILD_DIR/native_rc_input"
"$BUILD_DIR/native_rc_input"

for profile in plain signed; do
    set --
    if [ "$profile" = signed ]; then
        set -- -DFLIGHT_GCS_SIGNING_ENABLED
    fi
    cc -std=c99 -Wall -Wextra -Werror -Wno-unused-function -ffunction-sections -fdata-sections "$@" \
        -I"$ROOT/applications/runtime" -I"$ROOT/applications/tasks" -I"$ROOT/applications/tasks/communication" \
        -I"$ROOT/middleware/communication" -I"$ROOT/middleware/protocol" \
        -I"$ROOT/middleware/contracts" -I"$ROOT/middleware/sensor" \
        -I"$ROOT/middleware/param" -I"$ROOT/sensor_device" -I"$ROOT/tests/runtime/stubs" \
        -I"$ROOT/middleware/model/fms" "$ROOT/applications/tasks/communication/task_gcs.c" \
        "$ROOT/middleware/protocol/mavlink/mavlink_action.c" \
        "$ROOT/middleware/protocol/mavlink/mavlink_frame.c" \
        "$ROOT/middleware/sensor/calibration/sensor_calibration_service.c" \
        "$ROOT/middleware/param/parameter_store.c" "$ROOT/tests/runtime/test_gcs_maintenance.c" \
        -Wl,--gc-sections -lm -o "$BUILD_DIR/gcs_maintenance"
    "$BUILD_DIR/gcs_maintenance"
done

cc -std=c99 -D_DEFAULT_SOURCE -Wall -Wextra -Werror \
    -DFLIGHT_GCS_SIGNING_ENABLED -DFLIGHT_LOGGER_ENABLE \
    -I"$ROOT/applications/runtime" -I"$ROOT/applications/tasks" \
    -I"$ROOT/middleware/communication" -I"$ROOT/middleware/protocol" \
    -I"$ROOT/middleware/contracts" -I"$ROOT/middleware/sensor" \
    -I"$ROOT/sensor_device" -I"$ROOT/tests/runtime/stubs" -I"$ROOT/middleware/model/fms" \
    "$ROOT/applications/tasks/communication/task_gcs_log_export.c" \
    "$ROOT/applications/tasks/logger/log_export_worker.c" \
    "$ROOT/middleware/protocol/mavlink/mavlink_frame.c" \
    "$ROOT/tests/runtime/test_log_export.c" -o "$BUILD_DIR/log_export"
"$BUILD_DIR/log_export"

cc -std=c99 -Wall -Wextra -Werror -I"$ROOT/middleware/protocol" \
    "$ROOT/middleware/protocol/mavlink/mavlink_signing.c" \
    "$ROOT/tests/runtime/test_mavlink_signing.c" -o "$BUILD_DIR/mavlink_signing"
"$BUILD_DIR/mavlink_signing"

for planner in default m5; do
    set --
    if [ "$planner" = "m5" ]; then
        set -- -DFLIGHT_M5_HOST_PLANNER
    fi
    cc -std=c99 -Wall -Wextra -Werror -Wno-unused-function -DFLIGHT_GCS_SIGNING_ENABLED "$@" \
        -I"$ROOT/applications/runtime" -I"$ROOT/applications/tasks/communication" \
        -I"$ROOT/middleware/communication" -I"$ROOT/middleware/protocol" \
        -I"$ROOT/middleware/contracts" -I"$ROOT/middleware/sensor" -I"$ROOT/middleware/model/fms" \
        -I"$ROOT/sensor_device" -I"$ROOT/tests/runtime/stubs" \
        "$ROOT/applications/tasks/communication/task_gcs_operations.c" \
        "$ROOT/middleware/protocol/mavlink/mavlink_action.c" \
        "$ROOT/middleware/protocol/mavlink/mavlink_position.c" \
        "$ROOT/middleware/protocol/mavlink/mavlink_frame.c" "$ROOT/tests/runtime/test_gcs_signed_operations.c" \
        -lm -o "$BUILD_DIR/gcs_signed_operations"
    "$BUILD_DIR/gcs_signed_operations"
done

cc -std=c99 -Wall -Wextra -Werror -I"$ROOT/middleware/protocol" -I"$ROOT/middleware/contracts" \
    "$ROOT/middleware/protocol/mavlink/mavlink_frame.c" \
    "$ROOT/middleware/protocol/mavlink/mavlink_position.c" \
    "$ROOT/tests/runtime/test_mavlink_position.c" -lm -o "$BUILD_DIR/mavlink_position"
"$BUILD_DIR/mavlink_position"
python3 "$ROOT/tests/runtime/test_analyze_flight_log.py"

cc -std=c99 -Wall -Wextra -Werror -DFLIGHT_GCS_SIGNING_ENABLED \
    -I"$ROOT/middleware/communication" -I"$ROOT/middleware/protocol" \
    -I"$ROOT/middleware/contracts" -I"$ROOT/sensor_device" -I"$ROOT/tests/runtime/stubs" \
    "$ROOT/middleware/communication/telemetry_link/telemetry_link.c" \
    "$ROOT/middleware/protocol/mavlink/mavlink_signing.c" \
    "$ROOT/middleware/protocol/mavlink/mavlink_frame.c" "$ROOT/tests/runtime/test_telemetry_link_ownership.c" \
    -o "$BUILD_DIR/telemetry_link_signed"
"$BUILD_DIR/telemetry_link_signed" signed-radio

python3 "$ROOT/tools/create_gcs_provision.py" --output "$BUILD_DIR/factory" --uid 1 2 3 --epoch 6 \
    --peer 255 --component 190 --peer-link 3 --local-link 4
python3 "$ROOT/tools/create_gcs_provision.py" --output "$BUILD_DIR/rotation" --uid 1 2 3 --epoch 7 \
    --previous-epoch 6 --peer 255 --component 190 --peer-link 3 --local-link 4
cc -std=c99 -Wall -Wextra -Werror -I"$ROOT/middleware/protocol" \
    "$ROOT/middleware/protocol/mavlink/gcs_provision.c" \
    "$ROOT/middleware/protocol/mavlink/mavlink_frame.c" \
    "$ROOT/middleware/protocol/mavlink/mavlink_signing.c" \
    "$ROOT/tests/runtime/test_gcs_provision.c" -o "$BUILD_DIR/gcs_provision"
"$BUILD_DIR/gcs_provision" "$BUILD_DIR/factory/credential.bin" "$BUILD_DIR/factory/replay-seed.bin" \
    "$BUILD_DIR/rotation/credential.bin" "$BUILD_DIR/rotation/replay-seed.bin"
