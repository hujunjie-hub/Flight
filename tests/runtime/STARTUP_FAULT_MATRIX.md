# Runtime Startup initialization and rollback fault matrix

This matrix validates the Runtime initialization coordinator against partial
acquisition, initialization failure, cancellation, rollback, deferred cleanup,
and a subsequent start. It does not change M4 authorization, M6 thrust-demand
semantics, or M7 output-protection rules.

## Initialization order exercised

| Order | Startup operation | Injected failure behavior | Required rollback owner |
|---:|---|---|---|
| 1 | Platform clock read | Abort before acquiring Runtime-owned resources | No-op/idempotent shutdown owners |
| 2 | Parameter catalog initialization | Abort; next generation may reinitialize the static catalog | No dynamic resource release |
| 3 | Calibration bridge initialization | Abort; static callbacks/config references remain valid for the next generation | No dynamic resource release |
| 4 | RuntimeData IPC initialization | Simulate partial acquisition and fail | RuntimeData Deinit; retain failed IPC suffix |
| 5 | Telemetry radio release (SIM/HIL build) | Simulate UART/radio released before a later setup failure | HIL Close, then telemetry session stop |
| 6 | DShot device Start | Simulate device OPEN followed by failed initial STOP/health check | Checked inhibit, then device Close |
| 7 | IMU acquisition Start | Simulate device/queue ownership before callback setup failure | Queue detach, callback unregister, device Close |
| 8 | M7 driver binding | Reject binding before the driver is installed | Idempotent Guard Stop |
| 9 | Estimator / Controller / FMS / Guidance / Actuator Validate | Fail before model initialization | No model Stop for modules not initialized |
| 10 | Estimator / Controller / FMS / Guidance / Actuator Init | Simulate partial model initialization | Corresponding module Stop, in reverse dependency order |
| 11 | Sensor-owner preparation | Fail after all model modules and acquisition resources are acquired | Stop all initialized modules, then close output and IPC owners |

The production coordinator sets each module ownership bit **before** invoking
that module's Init. This is intentional: an Init implementation may partially
mutate its static state and still return failure. Shutdown must therefore call
that module's Stop and clear the bit only after Stop succeeds.

## Retry and cancellation cases

- Inject one failure at every startup operation above, execute the real
  Runtime Shutdown coordinator, and verify every acquired owner is released.
- After each failed generation is completely rolled back, execute a fresh
  successful initialization and shutdown to prove restartability.
- Publish Stop during RuntimeData acquisition, DShot Start, an algorithm Init,
  and sensor-owner preparation. The current initialization owner observes the
  cancellation boundary and performs rollback; Runtime Service must not tear
  down an INITIALIZING generation concurrently.
- Fail M7 guard Stop both before and after task join; fail DShot inhibit
  before/post join and DShot Close; fail HIL telemetry stop. Verify the
  corresponding output, peripheral, and IPC owners remain retained.
- Fail IMU Stop, each algorithm Stop, or RuntimeData Deinit during startup
  rollback. The lifecycle remains STOPPING, Start remains rejected, and
  Runtime Service retries the same retained owner state.
- Chain guard/inhibit, telemetry stop, IMU, algorithm, DShot Close, and
  RuntimeData Deinit failures in one startup rollback. Verify retries advance
  in owner order without releasing a later owner early, then restart cleanly.
- Verify successful initialization reaches RUNNING only after the explicit
  Runtime Mark Running transition, and repeated Shutdown after STOPPED is
  idempotent.

## Evidence boundary

Run:

`sh tests/runtime/run_task_manager_tests.sh`

This is a Host Stub test of the Runtime coordinator and resource-owner
contracts. The test doubles deliberately model partial acquisition and Stop
failures; they do not replace tests of the real driver implementations.
The separate RuntimeData, HIL UART, IMU RX, DShot adapter, and Telemetry
ownership tests exercise those real adapter source files against RT-Thread
Host stubs. The IMU adapter suite also injects message-queue Init failure,
RX callback registration failure, and cleanup failure during the failed Start;
the DShot adapter suite injects initial inhibit and stats-read failure after
OPEN, proving the device handle remains owned for Shutdown cleanup.

This matrix is not evidence for real RT-Thread thread scheduling, target
DMA/ISR quiescence, Cortex-M7 compilation, H723 hardware behavior, complete
SIL/HIL, or flight release.
