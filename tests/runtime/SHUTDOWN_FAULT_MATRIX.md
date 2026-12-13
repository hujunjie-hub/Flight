# Runtime Shutdown resource-release fault matrix

This matrix validates the Runtime-owned shutdown transaction. It does not change
M4 authorization, M6 thrust-demand semantics, or M7 output-protection rules.

## Release order and failure gates

| Order | Owner/resource | Failure behavior | Later release allowed? |
|---:|---|---|---|
| 1 | M7 fast inhibit + guard revoke | Record a failed inhibit; revoke the guard and stop task owners, then retry the physical inhibit after all output tasks have exited | No peripheral/IPC release until post-join inhibit is confirmed |
| 2 | Task Manager TCBs and cleanup semaphore | Keep per-thread initialized/started/detach/cleanup state; retry only unconfirmed detach/join work | No |
| 2a | In-flight RuntimeData access | Keep resource ownership until IPC holders and waiters have drained | Wait for the drain to complete |
| 3 | M7 guard module Stop | Keep its initialized bit until Stop succeeds after task join | No |
| 4 | Post-join DShot inhibit | Retain the DShot handle and all downstream owners if inhibit is not confirmed | No |
| 5 | HIL UART | Keep the serial handle when device Close fails; HIL link returns failure without clearing RX state | No |
| 6 | Telemetry session stop | Keep the release transaction and TX queue ownership when abort, close or queue detach fails | No |
| 7 | IMU acquisition | Detach the injection queue, confirm capture and DMA stop, unregister the RX callback, and close the consumed device reference | Retry any unfinished step |
| 8 | Guidance, FMS, controller, estimator | Clear each module bit only after its own Stop succeeds; stop the sequence at the first failure | No |
| 9 | Final DShot inhibit | Do not call device Close if final inhibit is unconfirmed | No |
| 10 | DShot device Close | Report the error and clear the reference consumed by RT-Thread after a confirmed inhibit | The next service pass can continue IPC teardown |
| 11 | RuntimeData IPCs | Detach in owner order and stop immediately at the first failed detach; clear only the matching Ready bit after success | No later IPC detach |
| 12 | SD logger mount | Keep the mount owned by the shutdown coordinator after task exit | Retry only unmount once the core release is complete |

RuntimeData IPC order is nor_event (when enabled), log_event (when enabled),
fltmeas, fltreq, fltevent, mpc_event, plan_event, imu_event, then the runtime_data mutex.
A failed detach leaves that resource and every later resource owned. A subsequent
initialization must reject the still-live owner state.

## Test coverage

Run sh tests/runtime/run_task_manager_tests.sh to execute:

- HIL UART Close failure, retained handle, retry, and idempotent repeated Close.
- HIL link Close failure preserves RX parser state and a later Close retry clears it.
- IMU injection-queue detach failure, RX callback unregister failure, device
  Close failure, callback quiescence, retry, and restart.
- DShot inhibit failure and device Close failure through the adapter boundary.
- Every RuntimeData IPC detach failure position, suffix retention, retry,
  repeated Deinit, and partial-initialization rollback.
- Runtime shutdown ordering gates for task join, M7 Stop, DShot inhibit, HIL
  Close, telemetry stop, IMU stop, each Guidance/FMS/Controller/Estimator
  Stop gate, DShot Close, and RuntimeData Deinit.
- Chained HIL, telemetry, IMU, Guidance, DShot, and RuntimeData failures across
  successive Shutdown service retries, plus reentrant Shutdown and Runtime
  Service serialization.
- ISR boundary: Runtime Stop, Runtime Shutdown, Runtime Service retry, and
  Task Manager Stop reject interrupt context before entering task joins,
  semaphore waits, detach, peripheral Close, or IPC release.
- Unexpected Sensor, MPC, and Actuator TCB exits while RUNNING each latch the
  Task Manager fault; the Actuator task and independent Supervisor fallback
  take the fail-closed path. Normal deferred join callbacks must not latch it.
- Repeat 128 complete lifecycle generations across normal Stop, RuntimeData
  Deinit retry, partial TCB startup plus Detach retry, cleanup semaphore Detach
  retry, and DShot inhibit/Close recovery. Each generation checks that static
  TCB registrations, the cleanup semaphore, peripheral handles, and RuntimeData
  ownership return to zero/STOPPED before the next Start.
- Start rejection while a previous Shutdown is pending; Stop during Runtime
  INITIALIZING publishes cancellation without allowing Service to tear down
  partially initialized owners.
- Pthread-backed concurrent lifecycle interleavings using the production
  Runtime and Task Manager: Start held during initialization while Stop and
  Runtime Service run on separate threads; a second Start rejected during
  INITIALIZING; and multiple concurrent Stop/Service callers while one
  shutdown transaction is blocked in the inhibit owner. Repeat the concurrent
  shutdown/reentry case across 16 complete start/stop generations.
- Stop cancellation between Runtime preparation and Task Manager reservation,
  during Runtime initialization, during TCB initialization, and during the
  TCB startup prefix; rollback must stop acquiring new owners and clean only
  the resources already acquired.
- Repeated Stop retries the same deferred shutdown generation without
  reopening the Start gate.
- Task Manager partial TCB-detach prefix preservation, cleanup-semaphore
  Detach failure/retry after all TCB acknowledgements, repeated Shutdown
  service, and restart after cleanup.

The host fault matrix is not HIL/board evidence. In the checked RT-Thread
5.3.0 source, `rt_thread_detach()` and `_thread_exit()` enqueue TCBs to the
defunct list; the single-core idle thread drains it through
`rt_defunct_execute()`, which detaches the system object before invoking the
thread cleanup callback. This Host stub invokes cleanup synchronously from
Detach/Semaphore-wait paths instead. Its recursive mutex models controlled
single-core call interleavings, not the actual scheduler lock, idle-thread
defunct queue latency, semaphore wake-up, PRIMASK, interrupt nesting,
DMA/ISR quiescence, or hardware Close/STOP behavior. Real RT-Thread lifecycle
validation remains NOT_RUN until the package tree is generated, the Cortex-M7
image builds, and the H723 target test is executed.


## Startup rollback coverage

The same Host runner also executes `tests/runtime/test_runtime_startup.c`.
See `STARTUP_FAULT_MATRIX.md` for the initialization-stage fault matrix and
its explicit limits. Startup rollback and shutdown resource-release coverage
are separate test groups; neither is board-level evidence.
