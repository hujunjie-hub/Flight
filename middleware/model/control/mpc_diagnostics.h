#ifndef MPC_DIAGNOSTICS_H
#define MPC_DIAGNOSTICS_H
#include <stdint.h>

/* The MPC worker owns these counters. SWD acceptance probes read the
 * mpc_run_stats symbol, so preserve field offsets when retiring counters. */
typedef struct {
  uint32_t jobs, solved, rejected;
  uint64_t covered_us;
  /* Why the outer loop never reached mpc_solve(): one counter per early return
   * in control_backend_outer_update(), so a zero-job run explains itself. */
  uint32_t blocked_uninitialized, blocked_validation, blocked_mode;
  uint32_t blocked_clock, blocked_stale, blocked_throttle, blocked_lock;
  int32_t last_validation_status;
  uint32_t last_eval_age_us, max_eval_age_us;
  uint64_t last_now_us, last_control_time_us;
  uint32_t worker_ticks, worker_skips, entry_calls;
  uint32_t rejected_numeric, rejected_range, rejected_stale, rejected_domain;
  uint32_t solver_inaccurate, solver_max_iter, solver_infeasible, solver_deadline;
  int32_t last_solver_status;
  uint32_t max_prim_res_x1e6, max_dual_res_x1e6; /* Retained SWD layout slots. */
  uint64_t last_worker_us;
} MpcRunStats;

#endif
