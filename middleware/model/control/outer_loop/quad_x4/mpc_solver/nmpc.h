#ifndef FLIGHT_NMPC_H
#define FLIGHT_NMPC_H

#include "control_backend.h"
#include "control_interface.h"

enum { NMPC_PERIOD_US = 20000u, NMPC_DEADLINE_US = CONTROL_OUTER_DEADLINE_US };

/* Wall-time histogram: 32 buckets x 64 us cover 0..2048 us; the last bucket
 * also collects every longer (deadline-missing) solve. */
enum { NMPC_TIME_BUCKETS = 32u, NMPC_TIME_BUCKET_US = 64u };

typedef struct {
    float acceleration[3];
    float constraint_violation;
    float cost;
    float step_norm;
} NmpcResult;

/* Target-visible deadline/refinement evidence, owned by the single NMPC worker
 * and read over SWD. Every field is a monotonic counter: an observation window
 * is a delta between two snapshots, nothing is reset at runtime. The counters
 * are written after the decision they describe and never feed the plan. */
typedef struct {
    uint32_t solve_count;      /* deadline-bounded solves with a valid entry clock */
    uint32_t deadline_checks;  /* fine-grained clock_now_us() reads inside solves */
    uint32_t deadline_stops;   /* solves whose refinement stopped on the soft reserve */
    uint32_t rollout_aborts;   /* rollouts truncated between horizon stages */
    uint32_t constrain_aborts; /* move-constraint passes truncated between moves */
    uint32_t max_check_gap_us; /* longest uninterruptible burst between two checks */
    uint32_t miss_count;       /* solves that returned STATUS_DEADLINE_MISSED */
    uint32_t miss_streak_current;
    uint32_t miss_streak_max;
    uint32_t max_solve_us;     /* longest measured solve wall time */
    uint64_t total_solve_us;   /* sum of measured solve wall time */
    uint32_t time_hist[NMPC_TIME_BUCKETS]; /* index = us / 64, clamped to last */
} NmpcDeadlineStats;

extern NmpcDeadlineStats flight_nmpc_deadline_stats;

/* Single-owner workspace. Reset only when the worker is stopped.
 *
 * deadline_us is an absolute monotonic deadline (0 = unbounded). The solver
 * checks it between horizon stages of every rollout, between constraint moves
 * and before sweeps/backtracks; once a feasible plan exists it stops refining
 * at deadline_us - refinement reserve and returns that best feasible plan while
 * still before the hard deadline. The prologue before the first check
 * (validation, 20 reference samples, seed constraints) and one full
 * backward-gradient pass are the only bursts not covered by a check; both are
 * fixed-size work and their measured bound is reported by
 * flight_nmpc_deadline_stats.max_check_gap_us. */
Status nmpc_plan(const ControllerInput *input,
                 const ProductControllerConfigPayload *config,
                 const float previous_accel[3], uint64_t deadline_us, NmpcResult *result);
Status nmpc_limit_acceleration(const float requested[3], const float previous[3], float dt,
                               const SafetyEnvelope *envelope, float mass_kg, float out[3]);

#endif
