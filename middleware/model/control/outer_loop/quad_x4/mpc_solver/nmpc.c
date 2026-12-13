/* Fixed-size nonlinear shooting for the cascaded QUAD_X4 controller.
 *
 * Deadline policy (2 ms wall budget measured from nmpc_plan() entry):
 *  - The hard deadline is checked between horizon stages of every rollout,
 *    between moves of every constraint pass, and before every sweep and
 *    backtrack. A failed clock read or now >= deadline stops the solver and
 *    returns STATUS_DEADLINE_MISSED, so a partial refinement can never be
 *    mistaken for a certified plan.
 *  - Once a feasible plan exists, refinement also stops when less than
 *    refinement_reserve_us remains and the best feasible plan found so far is
 *    returned (STATUS_OK) while still before the hard deadline. This bounds the
 *    tail: the returned plan is certified, and the work after the last check is
 *    one bounded burst - one rollout stage, one move constraint or one full
 *    backward-gradient pass. The measured bound is reported by
 *    flight_nmpc_deadline_stats.max_check_gap_us (the prologue before the first
 *    check - validation, 20 reference samples, seed constraints - is included
 *    in that measurement because it is fixed-size work).
 *  - Refinement is deterministic: the clock only truncates the fixed
 *    gradient/backtrack sequence, so identical inputs and identical clock
 *    readings produce bit-identical plans. There is no allocation, no
 *    randomness and no state carried between solves; the counters are evidence
 *    only and never feed the plan.
 */
#include "nmpc.h"
#include "attitude_rate_control/controller_internal.h"

enum { HORIZON = 20, MOVES = 5, SWEEPS = 3, BACKTRACKS = 3 };
/* Leave one fast-loop period, less the publication margin, for preemption.
 * This ends optional refinement only after checking a feasible rollout. */
static const uint32_t refinement_reserve_us = 950u;
static const float step_s = 0.020f;
static const float constraint_tolerance = 0.001f;

typedef struct {
    float position[3], velocity[3], direction[3], thrust;
} PredictedState;

typedef struct {
    const ControlModelBounds *bounds;
    const ProductControllerConfigPayload *config;
    float min_thrust, max_thrust, tilt_tangent_sq;
    int stationary_landing;
} SolverLimits;

typedef struct {
    float direction[3], thrust;
    float inverse_direction_length;
    float position_gradient[3], velocity_gradient[3];
} NmpcStage;

typedef struct {
    float position_ned_m[3], velocity_ned_mps[3];
} NmpcTrackingTarget;

typedef struct {
    NmpcTrackingTarget targets[HORIZON];
    ProductMotionPoint sample;
    float feedforward[MOVES][3];
    float effort_reference[MOVES][3];
    float best[MOVES][3];
    float trial[MOVES][3];
    float gradient[MOVES][3];
    float command_direction[MOVES][3], command_thrust[MOVES];
    float inverse_thrust[MOVES];
    NmpcStage stages[HORIZON];
} NmpcWorkspace;

static const float thrust_alpha = 0.020f / (0.020f + 0.040f);
static const float direction_alpha = 0.020f / (0.020f + 0.060f);

static NmpcWorkspace work;

NmpcDeadlineStats flight_nmpc_deadline_stats;

/* Per-solve deadline bookkeeping. Only the single NMPC owner touches it. */
typedef struct {
    uint64_t deadline_us;   /* absolute hard deadline; 0 = unbounded */
    uint64_t start_us;      /* entry clock, valid when timing is set */
    uint64_t last_check_us; /* previous fine-grained check, 0 = none yet */
    int timing;             /* entry clock captured; time counters are live */
    int stopped;            /* refinement truncated by the soft reserve */
} DeadlineBudget;

static DeadlineBudget budget;

static void budget_begin(uint64_t deadline_us)
{
    memset(&budget, 0, sizeof(budget));
    budget.deadline_us = deadline_us;
    budget.timing = deadline_us != 0u && clock_now_us(&budget.start_us) == STATUS_OK;
    if (budget.timing)
        budget.last_check_us = budget.start_us;
}

/* Returns non-zero when the solver must stop: the hard deadline was reached, a
 * clock read failed, or the soft reserve (when reserve_us is non-zero) is all
 * that remains. Gaps between consecutive checks are the uninterruptible burst
 * and are accumulated for the target-visible bound. */
static int budget_expired(uint32_t reserve_us)
{
    uint64_t now;
    if (!budget.deadline_us)
        return 0;
    ++flight_nmpc_deadline_stats.deadline_checks;
    if (clock_now_us(&now) != STATUS_OK)
        return 1;
    if (budget.last_check_us && now >= budget.last_check_us) {
        const uint64_t gap = now - budget.last_check_us;
        if (gap > flight_nmpc_deadline_stats.max_check_gap_us)
            flight_nmpc_deadline_stats.max_check_gap_us =
                (uint32_t)(gap > UINT32_MAX ? UINT32_MAX : gap);
    }
    budget.last_check_us = now;
    if (now >= budget.deadline_us)
        return 1;
    if (budget.deadline_us - now <= reserve_us) {
        budget.stopped = 1;
        return 1;
    }
    return 0;
}

/* Close one solve: wall time, histogram, deadline-stop and miss-streak
 * accounting. Called from every return path after budget_begin(). */
static Status finish_solve(Status status)
{
    NmpcDeadlineStats *stats = &flight_nmpc_deadline_stats;
    if (budget.timing) {
        uint64_t now;
        if (clock_now_us(&now) == STATUS_OK && now >= budget.start_us) {
            const uint64_t elapsed = now - budget.start_us;
            const uint64_t bucket = elapsed / NMPC_TIME_BUCKET_US;
            ++stats->solve_count;
            stats->total_solve_us += elapsed;
            if (elapsed > stats->max_solve_us)
                stats->max_solve_us = (uint32_t)(elapsed > UINT32_MAX ? UINT32_MAX : elapsed);
            ++stats->time_hist[bucket < NMPC_TIME_BUCKETS ? bucket : NMPC_TIME_BUCKETS - 1u];
        }
    }
    if (budget.stopped)
        ++stats->deadline_stops;
    if (status == STATUS_DEADLINE_MISSED) {
        ++stats->miss_count;
        if (stats->miss_streak_current < UINT32_MAX)
            ++stats->miss_streak_current;
        if (stats->miss_streak_current > stats->miss_streak_max)
            stats->miss_streak_max = stats->miss_streak_current;
    } else {
        stats->miss_streak_current = 0u;
    }
    return status;
}

static float norm_sq(const float v[3])
{
    return v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
}

static int thrust_direction(const float accel[3], float unit[3], float *thrust)
{
    float vector[3] = {accel[0], accel[1], accel[2] - CONTROL_GRAVITY_MPS2};
    const float magnitude = sqrtf(norm_sq(vector));
    if (!isfinite(magnitude) || magnitude < 0.1f)
        return 0;
    for (unsigned axis = 0; axis < 3; ++axis)
        unit[axis] = vector[axis] / magnitude;
    *thrust = magnitude;
    return 1;
}

static int feasible_force(const SolverLimits *limits, const float a[3])
{
    const float z = CONTROL_GRAVITY_MPS2 - a[2];
    const float horizontal_sq = a[0] * a[0] + a[1] * a[1];
    const float total_sq = horizontal_sq + z * z;
    return z > 0.0f && horizontal_sq <= limits->tilt_tangent_sq * z * z &&
           total_sq >= limits->min_thrust * limits->min_thrust &&
           total_sq <= limits->max_thrust * limits->max_thrust;
}

/* Intersect each move with the input and slew box. A bounded search from a
 * known feasible point then enforces the circular cone and thrust magnitude. */
static int constrain_move(const SolverLimits *limits, const float previous[3],
                          const float requested[3], float dt, float out[3])
{
    const ControlModelBounds *bounds = limits->bounds;
    float base[3], trial[3];
    for (unsigned axis = 0; axis < 3; ++axis) {
        const float slew = dt * bounds->input_slew_max[axis];
        const float lo = fmaxf(bounds->input_min[axis], previous[axis] - slew);
        const float hi = fminf(bounds->input_max[axis], previous[axis] + slew);
        if (!(lo <= hi) || !isfinite(requested[axis]))
            return 0;
        base[axis] = clip(previous[axis], lo, hi);
        trial[axis] = clip(requested[axis], lo, hi);
    }
    if (feasible_force(limits, trial)) {
        memcpy(out, trial, sizeof(trial));
        return 1;
    }
    if (!feasible_force(limits, base))
        return 0;
    float low = 0.0f, high = 1.0f;
    memcpy(out, base, sizeof(base));
    for (unsigned i = 0; i < 8; ++i) {
        const float q = 0.5f * (low + high);
        float candidate[3];
        for (unsigned axis = 0; axis < 3; ++axis)
            candidate[axis] = base[axis] + q * (trial[axis] - base[axis]);
        if (feasible_force(limits, candidate)) {
            low = q;
            memcpy(out, candidate, sizeof(candidate));
        } else {
            high = q;
        }
    }
    return 1;
}

/* Constrain all moves. Each move is one uninterruptible burst; the deadline is
 * re-checked between moves so a truncation can never be mistaken for a
 * feasibility failure. */
static int constrain_moves(const SolverLimits *limits, const float seed[3],
                           float moves[MOVES][3], uint32_t reserve_us, int *aborted)
{
    const float *previous = seed;
    *aborted = 0;
    for (unsigned k = 0; k < MOVES; ++k) {
        if (budget_expired(reserve_us)) {
            ++flight_nmpc_deadline_stats.constrain_aborts;
            *aborted = 1;
            return 0;
        }
        if (!constrain_move(limits, previous, moves[k], step_s, moves[k]))
            return 0;
        previous = moves[k];
    }
    return 1;
}

Status nmpc_limit_acceleration(const float requested[3], const float previous[3], float dt,
                               const SafetyEnvelope *envelope, float mass_kg, float out[3])
{
    if (!finite_array(requested, 3) || !finite_array(previous, 3) ||
        !isfinite(dt) || dt <= 0.0f || !isfinite(mass_kg) || mass_kg <= 0.0f)
        return STATUS_INVALID_ARGUMENT;
    ControlModelBounds bounds;
    const Status status = control_backend_model_get_constraints(envelope, &bounds);
    if (status != STATUS_OK)
        return status;
    const ProductSafetyEnvelopePayload *ext = &envelope->vehicle_extension;
    const float tangent = tanf(ext->max_tilt_rad);
    const SolverLimits limits = {&bounds, NULL, ext->min_total_thrust_n / mass_kg,
        ext->max_total_thrust_n / mass_kg, tangent * tangent, 0};
    return constrain_move(&limits, previous, requested, dt, out)
        ? STATUS_OK : STATUS_OUT_OF_RANGE;
}

static float interval_violation(float value, float lower, float upper)
{
    return fmaxf(0.0f, fmaxf(lower - value, value - upper));
}

static float dot(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

static float effort_weight(unsigned move)
{
    /* A constant command keeps the same total weight across the horizon.
     * The last move is held over all remaining prediction stages. */
    const unsigned stages = move + 1u == MOVES ? HORIZON - MOVES + 1u : 1u;
    return stages * ((float)MOVES / HORIZON);
}

static float rollout(const SolverLimits *limits, PredictedState state,
                     const float seed[3], const float moves[MOVES][3],
                     float *max_violation, int record_gradient,
                     uint32_t reserve_us, int *aborted)
{
    float cost = 0.0f, violation = 0.0f;
    *aborted = 0;
    for (unsigned k = 0; k < MOVES; ++k) {
        const float *previous = k ? moves[k - 1u] : seed;
        if (!thrust_direction(moves[k], work.command_direction[k], &work.command_thrust[k]))
            return INFINITY;
        for (unsigned axis = 0; axis < 3; ++axis) {
            const float force_error = moves[k][axis] - work.effort_reference[k][axis];
            const float slew = moves[k][axis] - previous[axis];
            cost += effort_weight(k) * limits->config->mpc_r_diag[axis] * force_error * force_error +
                    limits->config->mpc_s_diag[axis] * slew * slew;
        }
    }
    for (unsigned k = 0; k < HORIZON; ++k) {
        if (budget_expired(reserve_us)) {
            ++flight_nmpc_deadline_stats.rollout_aborts;
            *aborted = 1;
            return INFINITY;
        }
        const unsigned move = k < MOVES ? k : MOVES - 1u;
        const NmpcTrackingTarget *target = &work.targets[k];
        const float *weights = k + 1u == HORIZON
            ? limits->config->mpc_qf_diag : limits->config->mpc_q_diag;
        NmpcStage *stage = &work.stages[k];
        state.thrust += thrust_alpha * (work.command_thrust[move] - state.thrust);
        for (unsigned axis = 0; axis < 3; ++axis)
            state.direction[axis] += direction_alpha *
                (work.command_direction[move][axis] - state.direction[axis]);
        const float direction_length = sqrtf(norm_sq(state.direction));
        if (!(direction_length > 0.1f))
            return INFINITY;
        const float reciprocal = 1.0f / direction_length;
        for (unsigned axis = 0; axis < 3; ++axis) {
            state.direction[axis] *= reciprocal;
            const float acceleration = state.thrust * state.direction[axis] +
                (axis == 2u ? CONTROL_GRAVITY_MPS2 : 0.0f);
            state.position[axis] += step_s * state.velocity[axis] +
                                    0.5f * step_s * step_s * acceleration;
            state.velocity[axis] += step_s * acceleration;
            const float position_error = state.position[axis] - target->position_ned_m[axis];
            const float velocity_error = state.velocity[axis] - target->velocity_ned_mps[axis];
            const float pos_limit = state.position[axis] - clip(state.position[axis],
                limits->bounds->state_min[axis], limits->bounds->state_max[axis]);
            const float vel_limit = state.velocity[axis] - clip(state.velocity[axis],
                limits->bounds->state_min[3u + axis], limits->bounds->state_max[3u + axis]);
            float position_gradient = weights[axis] * position_error;
            float velocity_gradient = weights[3u + axis] * velocity_error;
            cost += position_gradient * position_error + velocity_gradient * velocity_error +
                    500.0f * (pos_limit * pos_limit + vel_limit * vel_limit);
            if (limits->stationary_landing && axis < 2u && k + 1u == HORIZON) {
                /* Continue evaluating the horizontal error over one preview
                 * with terminal velocity held. This values braking residual
                 * drift before a vertical landing segment can advance. */
                const float sum_t = step_s * HORIZON * (HORIZON + 1u) / 2.0f;
                const float sum_t2 = sum_t * step_s * (2u * HORIZON + 1u) / 3.0f;
                const float position_sum = HORIZON * position_error + sum_t * velocity_error;
                const float velocity_sum = sum_t * position_error + sum_t2 * velocity_error;
                const float tail_position = weights[axis] * position_sum;
                const float tail_velocity = weights[axis] * velocity_sum +
                    HORIZON * weights[3u + axis] * velocity_error;
                cost += position_error * tail_position + velocity_error * tail_velocity;
                position_gradient += tail_position;
                velocity_gradient += tail_velocity;
            }
            violation = fmaxf(violation, fmaxf(fabsf(pos_limit), fabsf(vel_limit)));
            if (record_gradient) {
                stage->position_gradient[axis] = 2.0f * position_gradient + 1000.0f * pos_limit;
                stage->velocity_gradient[axis] = 2.0f * velocity_gradient + 1000.0f * vel_limit;
                stage->direction[axis] = state.direction[axis];
            }
        }
        if (record_gradient) {
            stage->inverse_direction_length = reciprocal;
            stage->thrust = state.thrust;
        }
    }
    *max_violation = violation;
    return cost;
}

/* Pull the objective gradient back through the discrete prediction. For a
 * normalized vector the Jacobian is (I - n*n^T) divided by its prior norm.
 * This pass is a short fixed-size burst; the sweep loop checks the deadline
 * immediately before it and a later rollout checks it again step by step. */
static float backward_gradient(const SolverLimits *limits, const float seed[3])
{
    float position_adj[3] = {0}, velocity_adj[3] = {0}, direction_adj[3] = {0};
    float thrust_adj = 0.0f;
    memset(work.gradient, 0, sizeof(work.gradient));
    for (unsigned k = 0; k < MOVES; ++k) {
        const float *previous = k ? work.best[k - 1u] : seed;
        work.inverse_thrust[k] = 1.0f / work.command_thrust[k];
        for (unsigned axis = 0; axis < 3; ++axis) {
            const float slew = work.best[k][axis] - previous[axis];
            const float change = 2.0f * limits->config->mpc_s_diag[axis] * slew;
            work.gradient[k][axis] += change + 2.0f * effort_weight(k) *
                limits->config->mpc_r_diag[axis] * (work.best[k][axis] - work.effort_reference[k][axis]);
            if (k)
                work.gradient[k - 1u][axis] -= change;
        }
    }

    for (unsigned k = HORIZON; k-- > 0;) {
        const unsigned move = k < MOVES ? k : MOVES - 1u;
        const NmpcStage *stage = &work.stages[k];
        float acceleration_adj[3], command_dir_adj[3];
        for (unsigned axis = 0; axis < 3; ++axis) {
            position_adj[axis] += stage->position_gradient[axis];
            velocity_adj[axis] += stage->velocity_gradient[axis];
            acceleration_adj[axis] = 0.5f * step_s * step_s * position_adj[axis] +
                                        step_s * velocity_adj[axis];
            velocity_adj[axis] += step_s * position_adj[axis];
            direction_adj[axis] += stage->thrust * acceleration_adj[axis];
        }
        thrust_adj += dot(acceleration_adj, stage->direction);
        const float alignment = dot(direction_adj, stage->direction);
        for (unsigned axis = 0; axis < 3; ++axis) {
            const float input_adj = (direction_adj[axis] - alignment * stage->direction[axis]) *
                                    stage->inverse_direction_length;
            command_dir_adj[axis] = direction_alpha * input_adj;
            direction_adj[axis] = (1.0f - direction_alpha) * input_adj;
        }
        const float *direction = work.command_direction[move];
        const float along_force = dot(command_dir_adj, direction);
        for (unsigned axis = 0; axis < 3; ++axis)
            work.gradient[move][axis] += thrust_alpha * thrust_adj * direction[axis] +
                (command_dir_adj[axis] - along_force * direction[axis]) * work.inverse_thrust[move];
        thrust_adj *= 1.0f - thrust_alpha;
    }

    float magnitude = 0.0f;
    for (unsigned k = 0; k < MOVES; ++k) {
        if (!finite_array(work.gradient[k], 3))
            return INFINITY;
        for (unsigned axis = 0; axis < 3; ++axis)
            magnitude = fmaxf(magnitude, fabsf(work.gradient[k][axis]));
    }
    return magnitude;
}

static int limits_valid(const SolverLimits *limits)
{
    const ControlModelBounds *bounds = limits->bounds;
    if (!isfinite(limits->min_thrust) || !isfinite(limits->max_thrust) ||
        !isfinite(limits->tilt_tangent_sq) || limits->min_thrust < 0.0f ||
        limits->min_thrust > CONTROL_GRAVITY_MPS2 ||
        limits->max_thrust < CONTROL_GRAVITY_MPS2)
        return 0;
    for (unsigned i = 0; i < 6; ++i)
        if (!isfinite(bounds->state_min[i]) || !isfinite(bounds->state_max[i]) ||
            bounds->state_min[i] >= bounds->state_max[i])
            return 0;
    for (unsigned i = 0; i < 3; ++i)
        if (!isfinite(bounds->input_min[i]) || !isfinite(bounds->input_max[i]) ||
            bounds->input_min[i] > bounds->input_max[i] ||
            !isfinite(bounds->input_slew_max[i]) || bounds->input_slew_max[i] <= 0.0f)
            return 0;
    return 1;
}

static int uses_landing_plane(const VehicleDirective *directive)
{
    return directive &&
           (directive->operation_code == PRODUCT_OP_LAND ||
            (directive->operation_code == PRODUCT_OP_RETURN &&
             !(directive->payload.target_valid_mask & PRODUCT_DIRECTIVE_TARGET_POSITION)));
}

static int horizontally_stationary(const ProductMotionPoint *point)
{
    const float *v = point->velocity_ned_mps;
    const float *a = point->acceleration_ned_mps2;
    return v[0] * v[0] + v[1] * v[1] <= 0.0004f &&
           a[0] * a[0] + a[1] * a[1] <= 0.0004f;
}

static unsigned feedback_seed_axes(const VehicleDirective *directive, const ProductMotionPoint *last)
{
    if (!directive)
        return 0u;
    if (directive->operation_code == PRODUCT_OP_MISSION) {
        /* A waypoint is reached only after the estimated position and speed
         * settle. Once the preview ends at rest, offer a tracking candidate
         * that can recover a missed stop in all three axes. */
        if (norm_sq(last->velocity_ned_mps) <= 0.0004f &&
            norm_sq(last->acceleration_ned_mps2) <= 0.0004f)
            return 3u;
    }
#if defined(FLIGHT_HOST_TEST)
    /* Compare horizontal braking against feedforward during SIL landing. */
    if (directive->policy_id == 2u && uses_landing_plane(directive))
        return 2u;
#endif
    return 0u;
}

Status nmpc_plan(const ControllerInput *input, const ProductControllerConfigPayload *config,
                 const float seed[3], uint64_t deadline_us, NmpcResult *out)
{
    if (!input || !config || !seed || !out || !input->navigation ||
        !input->safety_envelope || !input->reference || !input->control_model_view ||
        !isfinite(config->mass_kg) || config->mass_kg <= 0.0f)
        return STATUS_INVALID_ARGUMENT;
    const ProductSafetyEnvelopePayload *envelope = &input->safety_envelope->vehicle_extension;
    const NavStateCore *navigation = &input->navigation->core;
    if (!isfinite(envelope->max_tilt_rad) || envelope->max_tilt_rad <= 0.0f ||
        envelope->max_tilt_rad >= 1.4f || !finite_array(seed, 3) ||
        !finite_array(navigation->position_ned_m, 3) ||
        !finite_array(navigation->velocity_ned_mps, 3) ||
        !isfinite(config->actuation_preview_delay_s) ||
        config->actuation_preview_delay_s < 0.0f || config->actuation_preview_delay_s > 1.0f)
        return STATUS_INVALID_ARGUMENT;
    const float tangent = tanf(envelope->max_tilt_rad);
    SolverLimits limits = {&input->control_model_view->bounds, config,
        envelope->min_total_thrust_n / config->mass_kg,
        envelope->max_total_thrust_n / config->mass_kg, tangent * tangent, 0};
    if (!limits_valid(&limits))
        return STATUS_MODEL_OUT_OF_DOMAIN;
    /* The wall budget covers the reference preload as well: the first check
     * after it measures the fixed prologue as the initial uninterruptible
     * burst. Deadline 0 keeps the unbounded (host regression) behaviour. */
    budget_begin(deadline_us);
    const uint64_t time = input->control_time_us +
        (uint64_t)(config->actuation_preview_delay_s * 1000000.0f);
    uint32_t reference_step;
    Status status = control_reference_grid(input->reference, &reference_step);
    if (status != STATUS_OK)
        return finish_solve(status);
    ProductMotionPoint point;
    status = control_sample_reference_on_grid(input->reference, time, reference_step, &point);
    if (status != STATUS_OK)
        return finish_solve(status);
    limits.stationary_landing = uses_landing_plane(input->directive) &&
        horizontally_stationary(&point);
    memcpy(work.feedforward[0], point.acceleration_ned_mps2, sizeof(work.feedforward[0]));
    ProductMotionPoint *sample = &work.sample;
    float *held_acceleration = work.effort_reference[MOVES - 1u];
    for (unsigned i = 0; i < HORIZON; ++i) {
        status = control_sample_reference_on_grid(input->reference,
            time + (i + 1u) * NMPC_PERIOD_US, reference_step, sample);
        if (status != STATUS_OK)
            return finish_solve(status);
        if (limits.stationary_landing && !horizontally_stationary(sample))
            limits.stationary_landing = 0;
        if (i + 1u < MOVES) {
            memcpy(work.feedforward[i + 1u], sample->acceleration_ned_mps2,
                   sizeof(work.feedforward[0]));
            if (i + 2u == MOVES)
                memcpy(held_acceleration, sample->acceleration_ned_mps2, sizeof(work.effort_reference[0]));
        } else if (i + 1u < HORIZON) {
            for (unsigned axis = 0; axis < 3; ++axis)
                held_acceleration[axis] += sample->acceleration_ned_mps2[axis];
        }
        NmpcTrackingTarget *target = &work.targets[i];
        for (unsigned axis = 0; axis < 3; ++axis) {
            const ControlModelBounds *bounds = limits.bounds;
            target->position_ned_m[axis] = sample->position_ned_m[axis];
            target->velocity_ned_mps[axis] = sample->velocity_ned_mps[axis];
            if (interval_violation(target->position_ned_m[axis],
                    bounds->state_min[axis], bounds->state_max[axis]) > constraint_tolerance ||
                interval_violation(target->velocity_ned_mps[axis],
                    bounds->state_min[3u + axis], bounds->state_max[3u + axis]) > constraint_tolerance)
                return finish_solve(STATUS_OUT_OF_RANGE);
        }
    }
    memcpy(work.effort_reference, work.feedforward, (MOVES - 1u) * sizeof(work.feedforward[0]));
    /* The held move minimizes squared effort against the mean feedforward
     * over its stages, omitting the constant independent of the decision. */
    for (unsigned axis = 0; axis < 3; ++axis)
        held_acceleration[axis] /= HORIZON - MOVES + 1u;
    PredictedState initial;
    memcpy(initial.position, navigation->position_ned_m, sizeof(initial.position));
    memcpy(initial.velocity, navigation->velocity_ned_mps, sizeof(initial.velocity));
    const float *measured = (navigation->valid_mask & NAV_VALID_ACCELERATION)
        ? navigation->acceleration_ned_mps2 : seed;
    if (!thrust_direction(measured, initial.direction, &initial.thrust))
        return finish_solve(STATUS_MODEL_OUT_OF_DOMAIN);
    memcpy(work.best, work.feedforward, sizeof(work.best));
    /* Seed the search unconditionally (reserve 0 = hard deadline only). The
     * first certified rollout is what lets a later soft stop return a plan. */
    int aborted = 0;
    if (!constrain_moves(&limits, seed, work.best, 0u, &aborted))
        return finish_solve(aborted ? STATUS_DEADLINE_MISSED : STATUS_OUT_OF_RANGE);
    float best_violation = 0.0f;
    float best_cost = rollout(&limits, initial, seed, work.best, &best_violation, 1, 0u, &aborted);
    if (aborted)
        return finish_solve(STATUS_DEADLINE_MISSED);
    if (!isfinite(best_cost))
        return finish_solve(STATUS_NUMERIC_ERROR);

    const unsigned tracking_axes = feedback_seed_axes(input->directive, sample);
    if (tracking_axes && !budget_expired(refinement_reserve_us)) {
        memcpy(work.trial, work.feedforward, sizeof(work.trial));
        for (unsigned k = 0; k < MOVES; ++k) {
            const float t = k * step_s;
            const float *position = k ? work.targets[k - 1u].position_ned_m : point.position_ned_m;
            const float *velocity = k ? work.targets[k - 1u].velocity_ned_mps : point.velocity_ned_mps;
            for (unsigned axis = 0; axis < tracking_axes; ++axis) {
                const float position_error = position[axis] -
                    (initial.position[axis] + t * initial.velocity[axis]);
                const float velocity_error = velocity[axis] - initial.velocity[axis];
                work.trial[k][axis] += config->fallback_kp_per_s2[axis] * position_error +
                    config->fallback_kd_per_s[axis] * velocity_error;
            }
        }
        int trial_aborted = 0;
        if (constrain_moves(&limits, seed, work.trial, refinement_reserve_us, &trial_aborted)) {
            float violation = 0.0f;
            const float cost = rollout(&limits, initial, seed, work.trial, &violation, 0,
                                       refinement_reserve_us, &trial_aborted);
            if (!trial_aborted && isfinite(cost) && violation <= constraint_tolerance &&
                (best_violation > constraint_tolerance || cost < best_cost)) {
                memcpy(work.best, work.trial, sizeof(work.best));
                best_cost = rollout(&limits, initial, seed, work.best, &best_violation,
                                    1, 0u, &aborted);
                if (aborted)
                    return finish_solve(STATUS_DEADLINE_MISSED);
            }
        }
    }

    out->step_norm = 0.0f;
    for (unsigned sweep = 0; sweep < SWEEPS; ++sweep) {
        const uint32_t reserve = best_violation <= constraint_tolerance
            ? refinement_reserve_us : 0u;
        if (budget_expired(reserve))
            break;
        const float max_gradient = backward_gradient(&limits, seed);
        if (!isfinite(max_gradient))
            return finish_solve(STATUS_NUMERIC_ERROR);
        if (max_gradient < 0.0001f)
            break;
        float scale = 0.45f / fmaxf(1.0f, max_gradient);
        int improved = 0;
        for (unsigned attempt = 0; attempt < BACKTRACKS; ++attempt, scale *= 0.5f) {
            if (budget_expired(reserve))
                break;
            for (unsigned k = 0; k < MOVES; ++k)
                for (unsigned axis = 0; axis < 3; ++axis)
                    work.trial[k][axis] = work.best[k][axis] - scale * work.gradient[k][axis];
            int constrain_aborted = 0;
            if (!constrain_moves(&limits, seed, work.trial, reserve, &constrain_aborted)) {
                if (constrain_aborted)
                    break;
                continue;
            }
            float trial_violation = 0.0f;
            int rollout_aborted = 0;
            /* The gradient pass only resumes after an accepted trial. Keep
             * its stages during evaluation so it needs no second rollout. */
            const float cost = rollout(&limits, initial, seed, work.trial, &trial_violation,
                                       sweep + 1u < SWEEPS, reserve, &rollout_aborted);
            if (rollout_aborted)
                break;
            const int trial_feasible = trial_violation <= constraint_tolerance;
            const int best_feasible = best_violation <= constraint_tolerance;
            if (isfinite(cost) && (trial_feasible == best_feasible ? cost < best_cost : trial_feasible)) {
                memcpy(work.best, work.trial, sizeof(work.best));
                best_cost = cost;
                best_violation = trial_violation;
                out->step_norm = scale * max_gradient;
                improved = 1;
                break;
            }
        }
        if (!improved || budget_expired(reserve))
            break;
    }
    if (budget_expired(0u))
        return finish_solve(STATUS_DEADLINE_MISSED);
    out->constraint_violation = best_violation;
    out->cost = best_cost;
    if (best_violation > constraint_tolerance)
        return finish_solve(STATUS_OUT_OF_RANGE);
    memcpy(out->acceleration, work.best[0], sizeof(out->acceleration));
    return finish_solve(STATUS_OK);
}
