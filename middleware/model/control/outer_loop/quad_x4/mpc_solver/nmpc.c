/* Fixed-size nonlinear shooting for the cascaded QUAD_X4 controller. */
#include "nmpc.h"
#include "attitude_rate_control/controller_internal.h"

enum { HORIZON = 20, MOVES = 5, SWEEPS = 3, BACKTRACKS = 3 };
/* Reserve wall time for preemptions and result publication once a feasible
 * rollout exists. The hard deadline still applies to every returned plan. */
static const uint64_t refinement_reserve_us = 600u;
static const float step_s = 0.020f;
static const float constraint_tolerance = 0.001f;

typedef struct {
    float position[3], velocity[3], direction[3], thrust;
} PredictedState;

typedef struct {
    const ControlModelBounds *bounds;
    const ProductControllerConfigPayload *config;
    float min_thrust, max_thrust, tilt_tangent_sq;
} SolverLimits;

typedef struct {
    float direction[3], thrust;
    float direction_length;
    float position_gradient[3], velocity_gradient[3];
} NmpcStage;

typedef struct {
    ProductMotionPoint points[HORIZON];
    float feedforward[MOVES][3];
    float best[MOVES][3];
    float trial[MOVES][3];
    float gradient[MOVES][3];
    float command_direction[MOVES][3], command_thrust[MOVES];
    NmpcStage stages[HORIZON];
} NmpcWorkspace;

static const float thrust_alpha = 0.020f / (0.020f + 0.040f);
static const float direction_alpha = 0.020f / (0.020f + 0.060f);

static NmpcWorkspace work;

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

static int constrain_moves(const SolverLimits *limits, const float seed[3],
                           float moves[MOVES][3])
{
    const float *previous = seed;
    for (unsigned k = 0; k < MOVES; ++k) {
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
        ext->max_total_thrust_n / mass_kg, tangent * tangent};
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

static float rollout(const SolverLimits *limits, PredictedState state,
                     const float seed[3], const float moves[MOVES][3],
                     float *max_violation, int record_gradient)
{
    float cost = 0.0f, violation = 0.0f;
    for (unsigned k = 0; k < MOVES; ++k) {
        const float *previous = k ? moves[k - 1u] : seed;
        if (!thrust_direction(moves[k], work.command_direction[k], &work.command_thrust[k]))
            return INFINITY;
        for (unsigned axis = 0; axis < 3; ++axis) {
            const float force_error = moves[k][axis] - work.feedforward[k][axis];
            const float slew = moves[k][axis] - previous[axis];
            cost += limits->config->mpc_r_diag[axis] * force_error * force_error +
                    limits->config->mpc_s_diag[axis] * slew * slew;
        }
    }
    for (unsigned k = 0; k < HORIZON; ++k) {
        const unsigned move = k < MOVES ? k : MOVES - 1u;
        const ProductMotionPoint *target = &work.points[k];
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
            cost += weights[axis] * position_error * position_error +
                    weights[3u + axis] * velocity_error * velocity_error +
                    500.0f * (pos_limit * pos_limit + vel_limit * vel_limit);
            violation = fmaxf(violation, fmaxf(fabsf(pos_limit), fabsf(vel_limit)));
            if (record_gradient) {
                stage->position_gradient[axis] = 2.0f * weights[axis] * position_error + 1000.0f * pos_limit;
                stage->velocity_gradient[axis] = 2.0f * weights[3u + axis] * velocity_error + 1000.0f * vel_limit;
                stage->direction[axis] = state.direction[axis];
            }
        }
        if (record_gradient) {
            stage->direction_length = direction_length;
            stage->thrust = state.thrust;
        }
    }
    *max_violation = violation;
    return cost;
}

/* Pull the objective gradient back through the discrete prediction. For a
 * normalized vector the Jacobian is (I - n*n^T) divided by its prior norm. */
static float backward_gradient(const SolverLimits *limits, const float seed[3])
{
    float position_adj[3] = {0}, velocity_adj[3] = {0}, direction_adj[3] = {0};
    float thrust_adj = 0.0f;
    memset(work.gradient, 0, sizeof(work.gradient));
    for (unsigned k = 0; k < MOVES; ++k) {
        const float *previous = k ? work.best[k - 1u] : seed;
        for (unsigned axis = 0; axis < 3; ++axis) {
            const float slew = work.best[k][axis] - previous[axis];
            const float change = 2.0f * limits->config->mpc_s_diag[axis] * slew;
            work.gradient[k][axis] += change + 2.0f * limits->config->mpc_r_diag[axis] *
                (work.best[k][axis] - work.feedforward[k][axis]);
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
        const float inv_length = 1.0f / stage->direction_length;
        for (unsigned axis = 0; axis < 3; ++axis) {
            const float input_adj = (direction_adj[axis] - alignment * stage->direction[axis]) *
                                    inv_length;
            command_dir_adj[axis] = direction_alpha * input_adj;
            direction_adj[axis] = (1.0f - direction_alpha) * input_adj;
        }
        const float *direction = work.command_direction[move];
        const float along_force = dot(command_dir_adj, direction);
        const float inv_thrust = 1.0f / work.command_thrust[move];
        for (unsigned axis = 0; axis < 3; ++axis)
            work.gradient[move][axis] += thrust_alpha * thrust_adj * direction[axis] +
                (command_dir_adj[axis] - along_force * direction[axis]) * inv_thrust;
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

static int deadline_approaching(uint64_t deadline_us, uint64_t reserve_us)
{
    uint64_t now;
    return deadline_us && (clock_now_us(&now) != STATUS_OK ||
                           now >= deadline_us || deadline_us - now <= reserve_us);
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
    const SolverLimits limits = {&input->control_model_view->bounds, config,
        envelope->min_total_thrust_n / config->mass_kg,
        envelope->max_total_thrust_n / config->mass_kg, tangent * tangent};
    if (!limits_valid(&limits))
        return STATUS_MODEL_OUT_OF_DOMAIN;
    const uint64_t time = input->control_time_us +
        (uint64_t)(config->actuation_preview_delay_s * 1000000.0f);
    ProductMotionPoint point;
    Status status = control_sample_reference(input->reference, time, &point);
    if (status != STATUS_OK)
        return status;
    memcpy(work.feedforward[0], point.acceleration_ned_mps2, sizeof(work.feedforward[0]));
    for (unsigned i = 0; i < HORIZON; ++i) {
        status = control_sample_reference(input->reference, time + (i + 1u) * NMPC_PERIOD_US, &work.points[i]);
        if (status != STATUS_OK)
            return status;
        if (i + 1u < MOVES)
            memcpy(work.feedforward[i + 1u], work.points[i].acceleration_ned_mps2,
                   sizeof(work.feedforward[0]));
        for (unsigned axis = 0; axis < 3; ++axis) {
            const ControlModelBounds *bounds = limits.bounds;
            if (interval_violation(work.points[i].position_ned_m[axis],
                    bounds->state_min[axis], bounds->state_max[axis]) > constraint_tolerance ||
                interval_violation(work.points[i].velocity_ned_mps[axis],
                    bounds->state_min[3u + axis], bounds->state_max[3u + axis]) > constraint_tolerance)
                return STATUS_OUT_OF_RANGE;
        }
    }
    PredictedState initial;
    memcpy(initial.position, navigation->position_ned_m, sizeof(initial.position));
    memcpy(initial.velocity, navigation->velocity_ned_mps, sizeof(initial.velocity));
    const float *measured = (navigation->valid_mask & NAV_VALID_ACCELERATION)
        ? navigation->acceleration_ned_mps2 : seed;
    if (!thrust_direction(measured, initial.direction, &initial.thrust))
        return STATUS_MODEL_OUT_OF_DOMAIN;
    memcpy(work.best, work.feedforward, sizeof(work.best));
    if (!constrain_moves(&limits, seed, work.best))
        return STATUS_OUT_OF_RANGE;
    float best_violation = 0.0f;
    float best_cost = rollout(&limits, initial, seed, work.best, &best_violation, 1);
    if (!isfinite(best_cost))
        return STATUS_NUMERIC_ERROR;

    out->step_norm = 0.0f;
    for (unsigned sweep = 0; sweep < SWEEPS; ++sweep) {
        if (deadline_approaching(deadline_us,
                best_violation <= constraint_tolerance ? refinement_reserve_us : 0u))
            break;
        const float max_gradient = backward_gradient(&limits, seed);
        if (!isfinite(max_gradient))
            return STATUS_NUMERIC_ERROR;
        if (max_gradient < 0.0001f)
            break;
        float scale = 0.45f / fmaxf(1.0f, max_gradient);
        int improved = 0;
        for (unsigned attempt = 0; attempt < BACKTRACKS; ++attempt, scale *= 0.5f) {
            if (deadline_approaching(deadline_us,
                    best_violation <= constraint_tolerance ? refinement_reserve_us : 0u))
                break;
            for (unsigned k = 0; k < MOVES; ++k)
                for (unsigned axis = 0; axis < 3; ++axis)
                    work.trial[k][axis] = work.best[k][axis] - scale * work.gradient[k][axis];
            if (!constrain_moves(&limits, seed, work.trial))
                continue;
            float trial_violation = 0.0f;
            const float cost = rollout(&limits, initial, seed, work.trial, &trial_violation, 0);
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
        if (!improved || deadline_approaching(deadline_us,
                best_violation <= constraint_tolerance ? refinement_reserve_us : 0u))
            break;
        if (sweep + 1u < SWEEPS)
            best_cost = rollout(&limits, initial, seed, work.best, &best_violation, 1);
    }
    if (deadline_approaching(deadline_us, 0u))
        return STATUS_DEADLINE_MISSED;
    out->constraint_violation = best_violation;
    out->cost = best_cost;
    if (best_violation > constraint_tolerance)
        return STATUS_OUT_OF_RANGE;
    memcpy(out->acceleration, work.best[0], sizeof(out->acceleration));
    return STATUS_OK;
}
