#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "runtime_internal.h"
#include "output_guard/actuator_guard.h"
#include "control_interface.h"
#include "guidance_update/guidance.h"
#include "flight_state_machine/fms_internal.h"
#include "fms_contract/fms_model.h"

void flight_m5_test_mission_step(void);
void flight_m5_test_mpc_step(uint32_t *revision);

static uint64_t now_us = 3000000u;
static FmsEngine fms;
static uint32_t sequence;
static bool lose_rc;

static ContractHeader stamp(uint16_t type, uint16_t source, uint64_t ttl_us)
{
    return (ContractHeader){
        .boot_id = 1u, .time_epoch = 1u, .profile_id = PRODUCT_PROFILE_ID,
        .schema_major = CONTRACT_SCHEMA_MAJOR, .schema_minor = CONTRACT_SCHEMA_MINOR,
        .message_type = type, .source_id = source, .frame_id = FRAME_LOCAL_NED,
        .clock_domain_id = CLOCK_DOMAIN_FCU_MONOTONIC, .sequence = ++sequence,
        .timestamp_sample_us = now_us, .timestamp_publish_us = now_us,
        .valid_until_us = now_us + ttl_us,
        .timestamp_quality = TIMESTAMP_QUALITY_HARDWARE_CAPTURED,
        .timestamp_flags = TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED,
        .validity_flags = VALIDITY_PAYLOAD_VALID | VALIDITY_TIME_VALID
    };
}

int runtime_running(void) { return 1; }
Status clock_now_us(uint64_t *out) { *out = now_us; return STATUS_OK; }
Status clock_read(ClockInstant *out)
{
    *out = (ClockInstant){.boot_id = 1u, .time_epoch = 1u, .monotonic_us = now_us};
    return STATUS_OK;
}

typedef struct {
    struct rt_messagequeue *queue;
    uint8_t *pool;
    size_t width, capacity, head, count;
} TestQueue;
static TestQueue queues[3];

static TestQueue *queue_record(struct rt_messagequeue *queue)
{
    for (size_t i = 0; i < sizeof(queues) / sizeof(queues[0]); ++i)
        if (queues[i].queue == queue || !queues[i].queue)
            return &queues[i];
    assert(0 && "unexpected extra queue");
    return NULL;
}

rt_err_t rt_mq_init(struct rt_messagequeue *queue, const char *name, void *pool,
                    rt_size_t width, rt_size_t bytes, unsigned flags)
{
    (void)name;
    (void)flags;
    *queue_record(queue) = (TestQueue){.queue = queue, .pool = pool,
                                      .width = width, .capacity = bytes / width};
    return RT_EOK;
}
rt_err_t rt_mq_detach(struct rt_messagequeue *queue)
{
    *queue_record(queue) = (TestQueue){0};
    return RT_EOK;
}
rt_err_t rt_mq_send(struct rt_messagequeue *queue, const void *buffer, rt_size_t size)
{
    TestQueue *record = queue_record(queue);
    assert(record->queue && record->width == size);
    if (record->count == record->capacity)
        return -RT_EBUSY;
    const size_t tail = (record->head + record->count) % record->capacity;
    memcpy(record->pool + tail * size, buffer, size);
    ++record->count;
    return RT_EOK;
}
rt_ssize_t rt_mq_recv(struct rt_messagequeue *queue, void *buffer, rt_size_t size, rt_int32_t wait)
{
    TestQueue *record = queue_record(queue);
    assert(wait == 0 && record->queue && record->width == size);
    if (record->count == 0u)
        return RT_ERROR;
    memcpy(buffer, record->pool + record->head * size, size);
    record->head = (record->head + 1u) % record->capacity;
    --record->count;
    return (rt_ssize_t)size;
}
rt_err_t rt_mutex_init(struct rt_mutex *mutex, const char *name, unsigned flag)
{
    (void)name;
    (void)flag;
    mutex->count = 0u;
    return RT_EOK;
}
rt_err_t rt_mutex_detach(struct rt_mutex *mutex) { assert(!mutex->count); return RT_EOK; }
rt_err_t rt_mutex_take(struct rt_mutex *mutex, rt_int32_t wait)
{
    (void)wait;
    if (mutex->count)
        return -RT_EBUSY;
    mutex->count = 1u;
    return RT_EOK;
}
rt_err_t rt_mutex_release(struct rt_mutex *mutex)
{
    assert(mutex->count == 1u);
    mutex->count = 0u;
    return RT_EOK;
}
rt_err_t rt_sem_init(struct rt_semaphore *sem, const char *name, unsigned value, unsigned flag)
{
    (void)name;
    (void)flag;
    sem->count = value;
    return RT_EOK;
}
rt_err_t rt_sem_control(struct rt_semaphore *sem, int cmd, void *arg)
{
    (void)sem;
    assert(cmd == RT_IPC_CMD_SET_VLIMIT && (uintptr_t)arg == 1u);
    return RT_EOK;
}
rt_err_t rt_sem_detach(struct rt_semaphore *sem) { sem->count = 0u; return RT_EOK; }
rt_err_t rt_sem_release(struct rt_semaphore *sem) { sem->count = 1u; return RT_EOK; }
rt_base_t rt_hw_interrupt_disable(void) { return 0; }
void rt_hw_interrupt_enable(rt_base_t level) { assert(level == 0); }
rt_tick_t rt_tick_get(void) { return (rt_tick_t)(now_us / 1000u); }
rt_tick_t rt_tick_from_millisecond(rt_int32_t ms) { return (rt_tick_t)ms; }

/* The Host supplies RC-link and actuator evidence. The linked FMS engine
 * still validates and authorizes the request and signs the reference. */
Status fms_policy_update(const FmsInputView *input, FmsOutputView *output)
{
    const CommunicationLinkStatus rc = {
        .header = stamp(MSG_COMMUNICATION_LINK_STATUS, SOURCE_RC, 100000u),
        .link_kind = LINK_KIND_RC, .link_state = lose_rc ? LINK_STATE_LOST : LINK_STATE_HEALTHY,
        .last_rx_us = now_us, .last_valid_frame_us = lose_rc ? now_us - 1000000u : now_us
    };
    FmsInputView simulated = *input;
    simulated.link_statuses = &rc;
    simulated.link_status_count = 1u;
    simulated.presence_mask |= FMS_INPUT_HAS_LINKS;
    return fms_engine_update(&fms, &simulated, output);
}

Status fms_authorize_origin_reset(const ContractHeader *candidate, uint32_t origin,
                                  EstimatorResetRequest *output)
{
    (void)candidate;
    (void)origin;
    (void)output;
    assert(0 && "fixture keeps a fixed navigation origin");
    return STATUS_NOT_READY;
}

static unsigned software_commits;

static Status software_commit(const uint16_t codes[4], uint64_t *applied_us)
{
    for (unsigned i = 0u; i < 4u; ++i)
        assert(codes[i] >= 48u && codes[i] <= 2047u);
    *applied_us = now_us;
    ++software_commits;
    return STATUS_OK;
}

static void software_inhibit(void) {}

static void init_software_actuator(void)
{
    const ActuatorDriver driver = {.commit = software_commit, .inhibit = software_inhibit};
    ProductActuatorConfig config = {
        .profile_hash = PRODUCT_PROFILE_ID, .config_version = 1u,
        .calibration_set_id = 1u, .calibration_hash = 1u,
        .payload = {.output_policy_id = 2u, .calibration_version = 1u, .esc_bit_rate = 300000u}
    };
    for (unsigned i = 0u; i < 4u; ++i) {
        config.payload.motor_to_timer_channel[i] = (uint8_t)(i + 1u);
        config.payload.thrust_curve_count[i] = 2u;
        config.payload.thrust_curve_n[i][1] = config.payload.max_thrust_n[i] = 8.0f;
        config.payload.dshot_curve_code[i][0] = 48u;
        config.payload.dshot_curve_code[i][1] = 2047u;
        config.payload.max_slew_nps[i] = 10000.0f;
    }
    assert(actuator_guard_set_driver(&driver) == STATUS_OK);
    assert(actuator_init(&config) == STATUS_OK);
}

static void publish_simulated_sensors(void)
{
    const uint32_t valid = NAV_VALID_ATTITUDE | NAV_VALID_BODY_RATE | NAV_VALID_HEADING |
        NAV_VALID_HORIZONTAL_POSITION | NAV_VALID_VERTICAL_POSITION |
        NAV_VALID_HORIZONTAL_VELOCITY | NAV_VALID_VERTICAL_VELOCITY | NAV_VALID_ACCELERATION;
    RuntimeData *data = &runtime_data;
    data->nav.header = stamp(MSG_NAVIGATION_SNAPSHOT, SOURCE_M3, 100000u);
    data->nav.state_epoch = data->nav.origin_id = 1u;
    data->nav.core.valid_mask = valid;
    data->nav.core.q_nb_wxyz[0] = 1.0f;
    data->nav.core.position_ned_m[0] = data->nav.core.position_ned_m[1] = 0.25f;
    data->nav.core.position_ned_m[2] = -0.75f;
    data->nav_cap.header = stamp(MSG_NAVIGATION_CAPABILITY, SOURCE_M3, 100000u);
    data->nav_cap.state_epoch = data->nav_cap.origin_id = 1u;
    data->nav_cap.capability_mask = valid;
    data->nav_cap.solution_state = 1u;
    data->actuator.header = stamp(MSG_ACTUATOR_STATUS, SOURCE_M7, 100000u);
    data->actuator_cap.header = stamp(MSG_ACTUATOR_CAPABILITY, SOURCE_M7, 100000u);
    data->actuator.available_mask = data->actuator_cap.available_mask = 15u;
    data->actuator.actuator_layout_id = data->actuator_cap.actuator_layout_id = PRODUCT_ACTUATOR_LAYOUT_ID;
    for (unsigned i = 0u; i < 4u; ++i) {
        data->actuator_cap.vehicle_extension.max_thrust_n[i] = 8.0f;
        data->actuator_cap.vehicle_extension.max_slew_nps[i] = 10000.0f;
    }
    data->control_cap.header = stamp(MSG_CONTROL_CAPABILITY, SOURCE_M6, 100000u);
    data->control_cap.controllable_dof_mask = 15u;
    data->control_cap.health_state = 1u;
}

static OperationRequest request(uint32_t id, uint16_t command)
{
    return (OperationRequest){
        .header = stamp(MSG_OPERATION_REQUEST, SOURCE_COMPANION, 100000u),
        .request_id = id, .source_session_id = 1u, .command_code = command,
        .execution_deadline_us = now_us + 100000u
    };
}

static void submit_clearance(uint16_t source)
{
    ProductObstacleObservation rays[4] = {0};
    for (unsigned i = 0; i < 4u; ++i) {
        const float east = 0.22f + 0.02f * i;
        rays[i] = (ProductObstacleObservation){
            .header = stamp(MSG_PRODUCT_OBSTACLE_OBSERVATION, source, 500000u),
            .observation_id = i + 1u, .sensor_instance_id = 1u,
            .source_health_epoch = 1u, .origin_id = 1u, .state_epoch = 1u,
            .observation_kind = PRODUCT_OBS_FREE_SPACE_RAY, .confidence_0_to_1 = 1.0f,
            .ray_start_ned_m = {-0.75f, east, -0.75f},
            .ray_end_ned_m = {1.75f, east, -0.75f}
        };
    }
    assert(runtime_submit_obstacle_observations(rays, 4u) == STATUS_OK);
    assert(runtime_submit_obstacle_observations(rays, 4u) == STATUS_BUFFER_FULL);
}

static void step_m6_from_plan(const ControlPlan *plan, ControllerOutput *out, Status expected)
{
    const ControlBundle bundle = {.plan = *plan, .nav = runtime_data.nav,
        .actuator = runtime_data.actuator, .actuator_cap = runtime_data.actuator_cap};
    ControllerInput input;
    runtime_data_controller_input(&bundle, NULL, &input, now_us);
    const Status status = controller_update(&input, out);
    if (expected == STATUS_OK)
        assert(status == STATUS_OK);
    else
        assert(status != STATUS_OK);
}

static void test_position_hold_recovery(uint16_t observation_source, bool timeout, bool actuator_fault,
                                        bool fenced)
{
    const ControlPlan *plan = &runtime_data.control_plan;
    ControllerOutput control;
    ActuatorStatus actuator_status;
    fms.flight.arm_state = ARM_STATE_ARMED;
    fms.flight.flight_mode = FLIGHT_MODE_POS_HOLD;
    fms.flight.arming_start_us = now_us;
    fms.land.state = LANDED_STATE_IN_AIR;
    if (fenced) {
        const ProductGeofenceSnapshot fence = {
            .validity = PRODUCT_GEOFENCE_VALID, .frame_id = FRAME_LOCAL_NED,
            .fence_id = 1u, .origin_id = 1u, .state_epoch = 1u,
            .kind = PRODUCT_GEOFENCE_KEEP_IN, .vertex_count = 4u,
            .vertices_ne_m = {{-3.0f, -3.0f}, {3.0f, -3.0f}, {3.0f, 3.0f}, {-3.0f, 3.0f}},
            .max_height_above_home_m = 5.0f
        };
        assert(fms_geofence_configure(&fms, &fence) == STATUS_OK);
        fms.config.payload.geofence_required = 1u;
    }
    for (unsigned tick = 0; tick < 2u; ++tick) {
        now_us += 20000u;
        publish_simulated_sensors();
        submit_clearance(observation_source);
        flight_m5_test_mission_step();
    }
    assert(plan->guidance_status.guidance_state == GUIDANCE_STATE_ACTIVE);
    const ActuationPermit old_permit = plan->permit;
    step_m6_from_plan(plan, &control, STATUS_OK);
    const ActuatorDemand old_demand = control.actuator_demand;
    assert(actuator_apply(&old_demand, &old_permit, &actuator_status) == STATUS_OK);
    assert(actuator_guard_frame_boundary(now_us) == STATUS_OK);
    for (unsigned tick = 0; tick < 14u; ++tick) {
        now_us += 20000u;
        publish_simulated_sensors();
        flight_m5_test_mission_step();
        if (plan->guidance_status.guidance_state == GUIDANCE_STATE_REJECTED) break;
    }
    assert(plan->guidance_status.guidance_state == GUIDANCE_STATE_REJECTED);
    step_m6_from_plan(plan, &control, STATUS_NOT_READY);
    const ControlCapability rejected_capability = control.capability;

    now_us += 20000u;
    publish_simulated_sensors();
    runtime_data.control_cap = rejected_capability;
    if (actuator_fault)
        runtime_data.actuator.fault_mask = 1u;
    flight_m5_test_mission_step();
    if (actuator_fault) {
        assert(fms.flight.failsafe_level == FAILSAFE_TERMINAL && fms.flight.terminal_latched);
        assert(plan->permit.permit_flags == PERMIT_FLAG_REVOKED);
        assert(actuator_apply(&old_demand, &old_permit, &actuator_status) != STATUS_OK);
        assert(software_commits == 1u);
        puts("Combined obstacle-feed loss and actuator failure: terminal protection overrides M5 recovery PASS");
        return;
    }
    assert(fms.flight.failsafe_level == FAILSAFE_ACTION_REQUIRED);
    assert(fms.flight.flight_mode == (fenced ? FLIGHT_MODE_AUTO_LAND : FLIGHT_MODE_EMERGENCY_LAND));
    assert(plan->guidance_status.reference_kind ==
           (fenced ? GUIDANCE_REFERENCE_TRAJECTORY : GUIDANCE_REFERENCE_ALTITUDE_AUTOMATIC));
    assert(plan->permit.permit_flags == PERMIT_FLAG_REVOKED);
    assert(actuator_apply(&old_demand, &old_permit, &actuator_status) != STATUS_OK);

    if (timeout) {
        const uint64_t deadline = fms.permit.reference_rebind_until_us;
        assert(deadline > now_us);
        now_us = deadline;
        publish_simulated_sensors();
        runtime_data.control_cap = rejected_capability;
        flight_m5_test_mission_step();
        assert(fms.flight.failsafe_level == FAILSAFE_TERMINAL);
        assert(fms.flight.terminal_latched);
        assert(software_commits == 1u);
        puts("M5 position hold dropout: unavailable M6 after the handoff deadline latches terminal protection PASS");
        return;
    }

    now_us += 20000u;
    publish_simulated_sensors();
    runtime_data.control_cap = rejected_capability;
    flight_m5_test_mission_step();
    assert(plan->permit.permit_flags == PERMIT_SCOPE_CONTROL_ACTIVE);
    assert(plan->permit.reference_epoch != old_permit.reference_epoch);
    step_m6_from_plan(plan, &control, STATUS_OK);
    assert(actuator_apply(&control.actuator_demand, &plan->permit, &actuator_status) == STATUS_OK);
    assert(actuator_guard_frame_boundary(now_us) == STATUS_OK);
    assert(software_commits == 2u);
    assert(!fms.flight.terminal_latched);
    puts(fenced ? "M5 obstacle-feed loss inside fence: certified 3-D landing and replacement permit PASS" :
         "M5 position hold dropout: M4 revokes old permit and M6/M7 commit bounded landing under the new one PASS");
}

static void test_native_safety_inputs(uint16_t observation_source)
{
    ProductFmsInputExtension energy = {
        .header = stamp(MSG_PRODUCT_FMS_INPUT_EXTENSION, SOURCE_PLATFORM, 120000u),
        .valid_mask = PRODUCT_FMS_EXT_ENERGY_STATE | PRODUCT_FMS_EXT_BATTERY_FRACTION,
        .energy_state = ENERGY_NORMAL, .battery_remaining_fraction = 0.80f
    };
    ProductFmsInputExtension contact = {
        .header = stamp(MSG_PRODUCT_FMS_INPUT_EXTENSION, SOURCE_PLATFORM, 30000u),
        .valid_mask = PRODUCT_FMS_EXT_GROUND_CONTACT,
        .ground_contact_state = GROUND_CONTACT_NO_CONTACT
    };
    assert(runtime_submit_fms_safety_observation(&energy) == STATUS_OK);
    assert(runtime_submit_fms_safety_observation(&contact) == STATUS_OK);
    assert(runtime_submit_fms_safety_observation(&contact) == STATUS_STALE_DATA);
    energy.battery_remaining_fraction = 1.01f;
    assert(runtime_submit_fms_safety_observation(&energy) == STATUS_INVALID_ARGUMENT);

    fms.flight.arm_state = ARM_STATE_ARMED;
    fms.flight.flight_mode = FLIGHT_MODE_POS_HOLD;
    fms.flight.arming_start_us = now_us;
    fms.land.state = LANDED_STATE_IN_AIR;
    const uint64_t since = now_us;
    for (unsigned tick = 1u; tick <= 6u; ++tick) {
        now_us = since + 20000u * tick;
        publish_simulated_sensors();
        submit_clearance(observation_source);
        flight_m5_test_mission_step();
        if (tick == 1u) {
            assert(fms.flight.energy_monitor_active);
            assert(fms.land.evidence_mask & LANDED_EVIDENCE_GROUND_CONTACT);
        } else if (tick < 6u) {
            assert(fms.flight.flight_mode == FLIGHT_MODE_POS_HOLD);
            assert(!(fms.land.evidence_mask & LANDED_EVIDENCE_GROUND_CONTACT));
        }
    }
    assert(fms.flight.failsafe_level == FAILSAFE_ACTION_REQUIRED);
    assert(fms.flight.flight_mode == FLIGHT_MODE_AUTO_LAND);
    assert(!fms.flight.critical_energy_latched);
    puts("Native safety ingress: replay and invalid battery rejected, contact expires independently, stale energy selects LAND PASS");
}

static void publish_voltage_energy(uint8_t state, uint64_t lease_us)
{
    ProductFmsInputExtension energy = {
        .header = stamp(MSG_PRODUCT_FMS_INPUT_EXTENSION, SOURCE_PLATFORM, lease_us),
        .valid_mask = PRODUCT_FMS_EXT_ENERGY_STATE, .energy_state = state
    };
    energy.header.timestamp_sample_us -= 2000u;
    energy.header.event_time_uncertainty_us = 2000u;
    energy.header.timestamp_quality = TIMESTAMP_QUALITY_RECEIVE_TIME_ESTIMATED;
    energy.header.timestamp_flags |= TIMESTAMP_FLAG_EVENT_BRACKETED;
    assert(runtime_submit_fms_safety_observation(&energy) == STATUS_OK);
}

static void test_combined_faults(const char *scenario, uint16_t observation_source)
{
    const bool hard_actuator = strcmp(scenario, "--combined-actuator") == 0;
    const bool stale_power = strcmp(scenario, "--combined-stale-power") == 0;
    const bool low_power = strcmp(scenario, "--combined-low-power") == 0;
    const bool expired_home = strcmp(scenario, "--combined-expired-home") == 0;
    const bool navigation_loss = strcmp(scenario, "--combined-navigation") == 0;
    const bool healthy_return = strcmp(scenario, "--combined-control-return") == 0;
    assert(hard_actuator || stale_power || low_power || expired_home || navigation_loss || healthy_return);

    fms.flight.arm_state = ARM_STATE_ARMED;
    fms.flight.flight_mode = FLIGHT_MODE_POS_HOLD;
    fms.flight.arming_start_us = now_us;
    fms.land.state = LANDED_STATE_IN_AIR;
    for (unsigned tick = 0; tick < 2u; ++tick) {
        now_us += 20000u;
        publish_simulated_sensors();
        publish_voltage_energy(ENERGY_NORMAL, 15000u);
        submit_clearance(observation_source);
        flight_m5_test_mission_step();
    }
    assert(fms.flight.energy_monitor_active && fms.flight.failsafe_level == FAILSAFE_NORMAL);
    const ActuationPermit old_permit = runtime_data.control_plan.permit;
    ControllerOutput control;
    ActuatorStatus actuator;
    step_m6_from_plan(&runtime_data.control_plan, &control, STATUS_OK);
    assert(actuator_apply(&control.actuator_demand, &old_permit, &actuator) == STATUS_OK);
    assert(actuator_guard_frame_boundary(now_us) == STATUS_OK);

    now_us += 20000u;
    assert(now_us < old_permit.permit_expires_at_us);
    lose_rc = true;
    publish_simulated_sensors();
    if (!stale_power)
        publish_voltage_energy(hard_actuator ? ENERGY_CRITICAL :
                               low_power ? ENERGY_LOW : ENERGY_NORMAL, 120000u);
    if (hard_actuator)
        runtime_data.actuator.fault_mask = 1u;
    if (expired_home)
        fms.home.snap.home_expires_at_us = now_us;
    if (navigation_loss) {
        runtime_data.nav.core.valid_mask &=
            ~(NAV_VALID_HORIZONTAL_POSITION | NAV_VALID_HORIZONTAL_VELOCITY);
        runtime_data.nav_cap.capability_mask = runtime_data.nav.core.valid_mask;
    }
    submit_clearance(observation_source);
    flight_m5_test_mission_step();

    assert(fms.flight.failsafe_level == (hard_actuator ? FAILSAFE_TERMINAL : FAILSAFE_ACTION_REQUIRED));
    assert(fms.flight.terminal_latched == hard_actuator);
    if (!hard_actuator)
        assert(fms.flight.flight_mode == (healthy_return ? FLIGHT_MODE_AUTO_RETURN : FLIGHT_MODE_AUTO_LAND));
    assert(actuator_apply(&control.actuator_demand, &old_permit, &actuator) != STATUS_OK);
    assert(software_commits == 1u);

    if (hard_actuator) {
        assert(runtime_data.control_plan.permit.permit_flags == PERMIT_FLAG_REVOKED);
        now_us += 20000u;
        lose_rc = false;
        runtime_data.actuator.fault_mask = 0u;
        publish_simulated_sensors();
        publish_voltage_energy(ENERGY_NORMAL, 120000u);
        submit_clearance(observation_source);
        flight_m5_test_mission_step();
        assert(fms.flight.terminal_latched && fms.flight.critical_energy_latched);
        assert(!fms.permit.active);
        assert(runtime_data.control_plan.permit.permit_flags != PERMIT_SCOPE_CONTROL_ACTIVE);
        assert(software_commits == 1u);
    }
    printf("Combined fault case %s: failsafe selection and previous M7 permit rejection PASS\n", scenario);
}

static void test_autonomous_fence_entry(void)
{
    NavigationSnapshot nav = runtime_data.nav;
    const FmsInputs in = {.now_us = now_us, .nav = &nav, .nav_ok = 1u,
        .cap = &runtime_data.nav_cap, .cap_ok = 1u};
    const ProductGeofenceSnapshot fence = {
        .validity = PRODUCT_GEOFENCE_VALID, .frame_id = FRAME_LOCAL_NED,
        .kind = PRODUCT_GEOFENCE_KEEP_IN, .vertex_count = 4u,
        .vertices_ne_m = {{-2.0f, -2.0f}, {2.0f, -2.0f}, {2.0f, 2.0f}, {-2.0f, 2.0f}},
        .max_height_above_home_m = 5.0f,
    };
    fms.config.payload.geofence_required = 1u;
    assert(!fms_capable_for_mode(&fms, &in, FLIGHT_MODE_AUTO_MISSION, 1u));
    assert(fms_geofence_configure(&fms, &fence) == STATUS_OK);
    assert(fms_capable_for_mode(&fms, &in, FLIGHT_MODE_AUTO_MISSION, 1u));
    assert(fms_capable_for_mode(&fms, &in, FLIGHT_MODE_AUTO_RETURN, 1u));
    nav.core.position_ned_m[0] = 2.1f;
    assert(!fms_capable_for_mode(&fms, &in, FLIGHT_MODE_AUTO_MISSION, 1u));
    assert(!fms_capable_for_mode(&fms, &in, FLIGHT_MODE_AUTO_RETURN, 1u));
    assert(fms_capable_for_mode(&fms, &in, FLIGHT_MODE_ALT_HOLD, 1u));
    nav.core.position_ned_m[0] = 0.25f;
    assert(fms_capable_for_mode(&fms, &in, FLIGHT_MODE_AUTO_LAND, 1u));
    nav.core.valid_mask &= ~NAV_VALID_HORIZONTAL_POSITION;
    assert(!fms_capable_for_mode(&fms, &in, FLIGHT_MODE_AUTO_LAND, 1u));
    fms_geofence_init(&fms);
    fms.config.payload.geofence_required = 0u;
}

static void test_ground_mission_upload_gate(void)
{
    FmsEngine engine = fms;
    MissionUploadCandidate candidate = {
        .header = stamp(MSG_MISSION_UPLOAD_CANDIDATE, SOURCE_GCS, 100000u),
        .source_session_id = 1u, .transaction_id = 2u, .mission_hash = 3u,
        .origin_id = 1u, .state_epoch = 1u,
        .mission = {.mission_id = 7u, .mission_revision = 1u, .mission_hash = 3u, .waypoint_count = 1u}
    };
    candidate.mission.waypoints[0] = (ProductMissionWaypoint){
        .waypoint_id = 1u, .position_ned_m = {0.25f, 0.25f, -0.75f},
        .acceptance_radius_m = 0.15f, .speed_limit_mps = 1.0f
    };
    const FmsInputs input = {.now_us = now_us, .nav = &runtime_data.nav, .nav_ok = 1u,
        .cap = &runtime_data.nav_cap, .cap_ok = 1u, .candidate = &candidate, .candidate_ok = 1u};
    OperationRequest operation = request(2u, PRODUCT_CMD_MISSION_COMMIT);
    operation.header.source_id = SOURCE_GCS;
    operation.payload.valid_mask = PRODUCT_OPERATION_VALID_MISSION_ID |
        PRODUCT_OPERATION_VALID_MISSION_TRANSACTION;
    operation.payload.mission_id = 7u;
    operation.payload.mission_transaction_id = 2u;
    operation.source_session_id = 2u;
    FmsCmdResult result = {0};
    fms_mission_commit(&engine, &input, &operation, &result);
    assert(result.ack_state == COMMAND_ACK_REJECTED && result.reason_code == 15u);
    operation.source_session_id = candidate.source_session_id;
    fms_mission_commit(&engine, &input, &operation, &result);
    assert(result.ack_state == COMMAND_ACK_COMPLETED);

    operation.header.source_id = candidate.header.source_id = SOURCE_COMPANION;
    fms_mission_commit(&engine, &input, &operation, &result);
    assert(result.ack_state == COMMAND_ACK_COMPLETED);

    operation.header.source_id = SOURCE_GCS;
    operation.payload.valid_mask = PRODUCT_OPERATION_VALID_MISSION_ID | PRODUCT_OPERATION_VALID_MISSION_EPOCH;
    operation.payload.mission_epoch = engine.mission.mission_epoch;
    engine.flight.arm_state = ARM_STATE_ARMED;
    fms_mission_clear(&engine, &input, &operation, &result);
    assert(result.ack_state == COMMAND_ACK_REJECTED && result.reason_code == 11u);
    engine.flight.arm_state = ARM_STATE_DISARMED;
    fms_mission_clear(&engine, &input, &operation, &result);
    assert(result.ack_state == COMMAND_ACK_COMPLETED && engine.mission.state == MISSION_STATE_IDLE);
    puts("M4 binds ground uploads to the staging session, accepts local missions, and rejects armed ground clear: PASS");
}

int main(int argc, char **argv)
{
    assert(argc == 1 || argc == 2);
    const bool onboard = argc == 2 && strcmp(argv[1], "--onboard") == 0;
    const bool recovery = argc == 2 && strcmp(argv[1], "--position-hold-loss") == 0;
    const bool timeout = argc == 2 && strcmp(argv[1], "--position-hold-timeout") == 0;
    const bool obstacle_actuator = argc == 2 && strcmp(argv[1], "--position-hold-actuator-fault") == 0;
    const bool fenced = argc == 2 && strcmp(argv[1], "--position-hold-fence-loss") == 0;
    const bool safety_inputs = argc == 2 && strcmp(argv[1], "--native-safety-inputs") == 0;
    const bool combined = argc == 2 && strncmp(argv[1], "--combined-", 11u) == 0;
    assert(argc == 1 || onboard || recovery || timeout || obstacle_actuator || fenced || safety_inputs || combined);
    const uint16_t observation_source = onboard ? SOURCE_PLATFORM : SOURCE_COMPANION;
    ProductFmsConfig fms_config;
    ProductGuidanceConfig guidance_config;
    ProductControllerConfig control_config;
    MissionStatus status;
    uint32_t mpc_revision = 0u;
    fms_model_default_config(&fms_config);
    fms_config.payload.output_policy_id = 2u;
    fms_config.payload.nav_enter_dwell_us = 0u;
    fms_config.payload.geofence_required = 0u;
    assert(fms_engine_init(&fms, &fms_config) == STATUS_OK);
    guidance_default_config(&guidance_config);
    assert(guidance_config.payload.obstacle_source_mode == PRODUCT_OBSTACLE_SOURCE_SIMULATION);
    if (onboard)
        guidance_config.payload.obstacle_source_mode = PRODUCT_OBSTACLE_SOURCE_ONBOARD;
    guidance_config.payload.vehicle_radius_m = 0.10f;
    guidance_config.payload.clearance_margin_m = 0.02f;
    assert(guidance_init(&guidance_config) == STATUS_OK);
    control_sim_config(&control_config);
    assert(controller_init(&control_config) == STATUS_OK);
    init_software_actuator();
    assert(runtime_data_init(now_us) == RT_EOK);

    publish_simulated_sensors();
    flight_m5_test_mission_step();
    fms.home.valid = 1u;
    fms.home.snap = (ProductHomeTargetSnapshot){
        .validity = PRODUCT_HOME_VALID, .frame_id = FRAME_LOCAL_NED, .origin_id = 1u, .state_epoch = 1u,
        .home_expires_at_us = now_us + 10000000u, .position_ned_m = {0.25f, 0.25f, 0.25f}
    };
    test_autonomous_fence_entry();
    if (argc == 1)
        test_ground_mission_upload_gate();
    if (recovery || timeout || obstacle_actuator || fenced || safety_inputs || combined) {
        if (combined)
            test_combined_faults(argv[1], observation_source);
        else if (safety_inputs)
            test_native_safety_inputs(observation_source);
        else
            test_position_hold_recovery(observation_source, timeout, obstacle_actuator, fenced);
        assert(actuator_stop() == STATUS_OK);
        assert(runtime_data_deinit() == STATUS_OK);
        return 0;
    }
    MissionUploadCandidate candidate = {
        .header = stamp(MSG_MISSION_UPLOAD_CANDIDATE, SOURCE_COMPANION, 100000u),
        .source_session_id = 1u, .transaction_id = 1u, .mission_hash = 1u,
        .origin_id = 1u, .state_epoch = 1u,
        .mission = {.mission_id = 1u, .mission_revision = 1u, .waypoint_count = 1u}
    };
    candidate.mission.waypoints[0] = (ProductMissionWaypoint){
        .waypoint_id = 1u, .acceptance_radius_m = 0.15f, .speed_limit_mps = 1.0f,
        .position_ned_m = {0.75f, 0.25f, -0.75f}
    };
    OperationRequest commit = request(1u, PRODUCT_CMD_MISSION_COMMIT);
    commit.payload.valid_mask = PRODUCT_OPERATION_VALID_MISSION_ID |
                                PRODUCT_OPERATION_VALID_MISSION_TRANSACTION;
    commit.payload.mission_id = 1u;
    commit.payload.mission_transaction_id = 1u;
    assert(runtime_submit_operation_request(&commit) == STATUS_INVALID_ARGUMENT);
    const uint64_t expires = candidate.header.valid_until_us;
    candidate.header.valid_until_us = now_us;
    assert(runtime_submit_mission(&candidate, &commit) == STATUS_STALE_DATA);
    candidate.header.valid_until_us = expires;

    for (unsigned i = 0u; i < PRODUCT_MAX_PENDING_OPERATION_REQUESTS; ++i) {
        OperationRequest filler = request(10u + i, PRODUCT_CMD_MISSION_CLEAR);
        assert(runtime_submit_operation_request(&filler) == STATUS_OK);
    }
    assert(runtime_submit_mission(&candidate, &commit) == STATUS_BUFFER_FULL);
    assert(runtime_data_lock(RT_WAITING_FOREVER));
    assert(runtime_data_claim_mission() == NULL);
    OperationRequest queued[PRODUCT_MAX_PENDING_OPERATION_REQUESTS];
    assert(runtime_data_take_requests(queued) == PRODUCT_MAX_PENDING_OPERATION_REQUESTS);
    runtime_data_unlock();

    assert(runtime_submit_mission(&candidate, &commit) == STATUS_OK);
    assert(runtime_submit_mission(&candidate, &commit) == STATUS_BUFFER_FULL);
    flight_m5_test_mission_step();
    assert(runtime_get_mission_status(&status) == STATUS_OK);
    assert(status.mission_state == MISSION_STATE_LOADED && status.mission_epoch != 0u);

    /* Start from a simulated airborne vehicle; arming and motor output are
     * outside this replay. M4 still handles the actual MISSION_START. */
    fms.flight.arm_state = ARM_STATE_ARMED;
    fms.flight.flight_mode = FLIGHT_MODE_POS_HOLD;
    fms.flight.arming_start_us = now_us;
    now_us += 20000u;
    publish_simulated_sensors();
    OperationRequest start = request(2u, PRODUCT_CMD_MISSION_START);
    start.payload.valid_mask = PRODUCT_OPERATION_VALID_MISSION_ID |
                               PRODUCT_OPERATION_VALID_MISSION_EPOCH;
    start.payload.mission_id = 1u;
    start.payload.mission_epoch = status.mission_epoch;
    assert(runtime_submit_operation_request(&start) == STATUS_OK);
    submit_clearance(observation_source);
    flight_m5_test_mission_step();
    assert(runtime_get_mission_status(&status) == STATUS_OK);
    assert(status.mission_state == MISSION_STATE_RUNNING);
    const ControlPlan *plan = &runtime_data.control_plan;
    assert(plan->guidance_status.guidance_state == GUIDANCE_STATE_READY);
    assert(plan->reference.point_count == PRODUCT_PREVIEW_COUNT);
    const uint32_t reference_epoch = plan->reference.reference_epoch;

    now_us += 20000u;
    publish_simulated_sensors();
    submit_clearance(observation_source);
    flight_m5_test_mission_step();
    assert(plan->guidance_status.guidance_state == GUIDANCE_STATE_ACTIVE);
    assert(plan->permit.reference_epoch == reference_epoch &&
           plan->permit.permit_flags == PERMIT_SCOPE_CONTROL_ACTIVE);
    flight_m5_test_mpc_step(&mpc_revision);
    assert(runtime_stats.mpc_solved == 1u && runtime_data.nmpc_feedback.status == STATUS_OK);
    assert(runtime_data.nmpc_feedback.reference_epoch == reference_epoch);

    const ControlBundle bundle = {.plan = *plan, .nav = runtime_data.nav,
        .actuator = runtime_data.actuator, .actuator_cap = runtime_data.actuator_cap};
    ControllerInput control_input;
    ControllerOutput control_output;
    ActuatorStatus actuator_status;
    ActuatorCommitReceipt receipt;
    runtime_data_controller_input(&bundle, NULL, &control_input, now_us);
    assert(controller_update(&control_input, &control_output) == STATUS_OK);
    assert(actuator_apply(&control_output.actuator_demand, &bundle.plan.permit,
                          &actuator_status) == STATUS_OK);
    assert(actuator_guard_frame_boundary(now_us) == STATUS_OK);
    assert(software_commits == 1u);
    assert(actuator_get_commit_receipt(&receipt) == STATUS_OK);
    assert(receipt.applied_control_sequence == control_output.actuator_demand.control_sequence);

    /* Continue scheduling both owners with fresh navigation but stop the
     * observation producer. The old reference must stop reaching the solver. */
    bool rejected = false;
    for (unsigned cycle = 0u; cycle < 12u && !rejected; ++cycle) {
        now_us += 20000u;
        publish_simulated_sensors();
        flight_m5_test_mission_step();
        rejected = plan->guidance_status.guidance_state == GUIDANCE_STATE_REJECTED;
        if (rejected) {
            assert(plan->reference.point_count == 0u);
            const uint32_t solved = runtime_stats.mpc_solved;
            flight_m5_test_mpc_step(&mpc_revision);
            assert(runtime_stats.mpc_solved == solved);
        } else {
            flight_m5_test_mpc_step(&mpc_revision);
        }
    }
    assert(rejected);
    now_us += 20000u;
    publish_simulated_sensors();
    flight_m5_test_mission_step();
    assert(plan->permit.permit_flags != PERMIT_SCOPE_CONTROL_ACTIVE ||
           plan->permit.reference_epoch != reference_epoch);
    assert(software_commits == 1u);
    assert(actuator_stop() == STATUS_OK);
    assert(runtime_data_deinit() == STATUS_OK);
    printf("M5 software pipeline (%s): mission, NMPC, M7 commit and stale-feed rejection PASS\n",
           onboard ? "onboard source" : "simulation source");
}
