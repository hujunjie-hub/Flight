#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "runtime_internal.h"
#include "output_guard/actuator_guard.h"
#include "control_interface.h"
#include "guidance_update/guidance.h"
#include "flight_state_machine/fms_internal.h"
#include "fms_contract/fms_model.h"
#ifdef FLIGHT_POWER_TASK_TEST
#include <rtdevice.h>
#include "task_config.h"
#include "pmu/ina228.h"
#include "pmu/pmu.h"
#endif
#ifndef FLIGHT_M5_HOST_PLANNER
#include "sil_quad_plant.h"
#endif

void flight_m5_test_mission_step(void);
void flight_m5_test_mpc_step(uint32_t *revision);
void flight_sil_actuator_step(void);
void flight_sil_mission_step(rt_tick_t next_release, bool periodic);

static uint64_t now_us = 3000000u;
static FmsEngine fms;
static uint32_t sequence;
static bool lose_rc;
static bool reject_revocation_once;
static bool fail_next_guard_clock;
#ifdef FLIGHT_POWER_TASK_TEST
enum {
    POWER_NORMAL_SAMPLES = 3u,
    POWER_TEST_OUTAGE = 6u,
    POWER_TEST_LOW_AFTER_OUTAGE = 7u,
    POWER_TEST_SAMPLES = 11u
};
static bool power_test_driving;
static unsigned power_test_sample;
#endif
enum { SIL_STAGE_ID = 101, SIL_START_ID, SIL_RETURN_ID, SIL_DISARM_ID };
static bool sil_completed[SIL_DISARM_ID - SIL_STAGE_ID + 1u];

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

int runtime_running(void)
{
#ifdef FLIGHT_POWER_TASK_TEST
    return !power_test_driving || power_test_sample < POWER_TEST_SAMPLES;
#else
    return 1;
#endif
}
Status clock_now_us(uint64_t *out) { *out = now_us; return STATUS_OK; }
Status clock_read(ClockInstant *out)
{
    if (fail_next_guard_clock) {
        fail_next_guard_clock = false;
        return STATUS_NOT_READY;
    }
    *out = (ClockInstant){.boot_id = 1u, .time_epoch = 1u, .monotonic_us = now_us};
    return STATUS_OK;
}
Status clock_read_fast(ClockInstant *out) { return clock_read(out); }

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
rt_err_t rt_sem_take(struct rt_semaphore *sem, rt_int32_t wait)
{
    (void)wait;
    if (sem->count == 0u)
        return -RT_EBUSY;
    --sem->count;
    return RT_EOK;
}
rt_base_t rt_hw_interrupt_disable(void) { return 0; }
void rt_hw_interrupt_enable(rt_base_t level) { assert(level == 0); }
rt_tick_t rt_tick_get(void) { return (rt_tick_t)(now_us / 1000u); }
rt_err_t rt_thread_delay_until(rt_tick_t *deadline, rt_tick_t period)
{
    *deadline += period;
    return RT_EOK;
}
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
    const Status status = fms_engine_update(&fms, &simulated, output);
    for (unsigned i = 0u; i < output->command_result_count; ++i) {
        const CommandAck *ack = &output->command_results[i];
        if (ack->request_id >= SIL_STAGE_ID && ack->request_id <= SIL_DISARM_ID &&
            ack->ack_state == COMMAND_ACK_COMPLETED) {
            sil_completed[ack->request_id - SIL_STAGE_ID] = true;
        }
    }
    if (reject_revocation_once && output->actuation_permit.permit_flags == PERMIT_FLAG_REVOKED) {
        reject_revocation_once = false;
        fail_next_guard_clock = true;
    }
    return status;
}

void fms_confirm_revocation(const ActuationPermit *accepted)
{
    fms_permit_confirm_revocation(&fms, accepted);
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
static float motor_target[4];
static uint64_t motor_frame_us;
bool runtime_bench_inhibit_active(void) { return false; }
int task_manager_unexpected_exit(void) { return 0; }
void runtime_request_stop(void) { assert(0 && "unexpected runtime shutdown"); }
void runtime_record_shutdown_fault(unsigned reason, uint64_t now)
{
    (void)reason;
    (void)now;
    assert(0 && "unexpected runtime fault");
}
Status actuator_device_inhibit_checked(void) { return STATUS_OK; }

static Status software_commit(const uint16_t codes[4], uint64_t *applied_us)
{
    for (unsigned i = 0u; i < 4u; ++i) {
        assert(codes[i] == ACTUATOR_DSHOT_STOP ||
               (codes[i] >= ACTUATOR_DSHOT_MIN_THROTTLE && codes[i] <= ACTUATOR_DSHOT_MAX_THROTTLE));
        motor_target[i] = codes[i] == ACTUATOR_DSHOT_STOP ? 0.0f :
            (float)(codes[i] - 48u) * 8.0f / (2047u - 48u);
    }
    *applied_us = now_us;
    motor_frame_us = now_us;
    ++software_commits;
    return STATUS_OK;
}

static void software_inhibit(void) {} /* Inhibit stops frames. The plant models its own ESC timeout. */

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

#ifdef FLIGHT_M5_HOST_PLANNER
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

#ifdef FLIGHT_POWER_TASK_TEST
static struct rt_device power_test_device;

rt_device_t rt_device_find(const char *name)
{
    assert(power_test_driving && strcmp(name, CURRENT_MONITOR_DEVICE_NAME) == 0);
    return &power_test_device;
}

rt_err_t rt_device_open(rt_device_t device, int flags)
{
    assert(device == &power_test_device && flags == RT_DEVICE_OFLAG_RDWR && device->ref_count == 0u);
    device->ref_count = 1u;
    return RT_EOK;
}

rt_err_t rt_device_close(rt_device_t device)
{
    assert(device == &power_test_device && device->ref_count == 1u);
    device->ref_count = 0u;
    return RT_EOK;
}

rt_err_t rt_device_control(rt_device_t device, int command, void *argument)
{
    struct current_monitor_request *request = argument;
    assert(device == &power_test_device && device->ref_count == 1u);
    assert(request->address == FLIGHT_INA228_ADDRESS);
    if (command == CURRENT_MONITOR_CTRL_WRITE_REGISTER) {
        assert(request->length == 2u);
        const unsigned value = request->data[0] * 256u + request->data[1];
        assert((request->reg == INA228_CONFIG && value == INA228_CONFIG_WIDE) ||
               (request->reg == INA228_ADC_CONFIG && value == INA228_SINGLE_SHOT));
        return RT_EOK;
    }
    assert(command == CURRENT_MONITOR_CTRL_READ_REGISTERS);
    switch (request->reg) {
    case INA228_VBUS: {
        assert(request->length == 3u);
        if (power_test_sample == POWER_TEST_OUTAGE)
            return -RT_EIO;
        uint32_t mv = FLIGHT_BATTERY_ARM_MV + 500u;
        if (power_test_sample >= POWER_NORMAL_SAMPLES && power_test_sample < POWER_TEST_OUTAGE)
            mv = FLIGHT_BATTERY_CRITICAL_MV - 100u;
        else if (power_test_sample == POWER_TEST_LOW_AFTER_OUTAGE)
            mv = FLIGHT_BATTERY_LOW_MV;
        const uint32_t wire = ((mv * 128u + 12u) / 25u) << 4;
        request->data[0] = (uint8_t)(wire >> 16);
        request->data[1] = (uint8_t)(wire >> 8);
        request->data[2] = (uint8_t)wire;
        break;
    }
    case INA228_VSHUNT:
        assert(request->length == 3u);
        memset(request->data, 0, 3u);
        break;
    default: {
        assert(request->length == 2u);
        uint16_t value;
        switch (request->reg) {
        case INA228_MANUFACTURER: value = 0x5449u; break;
        case INA228_DEVICE: value = 0x2281u; break;
        case INA228_CONFIG: value = INA228_CONFIG_WIDE; break;
        case INA228_DIAG: value = 3u; break;
        default: assert(0 && "unexpected INA228 register"); return RT_EINVAL;
        }
        request->data[0] = (uint8_t)(value >> 8);
        request->data[1] = (uint8_t)value;
        break;
    }
    }
    return RT_EOK;
}

rt_err_t rt_thread_mdelay(rt_int32_t ms)
{
    assert(power_test_driving && (ms == 2 || ms == 50));
    if (ms == 2) {
        now_us += 2000u;
        return RT_EOK;
    }
    uint16_t reported_mv = UINT16_MAX;
    int16_t reported_ca = -1;
    uint8_t reported_energy = ENERGY_UNKNOWN;
    runtime_power_telemetry(&reported_mv, &reported_ca, &reported_energy);
    if (power_test_sample == POWER_TEST_OUTAGE) {
        assert(reported_mv == UINT16_MAX && reported_ca == -1 && reported_energy == ENERGY_UNKNOWN);
    } else if (power_test_sample >= POWER_TEST_LOW_AFTER_OUTAGE) {
        const uint8_t expected = power_test_sample + 1u == POWER_TEST_SAMPLES ?
            ENERGY_NORMAL : ENERGY_CRITICAL;
        assert(reported_mv != UINT16_MAX && reported_ca == 0 && reported_energy == expected);
        assert(runtime_data.fms_energy.energy_state == expected);
    }
    for (unsigned step = 0; step < 3u; ++step) {
        now_us += step == 0u ? 10000u : 20000u;
        publish_simulated_sensors();
        submit_clearance(SOURCE_COMPANION);
        flight_m5_test_mission_step();
    }
    if (++power_test_sample == POWER_NORMAL_SAMPLES) {
        assert(fms.flight.energy_monitor_active);
        assert(runtime_data.fms_energy.energy_state == ENERGY_NORMAL);
        assert(fms.flight.flight_mode == FLIGHT_MODE_POS_HOLD);
    } else if (power_test_sample == POWER_NORMAL_SAMPLES + 2u) {
        assert(!fms.flight.critical_energy_latched);
    }
    return RT_EOK;
}

static void test_ina228_task_to_fms(void)
{
    fms.flight.arm_state = ARM_STATE_ARMED;
    fms.flight.flight_mode = FLIGHT_MODE_POS_HOLD;
    fms.flight.arming_start_us = now_us;
    fms.land.state = LANDED_STATE_IN_AIR;
    publish_simulated_sensors();
    submit_clearance(SOURCE_COMPANION);
    flight_m5_test_mission_step();
    power_test_driving = true;
    task_power.entry(NULL);
    power_test_driving = false;
    assert(power_test_device.ref_count == 0u && power_test_sample == POWER_TEST_SAMPLES);
    assert(runtime_data.fms_energy.energy_state == ENERGY_NORMAL);
    assert(fms.flight.critical_energy_latched && fms.flight.flight_mode == FLIGHT_MODE_AUTO_LAND);
    puts("INA228 task: critical LAND, read fault, re-open, and conservative voltage recovery PASS");
}
#endif

static void test_combined_faults(const char *scenario, uint16_t observation_source)
{
    const bool staged = strcmp(scenario, "--combined-staged-actuator") == 0;
    const bool hard_actuator = staged || strcmp(scenario, "--combined-actuator") == 0;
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
    if (hard_actuator && !staged)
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

    if (staged) {
        assert(fms.flight.critical_energy_latched);
        assert(fms.flight.failsafe_level == FAILSAFE_ACTION_REQUIRED);
        assert(fms.flight.flight_mode == FLIGHT_MODE_AUTO_LAND);
        assert(actuator_apply(&control.actuator_demand, &old_permit, &actuator) != STATUS_OK);
        for (unsigned tick = 0; tick < 2u; ++tick) {
            now_us += 20000u;
            lose_rc = tick != 0u;
            publish_simulated_sensors();
            publish_voltage_energy(ENERGY_NORMAL, 120000u);
            submit_clearance(observation_source);
            flight_m5_test_mission_step();
            assert(fms.flight.critical_energy_latched);
            assert(fms.flight.flight_mode == FLIGHT_MODE_AUTO_LAND);
            assert(actuator_apply(&control.actuator_demand, &old_permit, &actuator) != STATUS_OK);
        }
        now_us += 20000u;
        publish_simulated_sensors();
        runtime_data.actuator.fault_mask = 1u;
        submit_clearance(observation_source);
        flight_m5_test_mission_step();
    }

    assert(fms.flight.failsafe_level == (hard_actuator ? FAILSAFE_TERMINAL : FAILSAFE_ACTION_REQUIRED));
    assert(fms.flight.terminal_latched == hard_actuator);
    const uint32_t evidence = runtime_data.fms_failsafe_evidence;
    assert(evidence & FMS_EVIDENCE_RC_LOST);
    if (stale_power)
        assert(evidence & FMS_EVIDENCE_ENERGY_STALE);
    if (low_power)
        assert(evidence & FMS_EVIDENCE_ENERGY_LOW);
    if (navigation_loss)
        assert(evidence & FMS_EVIDENCE_NAV_MODE);
    if (!hard_actuator)
        assert(fms.flight.flight_mode == (healthy_return ? FLIGHT_MODE_AUTO_RETURN : FLIGHT_MODE_AUTO_LAND));
    assert(actuator_apply(&control.actuator_demand, &old_permit, &actuator) != STATUS_OK);
    assert(software_commits == 1u);

    if (hard_actuator) {
        const uint32_t cause = FMS_EVIDENCE_ACTUATOR | FMS_EVIDENCE_ENERGY_CRITICAL |
                               FMS_EVIDENCE_FAULT_SUMMARY;
        assert((evidence & cause) == cause);
        assert(runtime_data.fault_summary.highest_severity_fault_id == RUNTIME_FAULT_ACTUATOR_REPORTED);
        assert(runtime_data.fault_summary.active_fault_count >= (staged ? 1u : 2u));
        assert(runtime_data.control_plan.permit.permit_flags == PERMIT_FLAG_REVOKED);
        now_us += 20000u;
        lose_rc = false;
        runtime_data.actuator.fault_mask = 0u;
        publish_simulated_sensors();
        publish_voltage_energy(ENERGY_NORMAL, 120000u);
        submit_clearance(observation_source);
        flight_m5_test_mission_step();
        assert(fms.flight.terminal_latched && fms.flight.critical_energy_latched);
        assert(runtime_data.fms_failsafe_evidence == evidence);
        assert(!fms.permit.active);
        assert(runtime_data.control_plan.permit.permit_flags != PERMIT_SCOPE_CONTROL_ACTIVE);
        assert(software_commits == 1u);
    }
    printf("Combined fault case %s: failsafe selection and previous M7 permit rejection PASS\n", scenario);
}

static void test_first_reference_deadline(void)
{
    FmsEngine engine = fms;
    engine.flight.arm_state = ARM_STATE_ARMED;
    engine.flight.flight_mode = FLIGHT_MODE_POS_HOLD;
    engine.flight.arming_start_us = now_us;
    engine.land.state = LANDED_STATE_LANDED;
    engine.land.stable_ms = engine.config.payload.landed_dwell_us / 1000u;
    FmsInputs in = {.now_us = now_us + engine.config.payload.first_reference_timeout_us,
                    .nav = &runtime_data.nav, .nav_ok = 1u};
    engine.clock.now_us = in.now_us;
    fms_permit_tick(&engine, &in);
    assert(engine.permit.active && engine.permit.scope == PERMIT_SCOPE_IDLE_ONLY);
    assert(engine.flight.failsafe_evidence == 0u);

    FmsEngine airborne = engine;
    airborne.land.state = LANDED_STATE_IN_AIR;
    ++in.now_us;
    engine.clock.now_us = airborne.clock.now_us = in.now_us;
    ControlCapability control = runtime_data.control_cap;
    control.controllable_dof_mask = 0u;
    in.control = &control;
    in.control_ok = 1u;
    in.act_status = &runtime_data.actuator;
    in.act_cap = &runtime_data.actuator_cap;
    in.act_ok = 1u;
    in.cap = &runtime_data.nav_cap;
    in.cap_ok = 1u;
    in.rc_seen = in.rc_fresh = 1u;
    in.rc_state = LINK_STATE_HEALTHY;
    FmsEngine failed = engine;
    fms_failsafe_update(&engine, &in);
    assert(!engine.flight.terminal_latched);
    fms_permit_tick(&engine, &in);
    fms_permit_tick(&airborne, &in);
    assert(engine.flight.arm_state == ARM_STATE_DISARMED && engine.permit.revoked_pending);
    assert(airborne.flight.arm_state == ARM_STATE_ARMED && airborne.permit.revoked_pending);
    assert(airborne.flight.failsafe_level == FAILSAFE_ACTION_REQUIRED);
    assert(engine.flight.failsafe_evidence & FMS_EVIDENCE_FIRST_REFERENCE_TIMEOUT);
    assert(airborne.flight.failsafe_evidence & FMS_EVIDENCE_FIRST_REFERENCE_TIMEOUT);
    control.health_state = MODULE_HEALTH_FAILED;
    fms_failsafe_update(&failed, &in);
    assert(failed.flight.terminal_latched && failed.permit.revoked_pending);
    assert(failed.flight.failsafe_evidence & FMS_EVIDENCE_CONTROL);
    puts("First-reference deadline: ground disarm, airborne revoke and diagnostics PASS");
}

static void test_revocation_retry(uint16_t observation_source)
{
    fms.flight.arm_state = ARM_STATE_ARMED;
    fms.flight.flight_mode = FLIGHT_MODE_POS_HOLD;
    fms.flight.arming_start_us = now_us;
    fms.land.state = LANDED_STATE_IN_AIR;
    for (unsigned tick = 0; tick < 2u; ++tick) {
        now_us += 20000u;
        publish_simulated_sensors();
        submit_clearance(observation_source);
        flight_m5_test_mission_step();
    }
    const ActuationPermit old = runtime_data.control_plan.permit;
    ControllerOutput control;
    ActuatorStatus actuator;
    step_m6_from_plan(&runtime_data.control_plan, &control, STATUS_OK);
    assert(actuator_apply(&control.actuator_demand, &old, &actuator) == STATUS_OK);
    assert(actuator_guard_frame_boundary(now_us) == STATUS_OK);

    FmsEngine regressed = fms;
    const FmsInputView backward = {.evaluation_time_us = now_us - 1u,
                                   .navigation = &runtime_data.nav};
    FmsOutputView rejected;
    assert(fms_engine_update(&regressed, &backward, &rejected) == STATUS_STALE_DATA);
    assert(regressed.permit.revoked_pending);
    assert(rejected.actuation_permit.permit_flags == PERMIT_FLAG_REVOKED);

    now_us += 2500u;
    publish_simulated_sensors();
    runtime_data.nav.header.boot_id++;
    reject_revocation_once = true;
    flight_m5_test_mission_step();
    assert(runtime_stats.planning_status == STATUS_STALE_DATA);
    assert(!reject_revocation_once && fms.permit.revoked_pending);
    assert(now_us < old.permit_expires_at_us);
    assert(actuator_update_permit(&old, now_us) == STATUS_NOT_PERMITTED);
    assert(actuator_guard_frame_boundary(now_us) != STATUS_OK && software_commits == 1u);
    const uint32_t revocation_epoch = fms.permit.epoch;

    now_us += 2500u;
    publish_simulated_sensors();
    runtime_data.nav.header.boot_id++;
    flight_m5_test_mission_step();
    assert(runtime_stats.planning_status == STATUS_STALE_DATA);
    assert(!fms.permit.revoked_pending && fms.permit.epoch == revocation_epoch);
    assert(actuator_update_permit(&old, now_us) == STATUS_STALE_DATA);
    assert(software_commits == 1u);
    puts("M4/M7 revocation: discontinuity, lost initial delivery, retry and old generation rejection PASS");
}

#else
static void sil_load_mission(void)
{
    MissionUploadCandidate mission = {
        .header = stamp(MSG_MISSION_UPLOAD_CANDIDATE, SOURCE_COMPANION, 100000u),
        .source_session_id = 1u, .transaction_id = 1u, .mission_hash = 1u,
        .origin_id = 1u, .state_epoch = 1u,
        .mission = {.mission_id = 1u, .mission_revision = 1u, .mission_hash = 1u, .waypoint_count = 2u}
    };
    for (unsigned i = 0u; i < 2u; ++i) {
        mission.mission.waypoints[i] = (ProductMissionWaypoint){
            .waypoint_id = i + 1u, .position_ned_m = {0.60f + 0.35f * i, 0.25f, -0.75f},
            .acceptance_radius_m = 0.18f, .speed_limit_mps = 0.65f
        };
    }
    OperationRequest commit = request(SIL_STAGE_ID, PRODUCT_CMD_MISSION_COMMIT);
    commit.payload.valid_mask = PRODUCT_OPERATION_VALID_MISSION_ID | PRODUCT_OPERATION_VALID_MISSION_TRANSACTION;
    commit.payload.mission_id = commit.payload.mission_transaction_id = 1u;
    assert(runtime_submit_mission(&mission, &commit) == STATUS_OK);
    flight_m5_test_mission_step();
    assert(fms.mission.state == MISSION_STATE_LOADED);
}

static void test_closed_loop(const char *scenario, const ProductControllerConfigPayload *config)
{
    const bool run_mission = strcmp(scenario, "--sil-mission") == 0;
    const bool direct_return = strcmp(scenario, "--sil-return") == 0;
    const bool inject_fault = strcmp(scenario, "--sil-fault") == 0;
    assert(run_mission || direct_return || inject_fault || strcmp(scenario, "--sil-land") == 0);
    SilQuadPlant plant = {.position = {direct_return ? 0.9f : 0.25f, 0.25f, -0.75f},
                          .attitude = {1.0f}};
    for (unsigned motor = 0; motor < 4u; ++motor)
        motor_target[motor] = plant.thrust[motor] = config->mass_kg * 9.80665f / 4.0f;
    motor_frame_us = now_us;
    if (run_mission)
        sil_load_mission();
    fms.home.snap.home_id = 1u;
    fms.home.snap.position_ned_m[2] = 0.0f;
    fms.home.snap.home_expires_at_us = now_us + 70000000u;
    fms.flight.arm_state = ARM_STATE_ARMED;
    fms.flight.flight_mode = FLIGHT_MODE_POS_HOLD;
    fms.flight.arming_start_us = now_us;
    fms.land.state = LANDED_STATE_IN_AIR;

    bool stop_requested = false, return_requested = false;
    bool saw_return = false, saw_land = false, saw_mission = false;
    bool visited_second = false, saw_combined_protection = false;
    uint32_t revision = 0u;
    const unsigned limit = run_mission ? 56000u : 32000u;
    for (unsigned tick = 1u; tick <= limit; ++tick) {
        now_us += 1000u;
        const ActuatorStatus actuator = runtime_data.actuator;
        const ActuatorCapability actuator_cap = runtime_data.actuator_cap;
        const ControlCapability control_cap = runtime_data.control_cap;
        publish_simulated_sensors();
        if (tick > 1u) {
            runtime_data.actuator = actuator;
            runtime_data.actuator_cap = actuator_cap;
            runtime_data.control_cap = control_cap;
        }
        NavStateCore *nav = &runtime_data.nav.core;
        memcpy(nav->position_ned_m, plant.position, sizeof(plant.position));
        memcpy(nav->velocity_ned_mps, plant.velocity, sizeof(plant.velocity));
        memcpy(nav->acceleration_ned_mps2, plant.acceleration, sizeof(plant.acceleration));
        memcpy(nav->q_nb_wxyz, plant.attitude, sizeof(plant.attitude));
        memcpy(nav->body_rate_frd_radps, plant.rate, sizeof(plant.rate));

        const bool periodic = tick % 20u == 0u;
        if (periodic || runtime_data.plan_event.count != 0u) {
            if (tick == 400u) {
                if (inject_fault) {
                    lose_rc = true;
                } else {
                    OperationRequest start = request(SIL_START_ID, run_mission ? PRODUCT_CMD_MISSION_START :
                                                         direct_return ? PRODUCT_CMD_RETURN : PRODUCT_CMD_LAND);
                    if (run_mission) {
                        start.payload.valid_mask = PRODUCT_OPERATION_VALID_MISSION_ID |
                                                   PRODUCT_OPERATION_VALID_MISSION_EPOCH;
                        start.payload.mission_id = 1u;
                        start.payload.mission_epoch = fms.mission.mission_epoch;
                    }
                    assert(runtime_submit_operation_request(&start) == STATUS_OK);
                }
            }
            if (run_mission && !return_requested && fms.mission.state == MISSION_STATE_COMPLETED) {
                OperationRequest back = request(SIL_RETURN_ID, PRODUCT_CMD_RETURN);
                assert(runtime_submit_operation_request(&back) == STATUS_OK);
                return_requested = true;
            }
            if (!stop_requested && fms.land.state == LANDED_STATE_LANDED &&
                fms.land.stable_ms >= fms.config.payload.landed_dwell_us / 1000u) {
                OperationRequest stop = request(SIL_DISARM_ID, PRODUCT_CMD_DISARM);
                assert(runtime_submit_operation_request(&stop) == STATUS_OK);
                stop_requested = true;
            }
            publish_voltage_energy(inject_fault && tick == 400u ? ENERGY_CRITICAL : ENERGY_NORMAL, 100000u);
            const ProductFmsInputExtension contact = {
                .header = stamp(MSG_PRODUCT_FMS_INPUT_EXTENSION, SOURCE_PLATFORM, 50000u),
                .valid_mask = PRODUCT_FMS_EXT_GROUND_CONTACT,
                .ground_contact_state = plant.contact ? GROUND_CONTACT_CONTACT : GROUND_CONTACT_NO_CONTACT
            };
            assert(runtime_submit_fms_safety_observation(&contact) == STATUS_OK);
            runtime_data.plan_event.count = 0u;
            const rt_tick_t next_release = rt_tick_get() + (20u - tick % 20u);
            flight_sil_mission_step(next_release, periodic);
            flight_m5_test_mpc_step(&revision);
            saw_return |= fms.flight.flight_mode == FLIGHT_MODE_AUTO_RETURN;
            saw_land |= fms.flight.flight_mode == FLIGHT_MODE_AUTO_LAND;
            saw_mission |= fms.mission.state == MISSION_STATE_RUNNING;
            visited_second |= saw_mission && fms.mission.current_index == 1u;
            const uint32_t fault_mask = FMS_EVIDENCE_RC_LOST | FMS_EVIDENCE_ENERGY_CRITICAL;
            saw_combined_protection |= (fms.flight.failsafe_evidence & fault_mask) == fault_mask &&
                                       fms.flight.flight_mode == FLIGHT_MODE_AUTO_LAND;
            if (fms.flight.terminal_latched)
                fprintf(stderr, "SIL %s terminal at %.3f s, evidence=0x%08x guidance=%u/%u permit=%u commits=%u\n",
                        scenario, tick * 0.001, (unsigned)fms.flight.failsafe_evidence,
                        runtime_data.control_plan.guidance_status.guidance_state,
                        runtime_data.control_plan.guidance_status.reason_code,
                        runtime_data.control_plan.permit.permit_flags, software_commits);
            assert(!fms.flight.terminal_latched);
        }
        const ControlBundle bundle = {.plan = runtime_data.control_plan, .nav = runtime_data.nav,
            .actuator = runtime_data.actuator, .actuator_cap = runtime_data.actuator_cap};
        ControllerInput input;
        ControllerOutput output;
        runtime_data_controller_input(&bundle, &runtime_data.receipt, &input, now_us);
        if (controller_update(&input, &output) == STATUS_OK) {
            runtime_data.control_cap = output.capability;
            runtime_data.demand = output.actuator_demand;
            runtime_data.have_demand = 1u;
        }
        flight_sil_actuator_step();
        if (runtime_data.receipt.result_code == ACTUATOR_RECEIPT_ZERO_TARGET_APPLIED) {
            assert(stop_requested && plant.contact && runtime_data.fms.arm_state == ARM_STATE_DISARMED);
            assert(saw_land || saw_return);
            assert(!direct_return || saw_return);
            assert(!run_mission || (visited_second && return_requested && saw_return));
            assert(!inject_fault || saw_combined_protection);
            assert(!run_mission || sil_completed[SIL_RETURN_ID - SIL_STAGE_ID]);
            assert(inject_fault || run_mission || sil_completed[SIL_START_ID - SIL_STAGE_ID]);
            assert(sil_completed[SIL_DISARM_ID - SIL_STAGE_ID]);
            assert((runtime_data.receipt.limit_flags & ACTUATOR_GROUND_STOP_OVERRUN_FLAG) == 0u);
            for (unsigned motor = 0u; motor < 4u; ++motor)
                assert(motor_target[motor] == 0.0f);
            printf("Closed-loop SIL %s: zero-target receipt after %.3f s of simulated flight\n",
                   scenario + 6, tick * 0.001);
            return;
        }
        /* This fixture begins airborne at equilibrium. Start integrating
         * once the software has taken over from the initial hover state. */
        if (software_commits != 0u) {
            const float stalled[4] = {0};
            const float *target = now_us - motor_frame_us <= 50000u ? motor_target : stalled;
            sil_quad_step(&plant, config, target, 0.001f);
        }
    }
    fprintf(stderr, "SIL %s timeout, mode=%u mission=%u landed=%u pos=(%.2f, %.2f, %.2f) commits=%u\n",
            scenario, fms.flight.flight_mode, fms.mission.state, fms.land.state,
            plant.position[0], plant.position[1], plant.position[2], software_commits);
    assert(0 && "closed-loop SIL reached its time limit");
}
#endif

#ifdef FLIGHT_M5_HOST_PLANNER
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
#endif

int main(int argc, char **argv)
{
#ifdef FLIGHT_M5_HOST_PLANNER
    assert(argc == 1 || argc == 2);
    const bool onboard = argc == 2 && strcmp(argv[1], "--onboard") == 0;
    const bool recovery = argc == 2 && strcmp(argv[1], "--position-hold-loss") == 0;
    const bool timeout = argc == 2 && strcmp(argv[1], "--position-hold-timeout") == 0;
    const bool obstacle_actuator = argc == 2 && strcmp(argv[1], "--position-hold-actuator-fault") == 0;
    const bool fenced = argc == 2 && strcmp(argv[1], "--position-hold-fence-loss") == 0;
    const bool safety_inputs = argc == 2 && strcmp(argv[1], "--native-safety-inputs") == 0;
#ifdef FLIGHT_POWER_TASK_TEST
    const bool power_policy = argc == 2 && strcmp(argv[1], "--ina228-power-policy") == 0;
#else
    const bool power_policy = false;
#endif
    const bool revoke_retry = argc == 2 && strcmp(argv[1], "--revocation-retry") == 0;
    const bool combined = argc == 2 && strncmp(argv[1], "--combined-", 11u) == 0;
    assert(argc == 1 || onboard || recovery || timeout || obstacle_actuator || fenced ||
           safety_inputs || power_policy || combined || revoke_retry);
    const uint16_t observation_source = onboard ? SOURCE_PLATFORM : SOURCE_COMPANION;
    MissionStatus status;
    uint32_t mpc_revision = 0u;
#else
    assert(argc == 2 && strncmp(argv[1], "--sil-", 6u) == 0);
#endif
    ProductFmsConfig fms_config;
    ProductGuidanceConfig guidance_config;
    ProductControllerConfig control_config;
    fms_model_default_config(&fms_config);
    fms_config.payload.output_policy_id = 2u;
    fms_config.payload.nav_enter_dwell_us = 0u;
    fms_config.payload.geofence_required = 0u;
    assert(fms_engine_init(&fms, &fms_config) == STATUS_OK);
    guidance_default_config(&guidance_config);
#ifdef FLIGHT_M5_HOST_PLANNER
    assert(guidance_config.payload.obstacle_source_mode == PRODUCT_OBSTACLE_SOURCE_SIMULATION);
    if (onboard)
        guidance_config.payload.obstacle_source_mode = PRODUCT_OBSTACLE_SOURCE_ONBOARD;
    guidance_config.payload.vehicle_radius_m = 0.10f;
    guidance_config.payload.clearance_margin_m = 0.02f;
#endif
    control_sim_config(&control_config);
    guidance_config.payload.mass_kg = control_config.payload.mass_kg;
    assert(guidance_init(&guidance_config) == STATUS_OK);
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
#ifndef FLIGHT_M5_HOST_PLANNER
    test_closed_loop(argv[1], &control_config.payload);
    assert(actuator_stop() == STATUS_OK);
    assert(runtime_data_deinit() == STATUS_OK);
#else
    test_autonomous_fence_entry();
    if (argc == 1) {
        test_ground_mission_upload_gate();
        test_first_reference_deadline();
    }
    if (recovery || timeout || obstacle_actuator || fenced || safety_inputs || power_policy || combined || revoke_retry) {
        if (combined)
            test_combined_faults(argv[1], observation_source);
        else if (safety_inputs)
            test_native_safety_inputs(observation_source);
#ifdef FLIGHT_POWER_TASK_TEST
        else if (power_policy)
            test_ina228_task_to_fms();
#endif
        else if (revoke_retry)
            test_revocation_retry(observation_source);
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
#endif
}
