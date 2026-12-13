#include "runtime_internal.h"
#include "contract_checks/algorithm_checks.h"
#include "fms_contract/fms_contract.h"
#include <math.h>
#include <string.h>

RuntimeData runtime_data;
RuntimeStats runtime_stats;
#if defined(FLIGHT_M3_COST_PROBE)
/* TEMPORARY bench diagnostic for the M2->M3 hand-off:
 * [0] accepted submissions, [1] lock/header failures, [2] measurement-queue
 * overruns, [3] total submissions, [4..7] lock/header failures per sensor
 * instance 1..4 (IMU, MAG, BARO, GNSS). */
volatile uint32_t runtime_submit_probe[8];
#endif

static uint64_t heartbeats[RUNTIME_OWNER_COUNT];
static uint8_t data_mutex_ready;
static uint8_t data_imu_event_ready;
static uint8_t data_plan_event_ready;
static uint8_t data_mpc_event_ready;
static uint8_t event_queue_ready;
static uint8_t request_queue_ready;
static uint8_t measurement_queue_ready;
static bool data_accepting;
static unsigned data_users;
enum { EVENT_CAPACITY = 32 };
typedef struct {
    SensorMeasurement measurement;
    uint64_t admitted_at_us;
} QueuedMeasurement;
static struct rt_messagequeue event_queue, request_queue, measurement_queue;
rt_align(RT_ALIGN_SIZE) static uint8_t event_pool[RT_MQ_BUF_SIZE(sizeof(RuntimeEvent), EVENT_CAPACITY)];
rt_align(RT_ALIGN_SIZE) static uint8_t request_pool[RT_MQ_BUF_SIZE(sizeof(OperationRequest), PRODUCT_MAX_PENDING_OPERATION_REQUESTS)];
rt_align(RT_ALIGN_SIZE) static uint8_t measurement_pool[RT_MQ_BUF_SIZE(sizeof(QueuedMeasurement), RUNTIME_MEASUREMENT_CAPACITY)];
static uint32_t event_sequence;
static uint32_t event_authority, event_directive, event_permit;
#ifdef FLIGHT_LOGGER_ENABLE
enum { LOG_EVENT_CAPACITY = 16 };
static struct rt_messagequeue log_event_queue;
/* CPU-only queue. rt_mq_init initializes the pool before producers use it. */
static uint8_t log_event_pool[RT_MQ_BUF_SIZE(sizeof(RuntimeEvent), LOG_EVENT_CAPACITY)]
    __attribute__((section(".logger_queue"), aligned(RT_ALIGN_SIZE)));
static bool log_event_queue_ready;
#endif
#ifdef FLIGHT_NOR_LOG_ENABLE
enum { CRITICAL_EVENT_CAPACITY = 16 };
static struct rt_messagequeue critical_queue;
static uint8_t critical_pool[RT_MQ_BUF_SIZE(sizeof(RuntimeEvent), CRITICAL_EVENT_CAPACITY)]
    __attribute__((section(".flash_work"), aligned(RT_ALIGN_SIZE)));
static bool critical_queue_ready;
#endif

/* Owners drain their queues on each wake, so one pending notification is enough. */
static int init_wakeup(struct rt_semaphore *event, const char *name, uint8_t *ready)
{
    int result = rt_sem_init(event, name, 0, RT_IPC_FLAG_PRIO);
    if (result != RT_EOK)
    {
        return result;
    }

    *ready = 1u;
    return rt_sem_control(event, RT_IPC_CMD_SET_VLIMIT, (void *)(uintptr_t)1u);
}

static int runtime_data_has_resources(void)
{
    return data_mutex_ready || data_imu_event_ready || data_plan_event_ready ||
           data_mpc_event_ready ||
           event_queue_ready || request_queue_ready || measurement_queue_ready
#ifdef FLIGHT_LOGGER_ENABLE
           || log_event_queue_ready
#endif
#ifdef FLIGHT_NOR_LOG_ENABLE
           || critical_queue_ready
#endif
           ;
}

int runtime_data_init(uint64_t start_us)
{
    int result;

    if (runtime_data_has_resources())
    {
        return -RT_EBUSY;
    }

    memset(&runtime_data, 0, sizeof(runtime_data));
    memset(&runtime_stats, 0, sizeof(runtime_stats));
    event_sequence = 0u;
    event_authority = event_directive = event_permit = 0u;
    for (unsigned owner = 0; owner < RUNTIME_OWNER_COUNT; ++owner)
    {
        heartbeats[owner] = start_us;
    }

    result = rt_mutex_init(&runtime_data.mutex, "runtime_data", RT_IPC_FLAG_PRIO);
    if (result != RT_EOK)
    {
        goto init_failed;
    }
    data_mutex_ready = 1u;

    result = init_wakeup(&runtime_data.imu_event, "imu_event", &data_imu_event_ready);
    if (result != RT_EOK)
    {
        goto init_failed;
    }

    result = init_wakeup(&runtime_data.plan_event, "plan_event", &data_plan_event_ready);
    if (result != RT_EOK)
    {
        goto init_failed;
    }

    result = init_wakeup(&runtime_data.mpc_event, "mpc_event", &data_mpc_event_ready);
    if (result != RT_EOK)
    {
        goto init_failed;
    }

    result = rt_mq_init(&event_queue, "fltevent", event_pool, sizeof(RuntimeEvent),
                        sizeof(event_pool), RT_IPC_FLAG_FIFO);
    if (result != RT_EOK)
    {
        goto init_failed;
    }
    event_queue_ready = 1u;

    result = rt_mq_init(&request_queue, "fltreq", request_pool, sizeof(OperationRequest),
                        sizeof(request_pool), RT_IPC_FLAG_FIFO);
    if (result != RT_EOK)
    {
        goto init_failed;
    }
    request_queue_ready = 1u;

    result = rt_mq_init(&measurement_queue, "fltmeas", measurement_pool,
                        sizeof(QueuedMeasurement), sizeof(measurement_pool), RT_IPC_FLAG_FIFO);
    if (result != RT_EOK)
    {
        goto init_failed;
    }
    measurement_queue_ready = 1u;

#ifdef FLIGHT_LOGGER_ENABLE
    result = rt_mq_init(&log_event_queue, "log_event", log_event_pool,
                        sizeof(RuntimeEvent), sizeof(log_event_pool), RT_IPC_FLAG_FIFO);
    if (result != RT_EOK)
    {
        goto init_failed;
    }
    log_event_queue_ready = true;
#endif
#ifdef FLIGHT_NOR_LOG_ENABLE
    result = rt_mq_init(&critical_queue, "nor_event", critical_pool,
                        sizeof(RuntimeEvent), sizeof(critical_pool), RT_IPC_FLAG_FIFO);
    if (result != RT_EOK)
    {
        goto init_failed;
    }
    critical_queue_ready = true;
#endif

    const rt_base_t level = rt_hw_interrupt_disable();
    data_accepting = true;
    rt_hw_interrupt_enable(level);
    return RT_EOK;

init_failed:
    (void)runtime_data_deinit();
    return result;
}

Status runtime_data_deinit(void)
{
    if (!runtime_data_quiesce())
        return STATUS_NOT_READY;
#ifdef FLIGHT_NOR_LOG_ENABLE
    if (critical_queue_ready)
    {
        if (rt_mq_detach(&critical_queue) != RT_EOK)
        {
            return STATUS_NOT_READY;
        }
        critical_queue_ready = 0u;
    }
#endif
#ifdef FLIGHT_LOGGER_ENABLE
    if (log_event_queue_ready)
    {
        if (rt_mq_detach(&log_event_queue) != RT_EOK)
        {
            return STATUS_NOT_READY;
        }
        log_event_queue_ready = 0u;
    }
#endif
    if (measurement_queue_ready)
    {
        if (rt_mq_detach(&measurement_queue) != RT_EOK)
        {
            return STATUS_NOT_READY;
        }
        measurement_queue_ready = 0u;
    }
    if (request_queue_ready)
    {
        if (rt_mq_detach(&request_queue) != RT_EOK)
        {
            return STATUS_NOT_READY;
        }
        request_queue_ready = 0u;
    }
    if (event_queue_ready)
    {
        if (rt_mq_detach(&event_queue) != RT_EOK)
        {
            return STATUS_NOT_READY;
        }
        event_queue_ready = 0u;
    }
    if (data_mpc_event_ready)
    {
        if (rt_sem_detach(&runtime_data.mpc_event) != RT_EOK)
        {
            return STATUS_NOT_READY;
        }
        data_mpc_event_ready = 0u;
    }
    if (data_plan_event_ready)
    {
        if (rt_sem_detach(&runtime_data.plan_event) != RT_EOK)
        {
            return STATUS_NOT_READY;
        }
        data_plan_event_ready = 0u;
    }
    if (data_imu_event_ready)
    {
        if (rt_sem_detach(&runtime_data.imu_event) != RT_EOK)
        {
            return STATUS_NOT_READY;
        }
        data_imu_event_ready = 0u;
    }
    if (data_mutex_ready)
    {
        if (rt_mutex_detach(&runtime_data.mutex) != RT_EOK)
        {
            return STATUS_NOT_READY;
        }
        data_mutex_ready = 0u;
    }

    return runtime_data_has_resources() ? STATUS_NOT_READY : STATUS_OK;
}

bool runtime_data_quiesce(void)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    data_accepting = false;
    const bool drained = data_users == 0u;
    rt_hw_interrupt_enable(level);
    return drained;
}

static bool runtime_data_begin_access(void)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    const bool accepted = data_accepting;
    if (accepted)
        ++data_users;
    rt_hw_interrupt_enable(level);
    return accepted;
}

static void runtime_data_end_access(void)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    --data_users;
    rt_hw_interrupt_enable(level);
}

int runtime_data_lock(rt_int32_t wait)
{
    if (!runtime_data_begin_access())
        return 0;
    if (rt_mutex_take(&runtime_data.mutex, wait) == RT_EOK)
        return 1;
    runtime_data_end_access();
    return 0;
}

void runtime_data_unlock(void)
{
    (void)rt_mutex_release(&runtime_data.mutex);
    runtime_data_end_access();
}

void runtime_data_set_event_epochs(const FmsStateSnapshot *snapshot)
{
    rt_base_t level;
    if (!snapshot)
    {
        return;
    }
    level = rt_hw_interrupt_disable();
    event_authority = snapshot->authority_epoch;
    event_directive = snapshot->directive_epoch;
    event_permit = snapshot->permit_epoch;
    rt_hw_interrupt_enable(level);
}

uint64_t runtime_data_get_heartbeat(RuntimeOwner owner)
{
    rt_base_t level;
    if ((unsigned)owner >= RUNTIME_OWNER_COUNT)
    {
        return 0u;
    }
    level = rt_hw_interrupt_disable();
    uint64_t last = heartbeats[owner];
    rt_hw_interrupt_enable(level);
    return last;
}

void runtime_data_record_event(unsigned source, unsigned ns, unsigned reason,
                              unsigned severity, uint64_t now)
{
    ClockInstant clock;
    if (!runtime_data_begin_access())
        return;
    if (clock_read(&clock))
    {
        runtime_data_end_access();
        return;
    }
    RuntimeEvent event = {
        .time_us = now,
        .boot_id = clock.boot_id,
        .time_epoch = clock.time_epoch,
        .source_id = (uint16_t)source,
        .reason_namespace = (uint16_t)ns,
        .reason_code = reason,
        .severity = (uint8_t)severity,
    };

    rt_base_t level = rt_hw_interrupt_disable();
    event.event_id = ++event_sequence;
    event.authority_epoch = event_authority;
    event.directive_epoch = event_directive;
    event.permit_epoch = event_permit;
    if (rt_mq_send(&event_queue, &event, sizeof(event)) != RT_EOK)
    {
        runtime_stats.event_drops++;
    }
#ifdef FLIGHT_LOGGER_ENABLE
    if (!log_event_queue_ready || rt_mq_send(&log_event_queue, &event, sizeof(event)) != RT_EOK)
        runtime_stats.log_event_drops++;
#endif
#ifdef FLIGHT_NOR_LOG_ENABLE
    if ((severity >= 2u || source == SOURCE_M4) &&
        (!critical_queue_ready || rt_mq_send(&critical_queue, &event, sizeof(event)) != RT_EOK))
        runtime_stats.critical_event_drops++;
#endif
    rt_hw_interrupt_enable(level);
    runtime_data_end_access();
}

#ifdef FLIGHT_NOR_LOG_ENABLE
bool runtime_data_take_critical_event(RuntimeEvent *event)
{
    if (!event)
    {
        return false;
    }
    return critical_queue_ready &&
        rt_mq_recv(&critical_queue, event, sizeof(*event), 0) == (rt_ssize_t)sizeof(*event);
}
#endif

#ifdef FLIGHT_LOGGER_ENABLE
bool runtime_data_take_log_event(RuntimeEvent *event)
{
    if (!event)
    {
        return false;
    }
    return log_event_queue_ready &&
        rt_mq_recv(&log_event_queue, event, sizeof(*event), 0) == (rt_ssize_t)sizeof(*event);
}
#endif

Status runtime_take_event(RuntimeEvent *out)
{
    if (!out)
    {
        return STATUS_INVALID_ARGUMENT;
    }
    if (!runtime_running() || !runtime_data_begin_access())
        return STATUS_NOT_READY;
    const rt_ssize_t received = rt_mq_recv(&event_queue, out, sizeof(*out), 0);
    runtime_data_end_access();
    return received == (rt_ssize_t)sizeof(*out) ? STATUS_OK : STATUS_NOT_READY;
}

void runtime_data_mark_heartbeat(RuntimeOwner owner, uint64_t now)
{
    rt_base_t level;
    if ((unsigned)owner >= RUNTIME_OWNER_COUNT)
    {
        return;
    }
    level = rt_hw_interrupt_disable();
    heartbeats[owner] = now;
    rt_hw_interrupt_enable(level);
}

static bool header_is_current(const ContractHeader *header, uint64_t now, const ClockInstant *clock)
{
    return clock->boot_id == header->boot_id && clock->time_epoch == header->time_epoch &&
           header_valid(header, now);
}

int runtime_data_header_is_current(const ContractHeader *header, uint64_t now)
{
    ClockInstant clock;
    return header && header->valid_until_us > now && clock_read(&clock) == STATUS_OK &&
           header_is_current(header, now, &clock);
}

static Status lock_input(const ContractHeader *header)
{
    if (!runtime_running())
    {
        return STATUS_NOT_READY;
    }
    if (!header || !runtime_data_header_is_current(header, runtime_now_us()))
    {
        return STATUS_INVALID_ARGUMENT;
    }
    return runtime_data_lock(RT_WAITING_FOREVER) ? STATUS_OK : STATUS_NOT_READY;
}

enum {
    FMS_ENERGY_OBSERVATION_MASK = PRODUCT_FMS_EXT_ENERGY_STATE | PRODUCT_FMS_EXT_BATTERY_FRACTION,
    FMS_SAFETY_OBSERVATION_MAX_LEASE_US = 200000u
};

Status runtime_submit_fms_safety_observation(const ProductFmsInputExtension *observation)
{
    if (!observation)
        return STATUS_INVALID_ARGUMENT;
    const ContractHeader *header = &observation->header;
    const bool energy = observation->valid_mask == FMS_ENERGY_OBSERVATION_MASK ||
                        observation->valid_mask == PRODUCT_FMS_EXT_ENERGY_STATE;
    const bool fraction = (observation->valid_mask & PRODUCT_FMS_EXT_BATTERY_FRACTION) != 0u;
    const bool contact = observation->valid_mask == PRODUCT_FMS_EXT_GROUND_CONTACT;
    if ((!energy && !contact) || header->message_type != MSG_PRODUCT_FMS_INPUT_EXTENSION ||
        header->source_id != SOURCE_PLATFORM || header->valid_until_us <= header->timestamp_sample_us ||
        header->valid_until_us - header->timestamp_sample_us > FMS_SAFETY_OBSERVATION_MAX_LEASE_US ||
        (energy && observation->energy_state > ENERGY_CRITICAL) ||
        (fraction && (!isfinite(observation->battery_remaining_fraction) ||
                      observation->battery_remaining_fraction < 0.0f ||
                      observation->battery_remaining_fraction > 1.0f)) ||
        (contact && (observation->ground_contact_state > GROUND_CONTACT_NO_CONTACT ||
                    header->timestamp_quality == TIMESTAMP_QUALITY_RECEIVE_TIME_ESTIMATED)))
        return STATUS_INVALID_ARGUMENT;

    const Status status = lock_input(header);
    if (status != STATUS_OK)
        return status;
    ClockInstant clock;
    ProductFmsInputExtension *slot = energy ? &runtime_data.fms_energy : &runtime_data.fms_contact;
    const ContractHeader *previous = &slot->header;
    if (clock_read(&clock) != STATUS_OK || !header_is_current(header, clock.monotonic_us, &clock) ||
        (previous->boot_id == header->boot_id && previous->time_epoch == header->time_epoch &&
         previous->timestamp_sample_us >= header->timestamp_sample_us)) {
        runtime_data_unlock();
        return STATUS_STALE_DATA;
    }
    *slot = *observation;
    runtime_data_unlock();
    return STATUS_OK;
}

bool runtime_data_fms_safety_observation(ProductFmsInputExtension *out, uint64_t now)
{
    const ProductFmsInputExtension *energy = &runtime_data.fms_energy;
    const ProductFmsInputExtension *contact = &runtime_data.fms_contact;
    ClockInstant clock;
    if ((energy->header.valid_until_us <= now && contact->header.valid_until_us <= now) ||
        clock_read(&clock) != STATUS_OK)
        return false;
    const bool have_energy = header_is_current(&energy->header, now, &clock);
    const bool have_contact = header_is_current(&contact->header, now, &clock);
    if (!have_energy && !have_contact)
        return false;
    memset(out, 0, sizeof(*out));
    if (have_contact) {
        out->header = contact->header;
        out->valid_mask = PRODUCT_FMS_EXT_GROUND_CONTACT;
        out->ground_contact_state = contact->ground_contact_state;
    }
    if (have_energy) {
        if (!have_contact)
            out->header = energy->header;
        else if (energy->header.valid_until_us < out->header.valid_until_us)
            out->header.valid_until_us = energy->header.valid_until_us;
        out->valid_mask |= energy->valid_mask;
        out->energy_state = energy->energy_state;
        out->battery_remaining_fraction = energy->battery_remaining_fraction;
    }
    return true;
}

/* The mission owner drains the request batch under the runtime data lock. */
unsigned runtime_data_take_requests(OperationRequest *out)
{
    unsigned count = 0u;
    if (!request_queue_ready || !out)
    {
        return 0u;
    }
    while (count < PRODUCT_MAX_PENDING_OPERATION_REQUESTS &&
           rt_mq_recv(&request_queue, &out[count], sizeof(*out), 0) == (rt_ssize_t)sizeof(*out))
        ++count;
    return count;
}

#if defined(FLIGHT_BENCH_CLOSED_LOOP) || defined(FLIGHT_HOST_SIL)
Status runtime_submit_operator(const OperatorInput *input)
{
    Status result = lock_input(input ? &input->header : NULL);
    if (result != STATUS_OK)
    {
        return result;
    }
    runtime_data.operator_input = *input;
    runtime_data.have_operator = 1u;
    runtime_data_unlock();
    return STATUS_OK;
}
#endif

#ifdef FLIGHT_NATIVE_RC_INPUT
void runtime_data_publish_native_rc(const OperatorInput *input,
                                    const CommunicationLinkStatus *link)
{
    if (!runtime_running() || !runtime_data_lock(0))
        return;
    if (input)
        runtime_data.operator_input = *input;
    runtime_data.have_operator = input != NULL;
    runtime_data.rc_link = *link;
    runtime_data_unlock();
}
#endif

enum { MISSION_SLOT_EMPTY, MISSION_SLOT_PENDING, MISSION_SLOT_BORROWED };

const MissionUploadCandidate *runtime_data_claim_mission(void)
{
    if (runtime_data.mission_slot_state != MISSION_SLOT_PENDING)
        return NULL;
    runtime_data.mission_slot_state = MISSION_SLOT_BORROWED;
    return &runtime_data.mission;
}

Status runtime_data_release_mission(void)
{
    if (!runtime_data_lock(RT_WAITING_FOREVER))
    {
        return STATUS_NOT_READY;
    }
    if (runtime_data.mission_slot_state != MISSION_SLOT_BORROWED)
    {
        runtime_data_unlock();
        return STATUS_NOT_READY;
    }
    runtime_data.mission_slot_state = MISSION_SLOT_EMPTY;
    runtime_data_unlock();
    return STATUS_OK;
}

#if defined(FLIGHT_M5_HOST_PLANNER) || defined(FLIGHT_GCS_SIGNING_ENABLED) || \
    defined(FLIGHT_HOST_SIL) || (defined(FLIGHT_HOST_TEST) && defined(FLIGHT_M5_SOFTWARE_TEST))
Status runtime_submit_mission(const MissionUploadCandidate *candidate,
                              const OperationRequest *commit)
{
    const uint32_t required = PRODUCT_OPERATION_VALID_MISSION_ID |
                              PRODUCT_OPERATION_VALID_MISSION_TRANSACTION;
    if (!candidate || !commit || candidate->header.message_type != MSG_MISSION_UPLOAD_CANDIDATE ||
        commit->header.message_type != MSG_OPERATION_REQUEST ||
        commit->command_code != PRODUCT_CMD_MISSION_COMMIT ||
        (commit->payload.valid_mask & required) != required ||
        !candidate->mission.mission_id || !candidate->transaction_id ||
        !commit->source_session_id || !commit->request_id ||
        commit->payload.mission_id != candidate->mission.mission_id ||
        commit->payload.mission_transaction_id != candidate->transaction_id ||
        commit->source_session_id != candidate->source_session_id ||
        commit->header.source_id != candidate->header.source_id)
        return STATUS_INVALID_ARGUMENT;

    const Status result = lock_input(&commit->header);
    if (result != STATUS_OK)
        return result;
    if (!runtime_data_header_is_current(&candidate->header, runtime_now_us())) {
        runtime_data_unlock();
        return STATUS_STALE_DATA;
    }
    if (runtime_data.mission_slot_state != MISSION_SLOT_EMPTY ||
        rt_mq_send(&request_queue, commit, sizeof(*commit)) != RT_EOK) {
        runtime_data_unlock();
        return STATUS_BUFFER_FULL;
    }
    runtime_data.mission = *candidate;
    runtime_data.mission_slot_state = MISSION_SLOT_PENDING;
    runtime_data_unlock();
    return STATUS_OK;
}

Status runtime_submit_operation_request(const OperationRequest *request)
{
    if (!request || request->header.message_type != MSG_OPERATION_REQUEST ||
        request->command_code == PRODUCT_CMD_MISSION_COMMIT ||
        !request->request_id || !request->source_session_id)
        return STATUS_INVALID_ARGUMENT;
    const Status result = lock_input(&request->header);
    if (result != STATUS_OK)
        return result;
    const rt_err_t queued = rt_mq_send(&request_queue, request, sizeof(*request));
    runtime_data_unlock();
    return queued == RT_EOK ? STATUS_OK : STATUS_BUFFER_FULL;
}
#endif

#ifdef FLIGHT_M5_HOST_PLANNER
Status runtime_submit_obstacle_observations(const ProductObstacleObservation *observations,
                                            uint16_t count)
{
    if (observations == NULL || count == 0u || count > PRODUCT_MAX_GUIDANCE_OBSERVATIONS_PER_UPDATE)
        return STATUS_INVALID_ARGUMENT;
    if (!runtime_running() || !runtime_data_lock(0))
        return STATUS_NOT_READY;
    if (runtime_data.obstacle_count != 0u) {
        runtime_data_unlock();
        return STATUS_BUFFER_FULL;
    }
    memcpy(runtime_data.obstacle_observations, observations, count * sizeof(*observations));
    runtime_data.obstacle_count = count;
    runtime_data_unlock();
    return STATUS_OK;
}
#endif

Status runtime_submit_measurement(const SensorMeasurement *measurement)
{
#if defined(FLIGHT_M3_COST_PROBE)
    ++runtime_submit_probe[3];
#endif
    Status result = lock_input(measurement ? &measurement->header : NULL);
    if (result != STATUS_OK)
    {
#if defined(FLIGHT_M3_COST_PROBE)
        ++runtime_submit_probe[1];
        if (measurement) {
            const unsigned instance = measurement->sensor_instance_id;
            if (instance >= 1u && instance <= 4u)
                ++runtime_submit_probe[3u + instance];
        }
#endif
        return result;
    }
    const QueuedMeasurement entry = { *measurement, runtime_now_us() };
    if (rt_mq_send(&measurement_queue, &entry, sizeof(entry)) != RT_EOK)
    {
        runtime_stats.queue_overruns++;
#if defined(FLIGHT_M3_COST_PROBE)
        ++runtime_submit_probe[2];
#endif
        runtime_data_unlock();
        return STATUS_BUFFER_FULL;
    }
    if (measurement->measurement_kind == PRODUCT_MEASUREMENT_MAG &&
        measurement->header.source_id == SOURCE_MAG &&
        measurement->header.message_type == MSG_MAG_SAMPLE &&
        measurement->header.frame_id == FRAME_BODY_FRD) {
        const MagSample *mag = &measurement->payload.mag;
        const ContractHeader *latest = &runtime_data.latest_mag.header;
        if (mag->header.boot_id != latest->boot_id ||
            mag->header.time_epoch != latest->time_epoch ||
            mag->header.timestamp_sample_us >= latest->timestamp_sample_us) {
            runtime_data.latest_mag = *mag;
        }
    }
#if defined(FLIGHT_M3_COST_PROBE)
    ++runtime_submit_probe[0];
#endif
    /* Keep the IPC lease through the wake, with the data mutex already released. */
    (void)rt_mutex_release(&runtime_data.mutex);
    (void)rt_sem_release(&runtime_data.imu_event);
    runtime_data_end_access();
    return STATUS_OK;
}

bool runtime_data_take_measurement(SensorMeasurement *out, uint64_t *admitted_at_us)
{
    QueuedMeasurement entry;
    if (!measurement_queue_ready || !out || !admitted_at_us ||
        rt_mq_recv(&measurement_queue, &entry, sizeof(entry), 0) != (rt_ssize_t)sizeof(entry))
        return false;
    *out = entry.measurement;
    *admitted_at_us = entry.admitted_at_us;
    return true;
}
