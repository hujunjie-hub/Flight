/*
 * Runtime snapshot API.
 *
 * Read-only runtime views and derived sensor metrics are kept separate from
 * queue ownership and external input submission. All shared structures are
 * copied while holding the runtime-data mutex; callers never borrow mutable
 * task-owned algorithm storage.
 */
#include "runtime_internal.h"
#include "messages/message_ids.h"

/* Telemetry may miss a publication under contention. An optional snapshot
 * must not hold the RC and radio owner indefinitely. */
static int lock_snapshot(void)
{
    return runtime_running() && runtime_data_lock(1);
}

void runtime_get_stats(RuntimeStats *out)
{
    if (out)
    {
        rt_base_t level = rt_hw_interrupt_disable();
        *out = runtime_stats;
        rt_hw_interrupt_enable(level);
    }
}

Status runtime_get_navigation(NavigationSnapshot *nav, NavigationCapability *capability)
{
    if (!nav || !capability) {
        return STATUS_INVALID_ARGUMENT;
    }
    if (!lock_snapshot()) {
        return STATUS_NOT_READY;
    }
    *nav = runtime_data.nav;
    *capability = runtime_data.nav_cap;
    runtime_data_unlock();
    return STATUS_OK;
}

Status runtime_get_fms(FmsStateSnapshot *state, PreArmCheckResult *prearm)
{
    if (!state || !prearm) {
        return STATUS_INVALID_ARGUMENT;
    }
    if (!lock_snapshot()) {
        return STATUS_NOT_READY;
    }
    *state = runtime_data.fms;
    *prearm = runtime_data.prearm;
    runtime_data_unlock();
    return STATUS_OK;
}

Status runtime_get_origin(NavigationOriginSnapshot *origin)
{
    if (!origin) {
        return STATUS_INVALID_ARGUMENT;
    }
    if (!lock_snapshot()) {
        return STATUS_NOT_READY;
    }
    *origin = runtime_data.gcs_origin;
    runtime_data_unlock();
    return STATUS_OK;
}

Status runtime_get_home(ProductHomeTargetSnapshot *home)
{
    if (!home) {
        return STATUS_INVALID_ARGUMENT;
    }
    if (!lock_snapshot()) {
        return STATUS_NOT_READY;
    }
    *home = runtime_data.control_plan.directive.payload.home;
    runtime_data_unlock();
    return STATUS_OK;
}

#if defined(FLIGHT_M5_HOST_PLANNER) || defined(FLIGHT_GCS_SIGNING_ENABLED)
Status runtime_get_mission_status(MissionStatus *status)
{
    if (!status)
        return STATUS_INVALID_ARGUMENT;
    if (!lock_snapshot())
        return STATUS_NOT_READY;
    *status = runtime_data.mission_status;
    runtime_data_unlock();
    return status->header.message_type == MSG_MISSION_STATUS &&
           runtime_data_header_is_current(&status->header, runtime_now_us()) ?
           STATUS_OK : STATUS_NOT_READY;
}
#endif

#ifdef FLIGHT_GCS_SIGNING_ENABLED
Status runtime_get_gcs_ack(uint32_t session, uint32_t request, CommandAck *ack)
{
    if (!session || !request || !ack)
        return STATUS_INVALID_ARGUMENT;
    if (!lock_snapshot())
        return STATUS_NOT_READY;
    *ack = runtime_data.gcs_ack;
    runtime_data_unlock();
    return ack->request_source_id == SOURCE_GCS && ack->source_session_id == session &&
           ack->request_id == request &&
           runtime_data_header_is_current(&ack->header, runtime_now_us()) ?
           STATUS_OK : STATUS_NOT_READY;
}
#endif

Status runtime_get_sensor_metrics(RuntimeSensorMetrics *out)
{
    /* Sensor-owner snapshots arrive every 500 ms. */
    const uint64_t max_age_us = 1000000u;
    uint64_t now_us;
    if (!out)
    {
        return STATUS_INVALID_ARGUMENT;
    }
    if (!lock_snapshot())
    {
        return STATUS_NOT_READY;
    }
    *out = runtime_data.metrics;
    runtime_data_unlock();
    if (clock_now_us(&now_us) != STATUS_OK)
    {
        return STATUS_NOT_READY;
    }
    if (now_us < out->updated_us || now_us - out->updated_us > max_age_us)
    {
        out->validity_mask = 0u;
    }
    return STATUS_OK;
}

void runtime_merge_sensor_metrics(const RuntimeSensorMetrics *metrics)
{
    /* This optional diagnostic must not delay the IMU and control owner. */
    if (!metrics || !runtime_running() || !runtime_data_lock(0))
    {
        return;
    }
    RuntimeSensorMetrics *slot = &runtime_data.metrics;
    const uint32_t bits = metrics->validity_mask & RUNTIME_METRIC_ALL_BITS;
    if (bits & RUNTIME_METRIC_ATTITUDE_ERROR)
    {
        slot->attitude_error_deg = metrics->attitude_error_deg;
    }
    if (bits & RUNTIME_METRIC_GYRO_STABILITY)
    {
        slot->gyro_bias_stability_dps = metrics->gyro_bias_stability_dps;
    }
    if (bits & RUNTIME_METRIC_MAG_INTERFERENCE)
    {
        slot->mag_interference_gauss = metrics->mag_interference_gauss;
    }
    if (bits & RUNTIME_METRIC_BARO_DRIFT)
    {
        slot->baro_drift_m_per_min = metrics->baro_drift_m_per_min;
    }
    if (bits & RUNTIME_METRIC_VIBRATION)
    {
        slot->vibration_rms_g = metrics->vibration_rms_g;
    }
    slot->validity_mask = bits;
    slot->updated_us = metrics->updated_us;
    runtime_data_unlock();
}

Status runtime_get_sensor_health(unsigned index, RuntimeSensorHealth *out)
{
    if (!out || index >= RUNTIME_SENSOR_COUNT)
    {
        return STATUS_INVALID_ARGUMENT;
    }
    if (!lock_snapshot())
    {
        return STATUS_NOT_READY;
    }
    *out = runtime_data.sensors[index];
    runtime_data_unlock();
    return STATUS_OK;
}

Status runtime_get_control(ControlCapability *capability, ControlHealth *health,
                                  ActuatorDemand *demand, uint32_t *reference)
{
    if (!capability || !health || !demand || !reference)
    {
        return STATUS_INVALID_ARGUMENT;
    }
    if (!lock_snapshot())
    {
        return STATUS_NOT_READY;
    }
    *capability = runtime_data.control_cap;
    *health = runtime_data.control_health;
    *demand = runtime_data.demand;
    *reference = runtime_data.control_reference_id;
    runtime_data_unlock();
    return STATUS_OK;
}

void runtime_data_controller_input(const ControlBundle *bundle,
                                   const ActuatorCommitReceipt *receipt,
                                   ControllerInput *input, uint64_t now)
{
    if (!input)
        return;
    if (!bundle)
    {
        *input = (ControllerInput){0};
        return;
    }
    *input = (ControllerInput){
        .navigation = &bundle->nav,
        .reference = &bundle->plan.reference,
        .pilot_control_reference = &bundle->plan.pilot_control_reference,
        .guidance_status = &bundle->plan.guidance_status,
        .directive = &bundle->plan.directive,
        .safety_envelope = &bundle->plan.envelope,
        .authority_status = &bundle->plan.authority,
        .actuation_permit = &bundle->plan.permit,
        .actuator_status = &bundle->actuator,
        .actuator_capability = &bundle->actuator_cap,
        .actuator_commit_receipt = receipt,
        .control_model_view = &bundle->plan.model,
        .control_time_us = bundle->nav.header.timestamp_sample_us,
        .evaluation_time_us = now,
    };
}
