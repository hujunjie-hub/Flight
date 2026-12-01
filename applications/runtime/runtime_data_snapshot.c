/*
 * Runtime snapshot API.
 *
 * Read-only runtime views and derived sensor metrics are kept separate from
 * queue ownership and external input submission. All shared structures are
 * copied while holding the runtime-data mutex; callers never borrow mutable
 * task-owned algorithm storage.
 */
#include "runtime_internal.h"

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

Status runtime_get_sensor_metrics(RuntimeSensorMetrics *out)
{
    /* Sensor-owner snapshots arrive every 500 ms. The two producers have
     * independent freshness, so continued updates from one cannot mask loss
     * of the other. */
    const uint64_t max_age_us = 1000000u;
    uint64_t now_us;
    if (!out)
    {
        return STATUS_INVALID_ARGUMENT;
    }
    if (clock_now_us(&now_us) != STATUS_OK || !lock_snapshot())
    {
        return STATUS_NOT_READY;
    }
    *out = runtime_data.metrics;
    const uint64_t gnss_time = runtime_data.metrics_gnss_updated_us;
    runtime_data_unlock();
    if (now_us < out->updated_us || now_us - out->updated_us > max_age_us)
    {
        out->validity_mask &= RUNTIME_METRIC_GNSS_CONSTELLATIONS;
    }
    if (now_us < gnss_time || now_us - gnss_time > max_age_us)
    {
        out->validity_mask &= ~RUNTIME_METRIC_GNSS_CONSTELLATIONS;
    }
    return STATUS_OK;
}

void runtime_merge_sensor_metrics(const RuntimeSensorMetrics *metrics)
{
    if (!metrics || !runtime_running() || !runtime_data_lock(RT_WAITING_FOREVER))
    {
        return;
    }
    RuntimeSensorMetrics *slot = &runtime_data.metrics;
    const uint32_t bits = metrics->validity_mask &
        (RUNTIME_METRIC_ALL_BITS & ~RUNTIME_METRIC_GNSS_CONSTELLATIONS);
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
    slot->validity_mask = (slot->validity_mask & RUNTIME_METRIC_GNSS_CONSTELLATIONS) | bits;
    slot->updated_us = metrics->updated_us;
    runtime_data_unlock();
}

void runtime_update_gnss_constellations(uint8_t visibility_mask, uint8_t gps, uint8_t beidou,
                                        uint8_t galileo, uint8_t other, uint64_t now_us)
{
    if (!runtime_running() || !runtime_data_lock(RT_WAITING_FOREVER))
    {
        return;
    }
    RuntimeSensorMetrics *slot = &runtime_data.metrics;
    slot->gnss_visibility_mask = visibility_mask;
    slot->gps_sats = gps;
    slot->beidou_sats = beidou;
    slot->galileo_sats = galileo;
    slot->other_sats = other;
    slot->validity_mask |= RUNTIME_METRIC_GNSS_CONSTELLATIONS;
    runtime_data.metrics_gnss_updated_us = now_us;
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

/* Called under the data lock. The control owners refresh live navigation and
 * actuator state separately, so copy only the plan fields used by M6. */
void runtime_data_copy_control_plan(ControlBundle *out, const ControlBundle *plan)
{
    out->guidance.reference = plan->guidance.reference;
    out->guidance.pilot_control_reference = plan->guidance.pilot_control_reference;
    out->guidance.guidance_status = plan->guidance.guidance_status;
    out->directive = plan->directive;
    out->envelope = plan->envelope;
    out->authority = plan->authority;
    out->permit = plan->permit;
    out->model = plan->model;
}

void runtime_data_controller_input(const ControlBundle *bundle, ControllerInput *input,
                                   uint64_t now)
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
        .reference = &bundle->guidance.reference,
        .pilot_control_reference = &bundle->guidance.pilot_control_reference,
        .guidance_status = &bundle->guidance.guidance_status,
        .directive = &bundle->directive,
        .safety_envelope = &bundle->envelope,
        .authority_status = &bundle->authority,
        .actuation_permit = &bundle->permit,
        .actuator_status = &bundle->actuator,
        .actuator_capability = &bundle->actuator_cap,
        .actuator_commit_receipt = &bundle->receipt,
        .control_model_view = &bundle->model,
        .control_time_us = bundle->nav.header.timestamp_sample_us,
        .evaluation_time_us = now,
    };
}
