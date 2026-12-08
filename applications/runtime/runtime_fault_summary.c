#include "runtime_internal.h"
#include "contract_checks/algorithm_checks.h"
#include "fms_contract/fms_contract.h"

static bool evidence_current(const ContractHeader *header, uint16_t type,
                             const ClockInstant *clock, uint64_t now)
{
    return header->message_type == type && header->boot_id == clock->boot_id &&
           header->time_epoch == clock->time_epoch && header_valid(header, now);
}

static void count_fault(FaultSummary *out, unsigned domain, unsigned severity, RuntimeFaultId id)
{
    ++out->active_fault_count;
    out->fault_domain_mask |= UINT32_C(1) << domain;
    if (severity > out->highest_severity) {
        out->highest_severity = (uint8_t)severity;
        out->highest_severity_fault_id = id;
    }
}

bool runtime_build_fault_summary(const FmsInputView *input, FaultSummary *out)
{
    const uint64_t now = input->evaluation_time_us;
    ClockInstant clock;
    *out = (FaultSummary){0};
    if (clock_read(&clock) != STATUS_OK || !clock.boot_id || now > clock.monotonic_us)
        return false;

    out->header = (ContractHeader){
        .boot_id = clock.boot_id, .time_epoch = clock.time_epoch, .profile_id = PRODUCT_PROFILE_ID,
        .schema_major = CONTRACT_SCHEMA_MAJOR, .schema_minor = CONTRACT_SCHEMA_MINOR,
        .message_type = MSG_FAULT_SUMMARY, .source_id = SOURCE_PLATFORM,
        .clock_domain_id = CLOCK_DOMAIN_FCU_MONOTONIC, .sequence = runtime_stats.planning_updates + 1u,
        .timestamp_sample_us = now, .timestamp_publish_us = now, .valid_until_us = now + 40000u,
        .timestamp_quality = TIMESTAMP_QUALITY_HARDWARE_CAPTURED,
        .timestamp_flags = TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED,
        .validity_flags = VALIDITY_PAYLOAD_VALID | VALIDITY_TIME_VALID
    };
    const ActuatorStatus *actuator = input->actuator_status;
    const ActuatorCapability *actuator_cap = input->actuator_capability;
    if ((input->presence_mask & FMS_INPUT_HAS_ACTUATOR) && actuator && actuator_cap &&
        evidence_current(&actuator->header, MSG_ACTUATOR_STATUS, &clock, now) &&
        evidence_current(&actuator_cap->header, MSG_ACTUATOR_CAPABILITY, &clock, now) && actuator->fault_mask)
        count_fault(out, FAULT_DOMAIN_ACTUATOR, FAULT_SEVERITY_CRITICAL, RUNTIME_FAULT_ACTUATOR_REPORTED);

    const ControlCapability *control = input->control_capability;
    if ((input->presence_mask & FMS_INPUT_HAS_CONTROL) && control &&
        evidence_current(&control->header, MSG_CONTROL_CAPABILITY, &clock, now)) {
        if (control->health_state >= MODULE_HEALTH_FAILED)
            count_fault(out, FAULT_DOMAIN_CONTROL, FAULT_SEVERITY_CRITICAL, RUNTIME_FAULT_CONTROL_FAILED);
        else if (control->health_state == MODULE_HEALTH_DEGRADED)
            count_fault(out, FAULT_DOMAIN_CONTROL, FAULT_SEVERITY_WARNING, RUNTIME_FAULT_CONTROL_DEGRADED);
    }

    const NavigationCapability *navigation = input->navigation_capability;
    if ((input->presence_mask & FMS_INPUT_HAS_NAV_CAPABILITY) && navigation && navigation->solution_state == 2u &&
        evidence_current(&navigation->header, MSG_NAVIGATION_CAPABILITY, &clock, now))
        count_fault(out, FAULT_DOMAIN_NAV, FAULT_SEVERITY_WARNING, RUNTIME_FAULT_NAV_DEGRADED);

    const ProductFmsInputExtension *energy = &input->product_extension;
    if ((input->presence_mask & FMS_INPUT_HAS_PRODUCT_EXTENSION) &&
        (energy->valid_mask & PRODUCT_FMS_EXT_ENERGY_STATE) &&
        evidence_current(&energy->header, MSG_PRODUCT_FMS_INPUT_EXTENSION, &clock, now)) {
        if (energy->energy_state == ENERGY_CRITICAL)
            count_fault(out, FAULT_DOMAIN_ENERGY, FAULT_SEVERITY_ERROR, RUNTIME_FAULT_ENERGY_CRITICAL);
        else if (energy->energy_state == ENERGY_LOW)
            count_fault(out, FAULT_DOMAIN_ENERGY, FAULT_SEVERITY_WARNING, RUNTIME_FAULT_ENERGY_LOW);
    }

    if ((input->presence_mask & FMS_INPUT_HAS_LINKS) && input->link_statuses &&
        input->link_status_count <= PRODUCT_MAX_LINK_INSTANCES) {
        for (unsigned i = 0; i < input->link_status_count; ++i) {
            const CommunicationLinkStatus *link = &input->link_statuses[i];
            if (link->link_kind != LINK_KIND_RC ||
                !evidence_current(&link->header, MSG_COMMUNICATION_LINK_STATUS, &clock, now))
                continue;
            if (link->link_state == LINK_STATE_LOST)
                count_fault(out, FAULT_DOMAIN_COMM, FAULT_SEVERITY_ERROR, RUNTIME_FAULT_RC_LINK_LOST);
            else if (link->link_state == LINK_STATE_DEGRADED)
                count_fault(out, FAULT_DOMAIN_COMM, FAULT_SEVERITY_WARNING, RUNTIME_FAULT_RC_LINK_DEGRADED);
            break;
        }
    }
    return true;
}
