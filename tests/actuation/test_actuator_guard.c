#include <assert.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "messages/message_ids.h"
#include "output_guard/actuator_guard.h"

/* The guard implementation exports these algorithm entry points; declare
 * them here because this host test intentionally links only the real guard. */
Status actuator_init(const ProductActuatorConfig *config);
Status actuator_stop(void);
Status actuator_apply(const ActuatorDemand *demand,
                      const ActuationPermit *permit,
                      ActuatorStatus *status);

static const uint64_t TEST_BOOT_ID = 0x46504c4947485401ull;
static const uint32_t TEST_TIME_EPOCH = 7u;
static uint64_t g_now_us = 100000u;
static unsigned g_commit_count;
static unsigned g_inhibit_count;
static Status g_poll_result;
static bool g_revoke_during_poll;

Status clock_read(ClockInstant *out)
{
    if (!out)
    {
        return STATUS_INVALID_ARGUMENT;
    }

    out->boot_id = TEST_BOOT_ID;
    out->time_epoch = TEST_TIME_EPOCH;
    out->monotonic_us = g_now_us;
    out->reserved = 0u;
    return STATUS_OK;
}

static Status driver_commit(const uint16_t commands[4],
                            uint64_t *actual_apply_us)
{
    unsigned i;

    assert(commands != 0);
    assert(actual_apply_us != 0);
    for (i = 0; i < 4u; ++i)
    {
        assert(commands[i] >= 48u);
        assert(commands[i] <= 2047u);
    }

    ++g_commit_count;
    *actual_apply_us = g_now_us;
    return STATUS_OK;
}

static void driver_inhibit(void)
{
    ++g_inhibit_count;
}

static void fill_header(ContractHeader *header,
                        uint16_t source_id,
                        uint16_t message_type,
                        uint32_t sequence,
                        uint64_t now_us,
                        uint64_t valid_until_us)
{
    memset(header, 0, sizeof(*header));
    header->schema_major = CONTRACT_SCHEMA_MAJOR;
    header->schema_minor = CONTRACT_SCHEMA_MINOR;
    header->message_type = message_type;
    header->source_id = source_id;
    header->sequence = sequence;
    header->profile_id = PRODUCT_PROFILE_ID;
    header->frame_id = FRAME_BODY_FRD;
    header->boot_id = TEST_BOOT_ID;
    header->clock_domain_id = CLOCK_DOMAIN_FCU_MONOTONIC;
    header->time_epoch = TEST_TIME_EPOCH;
    header->timestamp_sample_us = now_us;
    header->timestamp_publish_us = now_us;
    header->valid_until_us = valid_until_us;
    header->event_time_uncertainty_us = 0u;
    header->timestamp_quality = TIMESTAMP_QUALITY_HARDWARE_CAPTURED;
    header->timestamp_flags = TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED;
    header->validity_flags = VALIDITY_PAYLOAD_VALID | VALIDITY_TIME_VALID;
}

static void fill_config(ProductActuatorConfig *config)
{
    unsigned motor;

    memset(config, 0, sizeof(*config));
    config->profile_hash = 1u;
    config->calibration_set_id = 1u;
    config->calibration_hash = 1u;
    config->config_version = 1u;
    config->payload.calibration_version = 1u;
    config->payload.output_policy_id = 2u; /* SIM_CONTROLLED_STOP, host only */
    config->payload.esc_bit_rate = 300000u;

    for (motor = 0; motor < 4u; ++motor)
    {
        config->payload.motor_to_timer_channel[motor] = (uint8_t)(motor + 1u);
        config->payload.thrust_curve_count[motor] = 2u;
        config->payload.thrust_curve_n[motor][0] = 0.0f;
        config->payload.thrust_curve_n[motor][1] = 10.0f;
        config->payload.dshot_curve_code[motor][0] = 48u;
        config->payload.dshot_curve_code[motor][1] = 2047u;
        config->payload.min_thrust_n[motor] = 0.0f;
        config->payload.max_thrust_n[motor] = 10.0f;
        config->payload.max_slew_nps[motor] = 100.0f;
    }
}

static ActuationPermit make_permit(uint64_t now_us, uint32_t sequence,
                                  uint32_t epoch, uint32_t flags)
{
    ActuationPermit permit = {0};
    fill_header(&permit.header, SOURCE_M4, MSG_ACTUATION_PERMIT,
                sequence, now_us, now_us + 30000u);
    permit.permit_epoch = epoch;
    permit.directive_epoch = 1u;
    permit.authority_epoch = 1u;
    permit.state_epoch = 1u;
    permit.reference_epoch = 1u;
    permit.permit_flags = flags;
    permit.permit_expires_at_us = now_us + 30000u;
    permit.output_policy_id = 2u;
    return permit;
}

static Status driver_poll_apply(uint64_t *actual_apply_us)
{
    if (g_revoke_during_poll) {
        const ActuationPermit revoked = make_permit(g_now_us, 2u, 2u, PERMIT_FLAG_REVOKED);
        g_revoke_during_poll = false;
        assert(actuator_update_permit(&revoked, g_now_us) == STATUS_OK);
        return STATUS_DEADLINE_MISSED;
    }
    if (g_poll_result == STATUS_OK)
        *actual_apply_us = g_now_us;
    return g_poll_result;
}

static void publish_demand(uint64_t now_us, uint32_t sequence, uint32_t epoch)
{
    const ActuationPermit permit = make_permit(now_us, sequence, epoch, PERMIT_SCOPE_CONTROL_ACTIVE);
    ActuatorDemand demand;
    ActuatorStatus status;

    memset(&demand, 0, sizeof(demand));
    fill_header(&demand.header, SOURCE_M6, MSG_ACTUATOR_DEMAND,
                sequence, now_us, now_us + 10000u);
    demand.actuator_layout_id = PRODUCT_ACTUATOR_LAYOUT_ID;
    demand.valid_channel_mask = 0x0fu;
    demand.permit_epoch = epoch;
    demand.directive_epoch = 1u;
    demand.authority_epoch = 1u;
    demand.state_epoch = 1u;
    demand.reference_epoch = 1u;
    demand.control_sequence = sequence;
    demand.demand_expires_at_us = now_us + 10000u;
    demand.demand.valid_mask = 0x0fu;
    demand.demand.motor_thrust_n[0] = 5.0f;
    demand.demand.motor_thrust_n[1] = 5.0f;
    demand.demand.motor_thrust_n[2] = 5.0f;
    demand.demand.motor_thrust_n[3] = 5.0f;

    assert(actuator_apply(&demand, &permit, &status) == STATUS_OK);
}

static void stop_in_precommit_window(void)
{
    assert(actuator_stop() == STATUS_OK);
}

int main(void)
{
    ActuatorDriver driver;
    ProductActuatorConfig config;

    memset(&driver, 0, sizeof(driver));
    driver.commit = driver_commit;
    driver.inhibit = driver_inhibit;

    assert(actuator_guard_set_driver(&driver) == STATUS_OK);
    fill_config(&config);
    assert(actuator_init(&config) == STATUS_OK);

    /* Prove the normal permit-gated path can commit a valid frame first. */
    publish_demand(g_now_us, 1u, 1u);
    g_now_us = 102500u;
    assert(actuator_guard_frame_boundary(g_now_us) == STATUS_OK);
    assert(g_commit_count == 1u);

    /* Inject Stop after frame preparation but immediately before the final
     * submission lock. A stale frame must not reach the driver. */
    g_now_us = 105000u;
    publish_demand(g_now_us, 2u, 1u);
    g_now_us = 107500u;
    actuator_guard_test_set_before_commit_hook(stop_in_precommit_window);
    assert(actuator_guard_frame_boundary(g_now_us) == STATUS_NOT_READY);
    assert(g_commit_count == 1u);
    assert(g_inhibit_count >= 2u);
    assert(actuator_guard_state() == ACTUATOR_GUARD_DISARMED);

    /* Revocation during DMA polling cancels the old receipt. A fresh permit
     * can submit again. An uncommanded transport failure still latches. */
    driver.poll_apply = driver_poll_apply;
    assert(actuator_guard_set_driver(&driver) == STATUS_OK);
    assert(actuator_init(&config) == STATUS_OK);
    g_now_us += 3000u;
    publish_demand(g_now_us, 1u, 1u);
    g_poll_result = STATUS_NOT_READY;
    assert(actuator_guard_frame_boundary(g_now_us) == STATUS_OK);
    g_revoke_during_poll = true;
    g_now_us += 100u;
    ActuatorStatus status;
    ActuatorCommitReceipt receipt;
    assert(actuator_poll(g_now_us, &status) == STATUS_OK);
    assert(actuator_guard_state() == ACTUATOR_GUARD_SAFE_ACTION);
    assert(actuator_get_commit_receipt(&receipt) == STATUS_NOT_READY);
    g_now_us += 3000u;
    publish_demand(g_now_us, 3u, 3u);
    assert(actuator_guard_frame_boundary(g_now_us) == STATUS_OK);
    g_now_us += 100u;
    g_poll_result = STATUS_OK;
    assert(actuator_poll(g_now_us, &status) == STATUS_OK);
    assert(actuator_get_commit_receipt(&receipt) == STATUS_OK);
    assert(receipt.applied_control_sequence == 3u);
    g_now_us += 3000u;
    publish_demand(g_now_us, 4u, 3u);
    g_poll_result = STATUS_DEADLINE_MISSED;
    assert(actuator_guard_frame_boundary(g_now_us) == STATUS_DEADLINE_MISSED);
    assert(actuator_guard_state() == ACTUATOR_GUARD_FAULT_LATCHED);

    puts("M7 actuator guard tests: PASS");
    return 0;
}
