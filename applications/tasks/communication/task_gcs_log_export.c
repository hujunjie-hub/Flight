#include "runtime_internal.h"
#include "task_log_export.h"

#if defined(FLIGHT_GCS_SIGNING_ENABLED) && defined(FLIGHT_LOGGER_ENABLE)
#include "fms_contract/fms_contract.h"
#include "telemetry_link/telemetry_link.h"

/* One request and one outstanding packet. The communication owner and SD
 * owner exchange bounded copies and never wait on each other's hardware. */
static LogExportInput input;
static LogExportReply output;
static uint64_t last_activity;

bool log_export_permitted(void)
{
    FmsStateSnapshot fms;
    PreArmCheckResult prearm;
    return runtime_running() && runtime_get_fms(&fms, &prearm) == STATUS_OK &&
           runtime_data_header_is_current(&fms.header, runtime_now_us()) &&
           fms.arm_state == ARM_STATE_DISARMED;
}

static void advance_generation(void)
{
    if (++input.generation == 0u)
        ++input.generation;
    output.length = 0;
}

void log_export_reset(void)
{
    rt_enter_critical();
    advance_generation();
    input.catalog_epoch = input.generation;
    input.session = 0;
    input.message = 0;
    rt_exit_critical();
}

bool log_export_receive(uint8_t id, const uint8_t *payload, uint32_t session)
{
    if (id != FLIGHT_LOG_REQUEST_LIST && id != FLIGHT_LOG_REQUEST_DATA &&
        id != FLIGHT_LOG_REQUEST_END)
        return false;
    FlightLogRequest request;
    if (!session || !mavlink_log_decode(id, payload, &request) || !log_export_permitted())
        return true;
    if (id == FLIGHT_LOG_REQUEST_END) {
        if (input.session == session)
            log_export_reset();
        return true;
    }
    rt_enter_critical();
    advance_generation();
    input.session = session;
    input.message = id;
    input.request = request;
    rt_exit_critical();
    last_activity = runtime_now_us();
    return true;
}

bool log_export_worker_input(LogExportInput *out, bool *reply_pending)
{
    rt_enter_critical();
    *out = input;
    *reply_pending = output.length != 0u;
    rt_exit_critical();
    return out->session != 0u;
}

bool log_export_worker_reply(const LogExportReply *reply)
{
    rt_enter_critical();
    const bool accepted = input.session && input.generation == reply->generation && !output.length;
    if (accepted)
        output = *reply;
    rt_exit_critical();
    return accepted;
}

void log_export_publish(void)
{
    if (!input.session)
        return;
    const uint64_t now = runtime_now_us();
    if (!log_export_permitted() || now < last_activity || now - last_activity >= 60000000u) {
        log_export_reset();
        return;
    }
    if (!telemetry_link_tx_idle())
        return;

    rt_enter_critical();
    const LogExportReply reply = output;
    rt_exit_critical();
    if (!reply.length || !telemetry_link_send_authenticated(input.session, reply.message,
                                                             reply.crc, reply.data, reply.length))
        return;
    rt_enter_critical();
    output.length = 0;
    rt_exit_critical();
    last_activity = now;
}
#endif
