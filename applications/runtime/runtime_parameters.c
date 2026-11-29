/*
 * Runtime parameter integration.
 *
 * Owns the parameter-store apply hook and the guarded path for applying a
 * controller configuration. Session updates are accepted only while the
 * FMS reports DISARMED; no parameter-store callback bypasses that gate.
 */
#include "runtime_internal.h"
#include "control_interface.h"
#include "fms_interface.h"
#include "parameter_store.h"

static int apply_parameter_payload(const ProductControllerConfigPayload *payload)
{
    if (!runtime_running()) {
        return 2; /* Deferred: runtime not started; retain the session value. */
    }
    return runtime_apply_controller_parameters(payload) == STATUS_OK ? 0 : 1;
}

Status runtime_parameters_init(const ProductControllerConfigPayload *defaults)
{
    if (defaults == NULL) {
        return STATUS_INVALID_ARGUMENT;
    }
    parameter_store_init(defaults);
    parameter_store_set_apply_hook(apply_parameter_payload);
    return STATUS_OK;
}

Status runtime_apply_controller_parameters(const ProductControllerConfigPayload *payload)
{
    Status status;
    if (!payload || !runtime_running())
    {
        return STATUS_NOT_READY;
    }
    if (!runtime_data_lock(0))
    {
        return STATUS_NOT_READY;
    }
    if (runtime_data.fms.arm_state != ARM_STATE_DISARMED)
    {
        runtime_data_unlock();
        return STATUS_NOT_PERMITTED;
    }
    /* The local console runs below the control owners. Keep the bounded
     * configuration update indivisible to their next scheduler turn. */
    rt_enter_critical();
    status = controller_apply_payload(payload);
    runtime_data_unlock();
    rt_exit_critical();
    return status;
}
