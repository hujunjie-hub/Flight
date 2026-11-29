#include "runtime_internal.h"

/* This function is called by the long-lived main thread, which is not one of
 * the Runtime-owned tasks. It is the retry owner for deferred STOPPING
 * transactions; it must never initiate shutdown from RUNNING. */
Status runtime_service(void)
{
    if (!runtime_shutdown_pending())
    {
        return STATUS_OK;
    }

    return runtime_shutdown();
}
