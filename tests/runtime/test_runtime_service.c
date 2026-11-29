#include <assert.h>
#include <stdio.h>

#include "runtime_internal.h"

static int shutdown_pending;
static Status shutdown_result;
static unsigned shutdown_calls;

int runtime_shutdown_pending(void)
{
    return shutdown_pending;
}

Status runtime_shutdown(void)
{
    ++shutdown_calls;
    if (shutdown_result == STATUS_OK)
    {
        shutdown_pending = 0;
    }
    return shutdown_result;
}

static void test_running_or_stopped_is_a_noop(void)
{
    shutdown_pending = 0;
    shutdown_result = STATUS_NOT_READY;
    shutdown_calls = 0u;

    assert(runtime_service() == STATUS_OK);
    assert(shutdown_calls == 0u);
    assert(shutdown_pending == 0);
}

static void test_deferred_shutdown_is_retried_until_complete(void)
{
    shutdown_pending = 1;
    shutdown_result = STATUS_NOT_READY;
    assert(runtime_service() == STATUS_NOT_READY);
    assert(shutdown_calls == 1u);
    assert(shutdown_pending == 1);

    shutdown_result = STATUS_OK;
    assert(runtime_service() == STATUS_OK);
    assert(shutdown_calls == 2u);
    assert(shutdown_pending == 0);

    /* A completed shutdown must not be invoked again by the service loop. */
    assert(runtime_service() == STATUS_OK);
    assert(shutdown_calls == 2u);
}

static void test_shutdown_errors_are_not_hidden(void)
{
    shutdown_pending = 1;
    shutdown_result = STATUS_NOT_PERMITTED;

    assert(runtime_service() == STATUS_NOT_PERMITTED);
    assert(shutdown_calls == 3u);
    assert(shutdown_pending == 1);
}

int main(void)
{
    test_running_or_stopped_is_a_noop();
    test_deferred_shutdown_is_retried_until_complete();
    test_shutdown_errors_are_not_hidden();
    puts("runtime shutdown service tests: PASS");
    return 0;
}
