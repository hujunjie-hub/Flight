/*
 * Copyright (c) 2006-2026, RT-Thread Development Team
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * Change Logs:
 * Date           Author       Notes
 * 2019-03-05     whj4674672   first version
 */

#include <rtthread.h>
#ifdef FLIGHT_RUNTIME_ENABLE
#include "runtime.h"
#define LOG_TAG "main"
#include <ulog.h>
#endif

int main(void)
{
#ifdef FLIGHT_RUNTIME_ENABLE
    if (runtime_start() != RT_EOK)
        LOG_E("Flight runtime initialization failed; output inhibited.");
#endif
    /* The main thread is the non-owner shutdown coordinator. If a managed
     * task requests stop, Task Manager rejects self-join and leaves Runtime in
     * STOPPING; this thread retries teardown after that task has returned.
     * It also retries any resource Close/Detach that failed during rollback. */
    while (1)
    {
#ifdef FLIGHT_RUNTIME_ENABLE
        (void)runtime_service();
#endif
        rt_thread_mdelay(1000);
    }

    return RT_EOK;
}
