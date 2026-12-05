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
#ifdef FLIGHT_GCS_SIGNING_ENABLED
#include "runtime_internal.h"
#endif
#define LOG_TAG "main"
#include <ulog.h>
#endif

#if defined(FLIGHT_BENCH_CPU_PROBE)
void flight_bench_cpu_install(void);
#endif
#if defined(FLIGHT_RUNTIME_TARGET_VALIDATION) && defined(FLIGHT_BENCH_CLOSED_LOOP)
void flight_lifecycle_debug_service(void);
#endif
#if defined(FLIGHT_RUNTIME_TARGET_VALIDATION) && defined(FLIGHT_NOR_LOG_ENABLE) && \
    !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_BENCH_CLOSED_LOOP)
void flight_calibration_debug_service(void);
#endif

int main(void)
{
#if defined(FLIGHT_BENCH_CPU_PROBE)
    /* Install the bench CPU accounting hooks before any task exists so every
     * scheduler slice and interrupt is attributed. */
    flight_bench_cpu_install();
#endif
#ifdef FLIGHT_RUNTIME_ENABLE
#ifdef FLIGHT_GCS_SIGNING_ENABLED
    if (!runtime_gcs_provision_load())
        LOG_W("Ground signing credential unavailable.");
#endif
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
#if defined(FLIGHT_RUNTIME_TARGET_VALIDATION) && defined(FLIGHT_BENCH_CLOSED_LOOP)
        flight_lifecycle_debug_service();
#endif
#if defined(FLIGHT_RUNTIME_TARGET_VALIDATION) && defined(FLIGHT_NOR_LOG_ENABLE) && \
    !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_BENCH_CLOSED_LOOP)
        flight_calibration_debug_service();
#endif
        rt_thread_mdelay(1000);
    }

    return RT_EOK;
}
