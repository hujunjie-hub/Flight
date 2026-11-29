/*
 * Runtime diagnostics and bench-only console commands.
 *
 * Shell presentation is deliberately kept out of the runtime lifecycle
 * coordinator. Bench parameter writes remain restricted to the inhibited
 * output policy and writable controller tuning parameters.
 */
#include "runtime_internal.h"
#include "output_guard/actuator_guard.h"
#include "parameter_store.h"

#include <finsh.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#ifdef FLIGHT_BENCH_TUNING
#include "task_config.h"
#if defined(FINSH_THREAD_PRIORITY) && FINSH_THREAD_PRIORITY <= TASK_MPC_PRIORITY
#error "The bench console must run below the control owners"
#endif
#endif

static void flight_status(void) {
  RuntimeStats s; runtime_get_stats(&s);
  rt_kprintf("runtime=%u provisional=%u imu=%u reject=%u nav=%u ctl=%u reject=%u plan=%u mpc=%u\n",
      s.started,s.provisional_parameters,s.imu_batches,s.imu_rejected,s.nav_updates,
      s.control_updates,s.control_rejected,s.planning_updates,s.mpc_updates);
  rt_kprintf("status nav=%d ctl=%d plan=%d queue_overrun=%u M7=%u (output inhibited)\n",
      s.navigation_status,s.control_status,s.planning_status,s.queue_overruns,(unsigned)actuator_guard_state());
}
MSH_CMD_EXPORT(flight_status, Flight pipeline diagnostics);

#ifdef FLIGHT_BENCH_TUNING
static bool bench_parameter_writable(unsigned index)
{
    return parameter_store_writable(index) &&
           strncmp(parameter_store_name(index), "CTL_", 4u) == 0;
}

static bool set_bench_parameter(unsigned index, float value)
{
    return runtime_running() && runtime_bench_inhibit_active() &&
           bench_parameter_writable(index) && parameter_store_set(index, value);
}

static void print_bench_parameter(unsigned index)
{
    const float value = parameter_store_value(index);
    const double magnitude = fabs((double)value);
    if (magnitude >= UINT32_MAX)
    {
        rt_kprintf("%s outside display range\n", parameter_store_name(index));
        return;
    }
    const unsigned whole = (unsigned)magnitude;
    const unsigned fractional = (unsigned)((magnitude - whole) * 1000000.0 + 0.5);
    rt_kprintf("%s %s%u.%06u%s\n", parameter_store_name(index), value < 0 ? "-" : "",
               whole + fractional / 1000000u, fractional % 1000000u,
               bench_parameter_writable(index) ? "" : " (read only)");
}

static int flight_param(int argc, char **argv)
{
    if (!runtime_running())
    {
        rt_kprintf("Flight runtime is not ready.\n");
        return -RT_ERROR;
    }
    if (argc == 1)
    {
        for (unsigned index = 0; index < parameter_store_count(); ++index)
        {
            if (bench_parameter_writable(index))
            {
                print_bench_parameter(index);
                rt_thread_mdelay(5);
            }
        }
        return RT_EOK;
    }
    const int index = parameter_store_find(argv[1]);
    if (argc > 3 || index < 0)
    {
        rt_kprintf("flight_param [NAME [VALUE]]\n");
        return -RT_EINVAL;
    }
    if (argc == 3)
    {
        char *end;
        const float value = strtof(argv[2], &end);
        if (end == argv[2] || *end || !set_bench_parameter((unsigned)index, value))
        {
            rt_kprintf("Parameter unchanged. Check the range and bench state.\n");
            print_bench_parameter((unsigned)index);
            return -RT_ERROR;
        }
    }
    print_bench_parameter((unsigned)index);
    return RT_EOK;
}
MSH_CMD_EXPORT(flight_param, Read or adjust controller parameters for this bench session);
#endif

#if defined(FINSH_USING_MSH) && (defined(FLIGHT_LOGGER_ENABLE) || defined(FLIGHT_NOR_LOG_ENABLE))
#include <finsh.h>
static int flight_storage(int argc, char **argv)
{
    RuntimeStats stats;
    (void)argc;
    (void)argv;
    runtime_get_stats(&stats);
    rt_kprintf("SD recording=%u event_drops=%u write_errors=%u\n",
               stats.sd_recording, stats.log_event_drops, stats.sd_write_errors);
    rt_kprintf("NOR recording=%u critical_drops=%u io_errors=%u\n",
               stats.nor_recording, stats.critical_event_drops, stats.nor_io_errors);
    return RT_EOK;
}
MSH_CMD_EXPORT(flight_storage, Show SD and NOR recording status);
#endif

