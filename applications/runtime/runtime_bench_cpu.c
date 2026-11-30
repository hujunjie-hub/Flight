/*
 * Bench acceptance CPU accounting (FLIGHT_BENCH_CPU_PROBE only).
 *
 * The scheduler switch hook attributes every cycle slice to the priority that
 * owned the CPU; the interrupt enter/leave hooks then subtract ISR time, so
 * per-thread, per-ISR and idle load are separable without halting the target.
 * This file is only compiled into the bench acceptance image and is installed
 * from main() before the runtime starts.
 */
#include <rtthread.h>
#include <rtsched.h>

#ifdef FLIGHT_BENCH_CPU_PROBE

volatile unsigned long long cpu_probe_total_cycles;
volatile unsigned long long cpu_probe_thread_cycles[32];
volatile unsigned long long cpu_probe_isr_cycles[32];
volatile unsigned long long cpu_probe_isr_total_cycles;
volatile unsigned int cpu_probe_switches;

static unsigned int cpu_probe_last_cycles;
static unsigned int cpu_probe_last_priority;
static unsigned int cpu_probe_isr_enter_cycles;
static unsigned int cpu_probe_isr_priority;
static int cpu_probe_isr_depth;
static int cpu_probe_started;

static inline unsigned int cpu_probe_cycles(void)
{
    return *(volatile unsigned int *)0xE0001004u; /* DWT->CYCCNT */
}

static void cpu_probe_sched_hook(rt_thread_t from, rt_thread_t to)
{
    const unsigned int now = cpu_probe_cycles();

    if (!cpu_probe_started)
    {
        cpu_probe_started = 1;
        cpu_probe_last_cycles = now;
        cpu_probe_last_priority = from ? RT_SCHED_PRIV(from).current_priority : 31u;
        return;
    }
    {
        const unsigned int delta = now - cpu_probe_last_cycles;
        cpu_probe_total_cycles += delta;
        cpu_probe_thread_cycles[cpu_probe_last_priority & 31u] += delta;
        cpu_probe_last_cycles = now;
        cpu_probe_last_priority = to ? RT_SCHED_PRIV(to).current_priority : 31u;
        ++cpu_probe_switches;
    }
}

static void cpu_probe_isr_enter(void)
{
    if (cpu_probe_isr_depth++ == 0)
    {
        cpu_probe_isr_enter_cycles = cpu_probe_cycles();
        cpu_probe_isr_priority = cpu_probe_last_priority & 31u;
    }
}

static void cpu_probe_isr_leave(void)
{
    if (--cpu_probe_isr_depth == 0)
    {
        const unsigned int delta = cpu_probe_cycles() - cpu_probe_isr_enter_cycles;
        cpu_probe_isr_total_cycles += delta;
        cpu_probe_isr_cycles[cpu_probe_isr_priority & 31u] += delta;
    }
}

void flight_bench_cpu_install(void)
{
    /* Enable the DWT cycle counter before the runtime starts its tasks. */
    *(volatile unsigned int *)0xE000EDFCu |= 1u << 24; /* DEMCR.TRCENA */
    *(volatile unsigned int *)0xE0001000u |= 1u;       /* DWT.CYCCNTENA */
    rt_scheduler_sethook(cpu_probe_sched_hook);
    rt_interrupt_enter_sethook(cpu_probe_isr_enter);
    rt_interrupt_leave_sethook(cpu_probe_isr_leave);
    rt_kprintf("bench cpu probe: installed\n");
}

#else /* !FLIGHT_BENCH_CPU_PROBE */

void flight_bench_cpu_install(void)
{
}

#endif
