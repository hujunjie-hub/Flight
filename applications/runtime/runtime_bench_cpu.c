/* Bench-only CPU measurement. Account idle on scheduler transitions because
 * two successive idle-hook calls can enclose an arbitrary busy interval. */
#include <rtthread.h>
#include <stdbool.h>

#ifdef FLIGHT_BENCH_CPU_PROBE

volatile uint64_t flight_bench_idle_cycles;
volatile uint64_t flight_bench_cpu_isr_cycles;
volatile uint64_t flight_bench_idle_isr_cycles;
volatile uint32_t flight_bench_idle_calls;
/* Missed jobs, latest wall/runner cycles, maximum wall/runner/off-CPU cycles,
 * and deadline misses that included time off the worker thread. */
volatile uint32_t flight_bench_mpc_preemption[7];

static rt_thread_t idle_owner;
static uint32_t idle_started;
static uint32_t irq_started;
static uint32_t irq_depth;
static rt_thread_t mpc_owner;
static uint32_t mpc_job_start;
static uint32_t mpc_run_start;
static uint32_t mpc_run_cycles;
static bool mpc_job_active;

static inline uint32_t bench_cycles(void)
{
    return *(volatile uint32_t *)0xE0001004u; /* DWT CYCCNT */
}

static void bench_switch(rt_thread_t from, rt_thread_t to)
{
    if (from == idle_owner) {
        flight_bench_idle_cycles += (uint32_t)(bench_cycles() - idle_started);
        ++flight_bench_idle_calls;
    } else if (to == idle_owner) {
        idle_started = bench_cycles();
    }
    if (mpc_job_active) {
        if (from == mpc_owner)
            mpc_run_cycles += bench_cycles() - mpc_run_start;
        else if (to == mpc_owner)
            mpc_run_start = bench_cycles();
    }
}

void flight_bench_mpc_begin(void)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    mpc_owner = rt_thread_self();
    mpc_run_cycles = 0u;
    mpc_job_start = mpc_run_start = bench_cycles();
    mpc_job_active = true;
    rt_hw_interrupt_enable(level);
}

void flight_bench_mpc_end(bool missed)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    const uint32_t now = bench_cycles();
    const uint32_t run = mpc_run_cycles + (now - mpc_run_start);
    const uint32_t wall = now - mpc_job_start;
    mpc_job_active = false;
    rt_hw_interrupt_enable(level);
    if (!missed)
        return;
    const uint32_t off_cpu = wall >= run ? wall - run : 0u;
    ++flight_bench_mpc_preemption[0];
    flight_bench_mpc_preemption[1] = wall;
    flight_bench_mpc_preemption[2] = run;
    if (wall > flight_bench_mpc_preemption[3])
        flight_bench_mpc_preemption[3] = wall;
    if (run > flight_bench_mpc_preemption[4])
        flight_bench_mpc_preemption[4] = run;
    if (off_cpu > flight_bench_mpc_preemption[5])
        flight_bench_mpc_preemption[5] = off_cpu;
    if (off_cpu != 0u)
        ++flight_bench_mpc_preemption[6];
}

static void bench_isr_enter(void)
{
    if (irq_depth++ == 0u)
        irq_started = bench_cycles();
}

static void bench_isr_leave(void)
{
    if (--irq_depth == 0u) {
        const uint32_t elapsed = bench_cycles() - irq_started;
        flight_bench_cpu_isr_cycles += elapsed;
        if (rt_thread_self() == idle_owner)
            flight_bench_idle_isr_cycles += elapsed;
    }
}

void flight_bench_cpu_install(void)
{
    *(volatile uint32_t *)0xE000EDFCu |= 1u << 24; /* DEMCR.TRCENA */
    *(volatile uint32_t *)0xE0001000u |= 1u;       /* DWT.CYCCNTENA */
    idle_owner = rt_thread_idle_gethandler();
    rt_scheduler_sethook(bench_switch);
    rt_interrupt_enter_sethook(bench_isr_enter);
    rt_interrupt_leave_sethook(bench_isr_leave);
}
#else
void flight_bench_cpu_install(void)
{
}
#endif
