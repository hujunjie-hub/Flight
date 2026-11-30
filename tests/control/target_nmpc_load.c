/* Executes the real solver at the worker cadence on a fixed synthetic case.
 * Commands are discarded. No synthetic authority enters the Flight runtime. */
#include "nmpc_fixture.h"
#include "runtime_internal.h"

enum { RUNS, FEASIBLE, DEADLINES, FAILED, MAX_US, LAST_US, TOTAL_US, COUNT };
volatile uint32_t flight_nmpc_load_probe[COUNT];
static NmpcFixture fixture;
static int initialized;

void flight_bench_nmpc_tick(void)
{
    if (!runtime_bench_inhibit_active())
        return;
    if (!initialized) {
        if (nmpc_fixture_init(&fixture) != STATUS_OK)
            return;
        initialized = 1;
    }
    static const float target[][2] = {{2.0f, -1.5f}, {-1.8f, -1.2f}, {1.0f, 2.0f}};
    const unsigned index = flight_nmpc_load_probe[RUNS] % (sizeof(target) / sizeof(target[0]));
    nmpc_fixture_reference(&fixture, target[index][0], target[index][1]);

    uint64_t start, end;
    NmpcResult solution = {0};
    const float previous[3] = {0};
    if (clock_now_us(&start) != STATUS_OK)
        return;
    runtime_set_mpc_replay_window(start + NMPC_DEADLINE_US);
    const Status status = nmpc_plan(&fixture.input, &fixture.config.payload, previous,
                                   start + NMPC_DEADLINE_US, &solution);
    runtime_set_mpc_replay_window(0u);
    if (clock_now_us(&end) != STATUS_OK || end < start)
        return;
    const uint32_t elapsed = (uint32_t)(end - start);
    const unsigned bucket = status == STATUS_DEADLINE_MISSED || elapsed >= NMPC_DEADLINE_US ? DEADLINES :
                            status == STATUS_OK ? FEASIBLE : FAILED;
    ++flight_nmpc_load_probe[bucket];
    if (elapsed > flight_nmpc_load_probe[MAX_US])
        flight_nmpc_load_probe[MAX_US] = elapsed;
    flight_nmpc_load_probe[LAST_US] = elapsed;
    flight_nmpc_load_probe[TOTAL_US] += elapsed;
    ++flight_nmpc_load_probe[RUNS];
}
