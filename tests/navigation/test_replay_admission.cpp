/*
 * M3 replay admission span bound tests.
 *
 * CR M3-REPLAY-ADMIT-02 (H723 bench H723-BMP-GNSS-ADMISSION-20261129): the
 * FLIGHT_M3_BENCH_ALL_AIDING profile feeds the mapped UM982 GNSS observation,
 * whose epoch is inherently up to ~130 ms behind the arrival (receiver Output
 * Delay + serial transfer) plus up to one covariance extraction boundary.  At
 * kMaxReplaySpanUs = 140 ms the checkpoint search start of such an observation
 * fell behind earliest_replay_checkpoint() on the bench, so every job was span
 * rejected (update_span_rejects=106 -> replay_deadline=23) and observations
 * that had already passed M3 admission were discarded at the deadline.
 *
 * run_host_tests.ps1 builds this file twice:
 *   - test_replay_admission        : production default, must stay fail-closed.
 *   - test_replay_admission_bench  : -DFLIGHT_M3_BENCH_ALL_AIDING, must admit
 *                                    150..190 ms old mapped observations.
 * Both variants also pin the compile-time relation between the span bound and
 * the retained IMU history.
 */

#include <cstdio>

#include "observation_replay/ins_replay_admission.hpp"

static int g_checks;
static int g_failures;

#define CHECK(cond)                                                                                \
    do {                                                                                           \
        ++g_checks;                                                                                \
        if (!(cond)) {                                                                             \
            ++g_failures;                                                                          \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);                            \
        }                                                                                          \
    } while (0)

static_assert(static_cast<double>(ins::kMaxReplaySpanUs) <
                  static_cast<double>(ins::kImuSlots - 1u) * kfg::kImuDtMinUs,
              "bench/production span bound must fit the retained IMU history");

#if defined(FLIGHT_M3_BENCH_ALL_AIDING)
static_assert(ins::kMaxReplaySpanUs == 240000u, "bench replay span bound changed");
static_assert(ins::kImuSlots == 256u, "bench IMU history size changed");
#else
static_assert(ins::kMaxReplaySpanUs == 80000u, "production replay span bound changed");
static_assert(ins::kImuSlots == 128u, "production IMU history size changed");
#endif

namespace {

constexpr std::uint64_t kStateTimeUs = 1000000u;
/* One covariance extraction boundary at the slowest accepted IMU cadence. */
constexpr std::uint64_t kCovExtractionUs =
    static_cast<std::uint64_t>(kfg::kCovarianceDecimationSteps) * 1100u;

void test_admission_horizon() {
    const std::uint64_t horizon = ins::replayHorizonStartUs(kStateTimeUs);
#if defined(FLIGHT_M3_BENCH_ALL_AIDING)
    /* Bench: 240 ms bound (fits the retained 256-slot IMU history). */
    CHECK(ins::kMaxReplaySpanUs == 240000u);
    CHECK(horizon == kStateTimeUs - 240000u);
    /* The bound covers the mapped UM982 age: receiver Output Delay + serial
     * (~130 ms) plus one covariance extraction boundary (22 ms at most). */
    CHECK(130000u + kCovExtractionUs <= ins::kMaxReplaySpanUs);
    /* 150..190 ms old mapped observations keep a usable checkpoint: the caller
     * rejection predicate (checkpoint < horizon) is false for them. */
    for (std::uint64_t age_us = 150000u; age_us <= 190000u; age_us += 10000u)
        CHECK((kStateTimeUs - age_us) >= horizon);
    CHECK((kStateTimeUs - 130000u) >= horizon);
    /* Beyond the bound the job is still refused fail-closed. */
    CHECK((kStateTimeUs - 241000u) < horizon);
    CHECK((kStateTimeUs - 260000u) < horizon);
#else
    /* Production: the 80 ms budget is unchanged. */
    CHECK(ins::kMaxReplaySpanUs == 80000u);
    CHECK(horizon == kStateTimeUs - 80000u);
    /* A 150..190 ms old mapped observation is still refused fail-closed. */
    for (std::uint64_t age_us = 150000u; age_us <= 190000u; age_us += 10000u)
        CHECK((kStateTimeUs - age_us) < horizon);
    /* Inside the budget the bound admits; at the horizon edge it still admits
     * (the caller rejects only checkpoint < horizon). */
    CHECK((kStateTimeUs - 79000u) >= horizon);
    CHECK((kStateTimeUs - 80000u) == horizon);
    CHECK((kStateTimeUs - 80001u) < horizon);
#endif
    /* A state time younger than the span has a zero horizon. */
    CHECK(ins::replayHorizonStartUs(50000u) == 0u);
    CHECK(ins::replayHorizonStartUs(50000u, 80000u) == 0u);
    /* Explicit override keeps the helper usable for both profiles. */
    CHECK(ins::replayHorizonStartUs(kStateTimeUs, 150000u) == kStateTimeUs - 150000u);
}

} // namespace

int main() {
#if defined(FLIGHT_M3_BENCH_ALL_AIDING)
    std::printf("M3 replay admission bound tests: bench profile (-DFLIGHT_M3_BENCH_ALL_AIDING)\n");
#else
    std::printf("M3 replay admission bound tests: production profile\n");
#endif
    test_admission_horizon();
    std::printf("test_replay_admission: %d checks, %d failures\n", g_checks, g_failures);
    return (g_failures == 0) ? 0 : 1;
}
