/*
 * M3 replay admission span bound.
 *
 * Owner: Agent B.  Authority: spec 05 §5.3 (replay budget and admission) and
 * spec 07 §4 (fixed history).  CR: M3 replay admission bound
 * (build/validation/m3fusion-20261128, H723-BMP-GNSS-ADMISSION-20261129).
 *
 * Admit checkpoints within the configured span of the live state time.
 * The full-rate history accommodates receiver output and transport latency
 * plus checkpoint spacing. The compact history uses a shorter span. The
 * arrival-based job deadline is enforced separately from this age limit.
 */
#ifndef INS_REPLAY_ADMISSION_HPP
#define INS_REPLAY_ADMISSION_HPP

#include <cstdint>

#include "backend_adapter/kf_gins_adapter.hpp"
#include "observation_replay/ins_replay.hpp"

namespace ins {

#if defined(FLIGHT_M3_BENCH_ALL_AIDING) || defined(FLIGHT_M3_FULL_RATE_AIDING)
constexpr std::uint64_t kMaxReplaySpanUs = 240000u;
#else
constexpr std::uint64_t kMaxReplaySpanUs = 80000u;
#endif

/* Oldest checkpoint time allowed to start a replay job for 'state_time_us'. */
constexpr std::uint64_t replayHorizonStartUs(std::uint64_t state_time_us,
                                             std::uint64_t max_span_us = kMaxReplaySpanUs) {
    return state_time_us > max_span_us ? state_time_us - max_span_us : 0u;
}

/* The admitted span must fit the retained IMU history (the adapter guarantees
 * kImuDtMinUs <= dt), otherwise the checkpoint search start could fall out of
 * the ring before the job can reach the target boundary. */
static_assert(static_cast<double>(kMaxReplaySpanUs) <
                  static_cast<double>(kImuSlots - 1u) * kfg::kImuDtMinUs,
              "Replay span must fit retained IMU history");

} // namespace ins

#endif // INS_REPLAY_ADMISSION_HPP
