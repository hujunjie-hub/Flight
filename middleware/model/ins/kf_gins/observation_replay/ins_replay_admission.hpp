/*
 * M3 replay admission span bound.
 *
 * Owner: Agent B.  Authority: spec 05 §5.3 (replay budget and admission) and
 * spec 07 §6.4 (fixed history).  CR: M3 replay admission bound
 * (build/validation/m3fusion-20261128, H723-BMP-GNSS-ADMISSION-20261129).
 *
 * A replay job must start from a checkpoint no older than the retained span
 * because a commit invalidates every checkpoint in (base, commit_time]; a late
 * observation that can only start from an older checkpoint would ratchet the
 * span past the 60 ms job deadline.  The span is measured from the live state
 * time, so the admission predicate is
 *   reject  <=>  checkpoint.sample_time_us < replayHorizonStartUs(state_time)
 *
 * Production default 80 ms: spec 05 §5.3 numeric admission example bounds the
 * replay window at <= 88 ms for a native (20 ms max age) observation -- 20 ms
 * admission age + 8 ms oldest checkpoint + 60 ms job window.  A measured replay
 * step costs ~29-63 us against a 400 us / 5 ms supply (80 us/ms), so an 80 ms
 * span (~80 steps, ~2.4-5 ms CPU) fits the 60 ms job deadline.  Longer spans
 * are refused fail-closed instead of burning the replay budget.
 *
 * FLIGHT_M3_BENCH_ALL_AIDING (bench-only four-source full-rate profile) needs
 * 220 ms: the UM982 mapped observation epoch is inherently up to ~130 ms
 * behind its arrival (receiver Output Delay + serial transfer, spec 05 §11 /
 * CR-GNSS-TIME-01), and the replay base may additionally sit one covariance
 * extraction boundary behind the live state (up to kCovarianceDecimationSteps x
 * kImuDtMaxUs = 22 ms).  At 140 ms the checkpoint search start of such an
 * observation fell behind the horizon on the bench and every job was span
 * rejected (H723 2026-11-29: update_span_rejects=106 -> replay_deadline=23 ->
 * admitted GNSS observations discarded at the deadline), even though the
 * observation was already admitted.  220 ms > 130 ms + 22 ms + margin, and it
 * still fits the deeper 256-slot bench IMU history; the 60 ms wall-clock job
 * deadline keeps bounding the actual replay work.  The production profile is
 * unchanged at 80 ms.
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
