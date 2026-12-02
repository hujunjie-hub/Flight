#ifndef FLIGHT_KF_GINS_AIDING_POLICY_HPP
#define FLIGHT_KF_GINS_AIDING_POLICY_HPP

#include "contract_checks/algorithm_checks.h"

namespace ins {

constexpr uint64_t kBufferedImuPropagationAgeUs = 16000u;

/* The native FIFO can hold valid propagation input after its live lease has
 * expired. Only the local propagation check gets the bounded catch-up window. */
inline bool bufferedImuPropagationHeader(const ContractHeader &input,
                                         uint64_t now, ContractHeader &check) {
    if (input.message_type != MSG_IMU_SAMPLE || input.source_id != SOURCE_IMU ||
        input.source_clock_domain_id != 0u || input.source_mapping_epoch != 0u ||
        (input.timestamp_quality != TIMESTAMP_QUALITY_HARDWARE_CAPTURED &&
         input.timestamp_quality != TIMESTAMP_QUALITY_SENSOR_MODEL_CORRECTED) ||
        input.timestamp_sample_us > UINT64_MAX - kBufferedImuPropagationAgeUs ||
        input.valid_until_us != input.timestamp_sample_us + IMU_EVENT_VALIDITY_US ||
        now < input.valid_until_us || now >= input.timestamp_sample_us + kBufferedImuPropagationAgeUs)
        return false;
    check = input;
    check.valid_until_us = input.timestamp_sample_us + kBufferedImuPropagationAgeUs;
    return header_valid(&check, now);
}

/* A usable-to-usable transition can occur while a receiver epoch is in flight.
 * The delayed epoch keeps the more conservative of the two usable policies.
 * An isolation transition never transfers authority from an old policy. */
inline bool permitsDelayedGnss(const SensorUsePolicy &current,
                              const SensorUsePolicy &previous,
                              const ContractHeader &sample, uint64_t now) {
    return previous.policy_epoch != 0u &&
           current.use_state != SENSOR_USE_REJECT && previous.use_state != SENSOR_USE_REJECT &&
           same_clock(&current.header, &sample) && same_clock(&previous.header, &sample) &&
           now < current.header.valid_until_us && now < current.policy_expires_at_us &&
           now < previous.header.valid_until_us && now < previous.policy_expires_at_us &&
           previous.effective_time_us <= sample.timestamp_sample_us &&
           sample.timestamp_sample_us < current.effective_time_us;
}

} // namespace ins

#endif
