#include <assert.h>
#include <stdio.h>

#define FLIGHT_DRIVER_CODEC_TEST 1
#include "../../sensor_device/barometer/bmp585.c"
#include "contract_checks/algorithm_checks.h"

int main(void)
{
    const uint32_t tick_hz = 1000000u;
    uint64_t capture;
    uint16_t uncertainty;
    assert(bmp585_bracket_capture_tick(10000u, 8200u, tick_hz, 8u, &capture, &uncertainty));
    assert(capture == 9100u && uncertainty == 950u);
    assert(!bmp585_bracket_capture_tick(10000u, 1999u, tick_hz, 8u, &capture, &uncertainty));
    assert(!bmp585_bracket_capture_tick(10000u, 10000u, tick_hz, 8u, &capture, &uncertainty));
    assert(bmp585_bracket_capture_tick((1ULL << 32) + 500u, UINT32_MAX - 499u, tick_hz, 8u,
                                      &capture, &uncertainty));
    assert(capture == (1ULL << 32) && uncertainty == 550u);

    assert(bmp585_bracket_capture_tick(20000u, 6000u, tick_hz, 16u, &capture, &uncertainty));
    assert(capture == 13000u && uncertainty == 7050u);
    assert(!bmp585_bracket_capture_tick(20000u, 3999u, tick_hz, 16u, &capture, &uncertainty));

    ContractHeader stamp = {
        .schema_major = CONTRACT_SCHEMA_MAJOR,
        .schema_minor = CONTRACT_SCHEMA_MINOR,
        .profile_id = PRODUCT_PROFILE_ID,
        .boot_id = 1u,
        .clock_domain_id = CLOCK_DOMAIN_FCU_MONOTONIC,
        .validity_flags = VALIDITY_PAYLOAD_VALID | VALIDITY_TIME_VALID,
        .timestamp_sample_us = 1000u,
        .timestamp_publish_us = 2000u,
        .valid_until_us = 21000u,
        .source_id = SOURCE_BARO,
        .timestamp_quality = TIMESTAMP_QUALITY_RECEIVE_TIME_ESTIMATED,
        .event_time_uncertainty_us = 950u,
        .timestamp_flags = TIMESTAMP_FLAG_UNCERTAINTY_BOUNDED
    };
    assert(!header_valid(&stamp, 3000u));
    stamp.timestamp_flags |= TIMESTAMP_FLAG_EVENT_BRACKETED;
    assert(header_valid(&stamp, 3000u));
    assert(!header_valid(&stamp, 21000u));
    stamp.event_time_uncertainty_us = BARO_BRACKET_MAX_UNCERTAINTY_US + 1;
    assert(!header_valid(&stamp, 3000u));
    stamp.event_time_uncertainty_us = 950u;
    stamp.source_id = SOURCE_MAG;
    assert(!header_valid(&stamp, 3000u));
    puts("PASS: bounded BMP585 timing, timer wrap, expiry and source-specific acceptance");
    return 0;
}
