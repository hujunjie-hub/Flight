#include "mavlink/mavlink_position.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static uint32_t u32(const uint8_t *p)
{
    return p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}

int main(void)
{
    uint8_t payload[FLIGHT_MAV_HOME_POSITION_LEN];
    NavigationOriginSnapshot origin = {
        .origin_id = 4, .state_epoch = 5, .valid_mask = 7, .latitude_deg = 30.0,
        .longitude_deg = 179.9999, .ellipsoid_height_m = 150, .local_radius_limit_m = 200
    };
    ProductHomeTargetSnapshot home = {
        .home_id = 1, .origin_id = 4, .state_epoch = 5, .frame_id = FRAME_LOCAL_NED,
        .validity = PRODUCT_HOME_VALID, .captured_at_us = 120u, .home_expires_at_us = 10000000u,
        .position_ned_m = {0, 0, 2}
    };
    NavigationSnapshot nav = {
        .origin_id = 4, .state_epoch = 5, .header.timestamp_sample_us = 1200000u,
        .core = {
            .valid_mask = NAV_VALID_HORIZONTAL_POSITION | NAV_VALID_VERTICAL_POSITION |
                          NAV_VALID_HORIZONTAL_VELOCITY | NAV_VALID_VERTICAL_VELOCITY |
                          NAV_VALID_HEADING | NAV_VALID_ATTITUDE,
            .position_ned_m = {0, 50, -10}, .velocity_ned_mps = {1.25f, -2.0f, 0.5f},
            .q_nb_wxyz = {0.70710678f, 0.0f, 0.0f, -0.70710678f}
        }
    };
    assert(mavlink_global_position(payload, &nav, &origin, &home, 1200000u, 30));
    assert(u32(payload) == 1200u && u32(payload + 4) == 300000000u);
    assert((int32_t)u32(payload + 8) < -1799990000);
    assert(u32(payload + 12) == 130000u && u32(payload + 16) == 12000u);
    assert(payload[20] == 125u && (int16_t)(payload[22] | payload[23] << 8) == -200);
    assert((payload[26] | payload[27] << 8) == 27000);
    assert(mavlink_attitude(payload, &nav));
    assert(u32(payload) == 1200u && wire_read_float(payload + 4) == 0.0f);
    assert(wire_read_float(payload + 8) == 0.0f &&
           fabsf(wire_read_float(payload + 12) + 1.57079633f) < 1e-5f);
    assert(isnan(wire_read_float(payload + 16)));
    nav.core.valid_mask |= NAV_VALID_BODY_RATE;
    nav.core.body_rate_frd_radps[0] = 0.2f;
    assert(mavlink_attitude(payload, &nav) && wire_read_float(payload + 16) == 0.2f);
    nav.core.q_nb_wxyz[0] = NAN;
    assert(!mavlink_attitude(payload, &nav));
    nav.core.q_nb_wxyz[0] = 0.70710678f;
    nav.core.valid_mask &= ~NAV_VALID_HEADING;
    assert(mavlink_global_position(payload, &nav, &origin, &home, 1200000u, 30));
    assert(payload[26] == 255u && payload[27] == 255u);
    assert(mavlink_home_position(payload, &nav, &origin, &home, 1200000u, 30));
    assert(u32(payload + 8) == 118000u && wire_read_float(payload + 20) == 2.0f);
    assert(isnan(wire_read_float(payload + 24)) && u32(payload + 52) == 120u);
    assert(!mavlink_global_position(payload, &nav, &origin, &home, 1200000u, NAN));
    assert(!mavlink_global_position(payload, &nav, &origin, &home, home.home_expires_at_us, 30));
    ++origin.state_epoch;
    assert(!mavlink_home_position(payload, &nav, &origin, &home, 1200000u, 30));
    --origin.state_epoch;
    nav.core.velocity_ned_mps[0] = NAN;
    assert(!mavlink_global_position(payload, &nav, &origin, &home, 1200000u, 30));
    puts("MAVLink global/Home position encoding, antimeridian and rejection cases: PASS");
}
