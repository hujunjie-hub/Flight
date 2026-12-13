#include "mavlink/mavlink_position.h"
#include <math.h>

static const double radians_per_degree = 0.017453292519943295;

static bool attitude_valid(const NavigationSnapshot *nav)
{
    const float *q = nav->core.q_nb_wxyz;
    const float norm = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    return (nav->core.valid_mask & NAV_VALID_ATTITUDE) &&
        isfinite(norm) && fabsf(norm - 1.0f) <= 0.01f;
}

static float attitude_yaw(const float *q)
{
    return atan2f(2.0f*(q[0]*q[3] + q[1]*q[2]), 1.0f - 2.0f*(q[2]*q[2] + q[3]*q[3]));
}

bool mavlink_attitude(uint8_t *payload, const NavigationSnapshot *nav)
{
    if (!attitude_valid(nav))
        return false;
    const float *q = nav->core.q_nb_wxyz;
    const float pitch_sine = 2.0f*(q[0]*q[2] - q[3]*q[1]);
    wire_u32(payload, (uint32_t)(nav->header.timestamp_sample_us / 1000u));
    wire_float(payload + 4, atan2f(2.0f*(q[0]*q[1] + q[2]*q[3]),
                                  1.0f - 2.0f*(q[1]*q[1] + q[2]*q[2])));
    wire_float(payload + 8, asinf(fmaxf(-1.0f, fminf(1.0f, pitch_sine))));
    wire_float(payload + 12, attitude_yaw(q));
    for (unsigned axis = 0u; axis < 3u; ++axis) {
        const float rate = nav->core.body_rate_frd_radps[axis];
        wire_float(payload + 16u + 4u*axis,
                   (nav->core.valid_mask & NAV_VALID_BODY_RATE) && isfinite(rate) ? rate : NAN);
    }
    return true;
}

bool mavlink_local_scale(const NavigationOriginSnapshot *origin, double *north, double *east)
{
    if (!isfinite(origin->latitude_deg) || fabs(origin->latitude_deg) >= 90.0 ||
        !isfinite(origin->longitude_deg) || fabs(origin->longitude_deg) > 180.0 ||
        !isfinite(origin->ellipsoid_height_m) || fabs(origin->ellipsoid_height_m) >= 100000.0)
        return false;
    const double latitude = origin->latitude_deg * radians_per_degree;
    const double sine = sin(latitude);
    const double e2 = 0.0066943799901413165;
    const double q = 1.0 - e2 * sine * sine;
    const double prime = 6378137.0 / sqrt(q);
    *north = radians_per_degree * (prime * (1.0 - e2) / q + origin->ellipsoid_height_m);
    *east = radians_per_degree * (prime + origin->ellipsoid_height_m) * cos(latitude);
    return *east > 1.0;
}

static bool shared_frame(const NavigationSnapshot *nav, const NavigationOriginSnapshot *origin,
                         const ProductHomeTargetSnapshot *home, uint64_t now)
{
    return nav->origin_id && nav->state_epoch && origin->origin_id == nav->origin_id &&
        origin->state_epoch == nav->state_epoch && (origin->valid_mask & 3u) == 3u &&
        home->validity == PRODUCT_HOME_VALID && home->frame_id == FRAME_LOCAL_NED &&
        home->origin_id == nav->origin_id && home->state_epoch == nav->state_epoch &&
        home->captured_at_us <= now && home->home_expires_at_us > now;
}

static bool wire_coordinates(uint8_t *payload, const NavigationOriginSnapshot *origin,
                             const float ned[3], double geoid)
{
    double north_scale, east_scale;
    if (!mavlink_local_scale(origin, &north_scale, &east_scale) ||
        !isfinite(geoid) || fabs(geoid) > 200.0 || !isfinite(ned[2]) || fabsf(ned[2]) >= 100000.0f ||
        !isfinite(origin->local_radius_limit_m) || origin->local_radius_limit_m <= 0.0f ||
        !isfinite(ned[0]) || !isfinite(ned[1]) || hypot(ned[0], ned[1]) > origin->local_radius_limit_m)
        return false;
    const double latitude = origin->latitude_deg + ned[0] / north_scale;
    const double longitude = remainder(origin->longitude_deg + ned[1] / east_scale, 360.0);
    if (fabs(latitude) > 90.0)
        return false;
    wire_u32(payload, (uint32_t)(int32_t)lround(latitude * 1e7));
    wire_u32(payload + 4, (uint32_t)(int32_t)lround(longitude * 1e7));
    wire_u32(payload + 8, (uint32_t)(int32_t)lround((origin->ellipsoid_height_m - ned[2] - geoid) * 1000.0));
    return true;
}

static uint16_t heading_cdeg(const NavigationSnapshot *nav)
{
    if (!(nav->core.valid_mask & NAV_VALID_HEADING) || !attitude_valid(nav))
        return UINT16_MAX;
    const float yaw = attitude_yaw(nav->core.q_nb_wxyz);
    const long cdeg = lroundf(yaw * (float)(100.0 / radians_per_degree));
    return (uint16_t)((cdeg + 36000L) % 36000L);
}

bool mavlink_global_position(uint8_t *p, const NavigationSnapshot *nav,
                            const NavigationOriginSnapshot *origin,
                            const ProductHomeTargetSnapshot *home, uint64_t now, double geoid)
{
    const uint32_t required = NAV_VALID_HORIZONTAL_POSITION | NAV_VALID_VERTICAL_POSITION |
        NAV_VALID_HORIZONTAL_VELOCITY | NAV_VALID_VERTICAL_VELOCITY;
    if (!shared_frame(nav, origin, home, now) || (nav->core.valid_mask & required) != required ||
        !isfinite(home->position_ned_m[2]) || fabsf(home->position_ned_m[2]) >= 100000.0f ||
        !wire_coordinates(p + 4, origin, nav->core.position_ned_m, geoid))
        return false;
    for (unsigned axis = 0; axis < 3u; ++axis) {
        const double cms = nav->core.velocity_ned_mps[axis] * 100.0;
        if (!isfinite(cms) || cms < INT16_MIN || cms > INT16_MAX)
            return false;
        wire_u16(p + 20u + 2u*axis, (uint16_t)(int16_t)lround(cms));
    }
    wire_u32(p, (uint32_t)(nav->header.timestamp_sample_us / 1000u));
    wire_u32(p + 16, (uint32_t)(int32_t)lround((home->position_ned_m[2] - nav->core.position_ned_m[2]) * 1000.0));
    wire_u16(p + 26, heading_cdeg(nav));
    return true;
}

bool mavlink_home_position(uint8_t *p, const NavigationSnapshot *nav,
                          const NavigationOriginSnapshot *origin,
                          const ProductHomeTargetSnapshot *home, uint64_t now, double geoid)
{
    if (!shared_frame(nav, origin, home, now) || !wire_coordinates(p, origin, home->position_ned_m, geoid))
        return false;
    for (unsigned axis = 0; axis < 3u; ++axis)
        wire_float(p + 12u + 4u*axis, home->position_ned_m[axis]);
    /* Surface attitude and approach vector are unavailable. */
    for (unsigned offset = 24u; offset < 52u; offset += 4u)
        wire_float(p + offset, NAN);
    wire_u64(p + 52, home->captured_at_us);
    return true;
}
