#ifndef FLIGHT_MAVLINK_POSITION_H
#define FLIGHT_MAVLINK_POSITION_H

#include "mavlink/mavlink_frame.h"
#include "messages/common_messages.h"

enum {
    FLIGHT_MAV_ATTITUDE = 30, FLIGHT_MAV_ATTITUDE_CRC = 39,
    FLIGHT_MAV_ATTITUDE_LEN = 28,
    FLIGHT_MAV_GLOBAL_POSITION = 33, FLIGHT_MAV_GLOBAL_POSITION_CRC = 104,
    FLIGHT_MAV_GLOBAL_POSITION_LEN = 28,
    FLIGHT_MAV_HOME_POSITION = 242, FLIGHT_MAV_HOME_POSITION_CRC = 104,
    FLIGHT_MAV_HOME_POSITION_LEN = 60
};

bool mavlink_attitude(uint8_t *payload, const NavigationSnapshot *nav);
/* The local tangent-plane scale also defines conversion of uploaded waypoints. */
bool mavlink_local_scale(const NavigationOriginSnapshot *origin, double *north, double *east);
bool mavlink_global_position(uint8_t *payload, const NavigationSnapshot *nav,
                            const NavigationOriginSnapshot *origin,
                            const ProductHomeTargetSnapshot *home, uint64_t now, double geoid);
bool mavlink_home_position(uint8_t *payload, const NavigationSnapshot *nav,
                          const NavigationOriginSnapshot *origin,
                          const ProductHomeTargetSnapshot *home, uint64_t now, double geoid);

#endif
