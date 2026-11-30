#include "rate_adrc.h"

#include <math.h>

float rate_adrc_torque(RateAdrc *observer, float measured_rate, float inertia,
                      float bandwidth_radps, float correction_limit_nm, float dt,
                      int reset)
{
    if (reset) {
        observer->rate = measured_rate;
        observer->disturbance_nm = 0.0f;
        observer->previous_torque_nm = 0.0f;
        return 0.0f;
    }
    /* Linear ESO for rate_dot = (modeled achieved torque + disturbance) / J. */
    const float innovation = measured_rate - observer->rate;
    const float next_rate = observer->rate + dt * (
        (observer->previous_torque_nm + observer->disturbance_nm) / inertia +
        2.0f * bandwidth_radps * innovation);
    const float disturbance = observer->disturbance_nm + dt * inertia *
        bandwidth_radps * bandwidth_radps * innovation;
    if (!isfinite(next_rate) || !isfinite(disturbance)) {
        observer->rate = measured_rate;
        observer->disturbance_nm = 0.0f;
        observer->previous_torque_nm = 0.0f;
        return 0.0f;
    }
    observer->rate = next_rate;
    observer->disturbance_nm = fmaxf(-correction_limit_nm,
                                    fminf(correction_limit_nm, disturbance));
    return -observer->disturbance_nm;
}
