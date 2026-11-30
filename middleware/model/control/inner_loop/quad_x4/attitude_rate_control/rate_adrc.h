#ifndef FLIGHT_RATE_ADRC_H
#define FLIGHT_RATE_ADRC_H

typedef struct {
    float rate;
    float disturbance_nm;
    float previous_torque_nm;
} RateAdrc;

float rate_adrc_torque(RateAdrc *observer, float measured_rate, float inertia,
                      float bandwidth_radps, float correction_limit_nm, float dt,
                      int reset);

#endif
