#ifndef TASK_SENSOR_METRICS_H
#define TASK_SENSOR_METRICS_H

#include "runtime.h"
#include "sample_normalization/sensor_sample.h"

void task_sensor_metrics_reset(void);
void task_sensor_metrics_imu(const ImuSample *sample);
void task_sensor_metrics_measurement(const SensorMeasurement *measurement,
                                     const NavigationSnapshot *navigation,
                                     uint64_t now_us);
void task_sensor_metrics_publish(const NavigationSnapshot *navigation,
                                 uint64_t now_us);

#endif /* TASK_SENSOR_METRICS_H */
