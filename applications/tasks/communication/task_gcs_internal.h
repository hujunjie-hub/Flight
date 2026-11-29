#ifndef TASK_GCS_INTERNAL_H
#define TASK_GCS_INTERNAL_H

#include <stdint.h>

/* Outbound telemetry serializers. Called only by the communication task. */
void comm_gcs_publish_event_telemetry(void);
void comm_gcs_publish_flight_status(uint64_t now_us);
void comm_gcs_publish_standard_navigation(uint64_t now_us);
void comm_gcs_publish_standard_status(uint64_t now_us);
#ifndef FLIGHT_SIM_LINK
void comm_gcs_publish_raw_gps(uint64_t now_us);
#endif

#endif /* TASK_GCS_INTERNAL_H */
