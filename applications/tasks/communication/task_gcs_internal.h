#ifndef TASK_GCS_INTERNAL_H
#define TASK_GCS_INTERNAL_H

#include <stdint.h>
#include <stdbool.h>

#ifdef FLIGHT_GCS_SIGNING_ENABLED
bool comm_gcs_signed_receive(uint8_t id, const uint8_t *payload, uint8_t system, uint8_t component,
                             uint32_t session);
void comm_gcs_signed_poll(uint64_t now_us);
void comm_gcs_signed_publish_mission(uint64_t now_us);
void comm_gcs_signed_reset(void);
#endif

/* Outbound telemetry serializers. Called only by the communication task. */
void comm_gcs_reset_telemetry(void);
void comm_gcs_publish_event_telemetry(void);
void comm_gcs_publish_flight_status(uint64_t now_us);
void comm_gcs_publish_standard_navigation(uint64_t now_us);
bool comm_gcs_publish_magnetometer(void);
/* The periodic report includes HEARTBEAT, CURRENT_MODE and battery data.
 * A SYS_STATUS request sends that message only. */
void comm_gcs_publish_standard_status(uint64_t now_us, bool periodic);
bool comm_gcs_publish_current_mode(uint8_t flight_mode);
bool comm_gcs_publish_geographic(bool home_message);
#ifndef FLIGHT_SIM_LINK
void comm_gcs_publish_raw_gps(uint64_t now_us);
#endif

#endif /* TASK_GCS_INTERNAL_H */
