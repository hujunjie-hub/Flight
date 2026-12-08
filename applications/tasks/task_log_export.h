#ifndef TASK_LOG_EXPORT_H
#define TASK_LOG_EXPORT_H

#include "mavlink/mavlink_log.h"

#if defined(FLIGHT_GCS_SIGNING_ENABLED) && defined(FLIGHT_LOGGER_ENABLE)
typedef struct {
    FlightLogRequest request;
    uint32_t generation, session, catalog_epoch;
    uint8_t message;
} LogExportInput;

typedef struct {
    uint32_t generation;
    uint8_t message, crc, length;
    uint8_t data[FLIGHT_LOG_DATA_LEN];
} LogExportReply;

void log_export_reset(void);
bool log_export_receive(uint8_t id, const uint8_t *payload, uint32_t session);
void log_export_publish(void);
bool log_export_permitted(void);
bool log_export_worker_input(LogExportInput *input, bool *reply_pending);
bool log_export_worker_reply(const LogExportReply *reply);
bool log_export_worker_step(uint32_t active_directory);
void log_export_worker_close(void);
#endif
#endif
