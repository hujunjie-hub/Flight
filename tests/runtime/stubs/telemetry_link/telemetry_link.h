#ifndef TEST_TELEMETRY_LINK_H
#define TEST_TELEMETRY_LINK_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    STATUS_OK = 0,
    STATUS_NOT_READY = 1,
    STATUS_INVALID_ARGUMENT = 2,
    STATUS_DEADLINE_MISSED = 3
} Status;

enum {
    PARAM_REQUEST_READ = 20,
    PARAM_REQUEST_LIST = 21,
    PARAM_SET = 23,
    MISSION_REQUEST_LIST = 43,
    MISSION_COUNT = 44,
    MISSION_CLEAR_ALL = 45,
    COMMAND_INT = 75,
    COMMAND_LONG = 76
};

typedef void (*TelemetryReceive)(uint8_t id, const uint8_t *payload,
                                 uint8_t system, uint8_t component, uint32_t verified_session);

void telemetry_link_poll_receive(TelemetryReceive receive);
uint32_t telemetry_link_poll_rc(void);
uint32_t telemetry_link_poll_rc_channels(uint16_t channels[16], uint8_t *link_quality);
#define TELEMETRY_LINK_RSSI_UNKNOWN ((int16_t)-32768)
int16_t telemetry_link_rc_rssi_dbm(void);
bool telemetry_link_request_rc_bind(void);
void telemetry_link_poll_transmit(void);
void telemetry_link_send(uint32_t id, unsigned crc_extra, const uint8_t *payload, unsigned length);
bool telemetry_link_tx_idle(void);
void telemetry_link_print_diagnostics(void);
Status telemetry_link_release_radio(void);
Status telemetry_link_reclaim_radio(void);
void telemetry_link_start(bool use_radio);
Status telemetry_link_stop(void);

#endif
