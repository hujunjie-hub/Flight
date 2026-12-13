#ifndef TELEMETRY_LINK_H
#define TELEMETRY_LINK_H

#include <stdbool.h>
#include <stdint.h>
#include "ports/port_types.h"

enum {
  PARAM_REQUEST_READ = 20, PARAM_REQUEST_LIST = 21, PARAM_VALUE = 22, PARAM_SET = 23,
  MISSION_REQUEST_LIST = 43, MISSION_COUNT = 44, MISSION_CLEAR_ALL = 45,
  MISSION_ACK = 47, MISSION_REQUEST_INT = 51, RC_CHANNELS = 65, MISSION_ITEM_INT = 73,
  COMMAND_INT = 75, COMMAND_LONG = 76,
  COMMAND_ACK = 77, STATUSTEXT = 253, AUTOPILOT_VERSION = 148, EXTENDED_SYS_STATE = 245
};

typedef void (*TelemetryReceive)(uint8_t id, const uint8_t *payload,
                                 uint8_t system, uint8_t component, uint32_t verified_session);
/* The decoded payload is zero-filled and valid during the callback.
 * A zero session identifies an unsigned MAVLink packet. */
void telemetry_link_poll_receive(TelemetryReceive receive);
#ifdef FLIGHT_GCS_SIGNING_ENABLED
#include "mavlink/mavlink_signing.h"
typedef uint64_t (*TelemetrySigningClock)(void *context);
/* Trusted provisioner only. Configure while the radio owner is stopped.
 * The clock and store share the supplied backend context. */
bool telemetry_link_configure_signing(const MavlinkSigningCredential *credential,
                                     uint64_t rx_floor, MavlinkSigningStoreFloor store_floor,
                                     TelemetrySigningClock clock, void *context);
bool telemetry_link_send_authenticated(uint32_t session, uint32_t id, uint8_t extra,
                                       const uint8_t *payload, size_t length);
#endif
uint32_t telemetry_link_poll_rc(void);
/* CRSF decode: returns the number of new RC frames and copies the latest
 * 16 channels plus uplink link quality. */
uint32_t telemetry_link_poll_rc_channels(uint16_t channels[16], uint8_t *link_quality);
/* Latest uplink RSSI from the RC receiver, or TELEMETRY_LINK_RSSI_UNKNOWN
 * when the receiver has not reported fresh link statistics. */
#define TELEMETRY_LINK_RSSI_UNKNOWN ((int16_t)-32768)
int16_t telemetry_link_rc_rssi_dbm(void);
/* Request receiver binding without exposing the ELRS device API to applications. */
bool telemetry_link_request_rc_bind(void);
void telemetry_link_poll_transmit(void);
void telemetry_link_send(uint32_t id, unsigned crc_extra, const uint8_t *payload, unsigned length);
bool telemetry_link_tx_idle(void);
void telemetry_link_print_diagnostics(void);

/* Select HIL ownership of the shared radio UART before starting the I/O tasks.
 * ELRS reception stays on its own UART. */
Status telemetry_link_release_radio(void);
Status telemetry_link_reclaim_radio(void);
/* Runtime owns both serial links. Reopen lazily in the next session. */
void telemetry_link_start(bool use_radio);
Status telemetry_link_stop(void);

#endif
