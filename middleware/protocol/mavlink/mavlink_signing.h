#ifndef FLIGHT_MAVLINK_SIGNING_H
#define FLIGHT_MAVLINK_SIGNING_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { MAVLINK_SIGNING_KEY_SIZE = 32, MAVLINK_SIGNATURE_SIZE = 13 };
void mavlink_signing_storage_tag(const uint8_t key[MAVLINK_SIGNING_KEY_SIZE],
                                 const uint8_t record[16], uint8_t tag[16]);

typedef struct {
    uint8_t key[MAVLINK_SIGNING_KEY_SIZE];
    uint8_t peer_system;
    uint8_t peer_component;
    uint8_t peer_link;
    uint8_t local_link;
    uint32_t credential_epoch;
} MavlinkSigningCredential;

/* Stores a strictly greater floor for the selected credential before an
 * authenticated command is released. A false result leaves it unadmitted. */
typedef bool (*MavlinkSigningStoreFloor)(void *context, uint32_t epoch, uint64_t timestamp);

typedef struct {
    MavlinkSigningCredential credential;
    MavlinkSigningStoreFloor store_floor;
    void *context;
    uint64_t rx_floor;
    uint64_t last_tx;
} MavlinkSigning;

/* The floor must be recovered from the same protected credential record. */
bool mavlink_signing_open(MavlinkSigning *signing, const MavlinkSigningCredential *credential,
                         uint64_t rx_floor, MavlinkSigningStoreFloor store_floor, void *context);
void mavlink_signing_close(MavlinkSigning *signing);

/* The caller validates the MAVLink CRC and supplies a trusted timestamp in
 * 10 us units since 2015-01-01. Zero means that time is unavailable. */
typedef enum {
    MAVLINK_SIGNING_REJECTED,
    MAVLINK_SIGNING_PENDING,
    MAVLINK_SIGNING_VERIFIED,
} MavlinkSigningResult;
MavlinkSigningResult mavlink_signing_verify(MavlinkSigning *signing, const uint8_t *frame,
                                          size_t length, uint64_t now);

/* The frame header and CRC must already include the signed incompatibility bit. */
size_t mavlink_signing_append(MavlinkSigning *signing, uint8_t *frame, size_t length,
                              size_t capacity, uint64_t now);

#endif
