#ifndef FLIGHT_GCS_PROVISION_H
#define FLIGHT_GCS_PROVISION_H

#include "mavlink/mavlink_signing.h"

enum {
    GCS_CREDENTIAL_BYTES = 64,
    GCS_REPLAY_RECORD_BYTES = 32,
    GCS_REPLAY_SECTOR_BYTES = 4096,
    GCS_REPLAY_SECTORS = 8,
};

bool gcs_credential_decode(const uint8_t input[GCS_CREDENTIAL_BYTES], const uint32_t uid[3],
                           MavlinkSigningCredential *credential);

typedef struct {
    bool (*read)(void *context, uint32_t offset, uint8_t *bytes, size_t length);
    bool (*program)(void *context, uint32_t offset, const uint8_t *bytes, size_t length);
    bool (*erase_sector)(void *context, uint32_t offset);
} GcsReplayOps;

typedef struct {
    GcsReplayOps ops;
    void *context;
    const MavlinkSigningCredential *credential;
    uint64_t floor;
    uint32_t offset;
} GcsReplayJournal;

/* An authenticated seed for this credential must already exist. An unreadable
 * or blank region cannot restart from zero and authorize a recorded packet. */
bool gcs_replay_open(GcsReplayJournal *journal, const GcsReplayOps *ops, void *context,
                     const MavlinkSigningCredential *credential);
bool gcs_replay_reserve(GcsReplayJournal *journal, uint64_t floor);

#endif
