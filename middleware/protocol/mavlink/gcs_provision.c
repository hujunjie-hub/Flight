#include "mavlink/gcs_provision.h"
#include "mavlink/mavlink_frame.h"
#include <string.h>

enum { REGION_SIZE = GCS_REPLAY_SECTOR_BYTES * GCS_REPLAY_SECTORS, RECORD_PREFIX = 16 };
#define STAMP_LIMIT UINT64_C(0xffffffffffff)

static uint64_t read_le(const uint8_t *bytes, unsigned size)
{
    uint64_t value = 0u;
    for (unsigned i = 0; i < size; ++i)
        value |= (uint64_t)bytes[i] << (8u * i);
    return value;
}

static uint32_t crc32c(const uint8_t *bytes, size_t size)
{
    uint32_t crc = UINT32_MAX;
    while (size--) {
        crc ^= *bytes++;
        for (unsigned i = 0; i < 8u; ++i)
            crc = (crc >> 1u) ^ ((crc & 1u) ? UINT32_C(0x82f63b78) : 0u);
    }
    return ~crc;
}

bool gcs_credential_decode(const uint8_t input[GCS_CREDENTIAL_BYTES], const uint32_t uid[3],
                           MavlinkSigningCredential *credential)
{
    if (memcmp(input, "FGC1", 4) || read_le(input + 56, 4) ||
        read_le(input + 60, 4) != crc32c(input, 60))
        return false;
    for (unsigned i = 0; i < 3u; ++i)
        if (read_le(input + 12 + 4u * i, 4) != uid[i])
            return false;
    const uint32_t epoch = (uint32_t)read_le(input + 4, 4);
    uint8_t key_bits = 0u;
    for (unsigned i = 0; i < MAVLINK_SIGNING_KEY_SIZE; ++i)
        key_bits |= input[24 + i];
    if (!epoch || !key_bits || input[8] <= 1u || !input[9])
        return false;
    *credential = (MavlinkSigningCredential){
        .credential_epoch = epoch, .peer_system = input[8], .peer_component = input[9],
        .peer_link = input[10], .local_link = input[11],
    };
    memcpy(credential->key, input + 24, sizeof(credential->key));
    return true;
}

static uint64_t record_floor(const MavlinkSigningCredential *credential, const uint8_t *record)
{
    if (memcmp(record, "FGR1", 4) || read_le(record + 4, 4) != credential->credential_epoch)
        return 0u;
    const uint64_t value = read_le(record + 8, 8);
    if (!value || value >= STAMP_LIMIT)
        return 0u;
    uint8_t tag[16];
    mavlink_signing_storage_tag(credential->key, record, tag);
    uint8_t differences = 0u;
    for (unsigned i = 0; i < sizeof(tag); ++i)
        differences |= tag[i] ^ record[RECORD_PREFIX + i];
    return differences ? 0u : value;
}

bool gcs_replay_open(GcsReplayJournal *journal, const GcsReplayOps *ops, void *context,
                     const MavlinkSigningCredential *credential)
{
    *journal = (GcsReplayJournal){0};
    uint8_t chunk[256];
    uint64_t floor = 0u;
    uint32_t active = 0u;
    for (uint32_t address = 0u; address < REGION_SIZE; address += sizeof(chunk)) {
        if (!ops->read(context, address, chunk, sizeof(chunk)))
            return false;
        for (unsigned offset = 0; offset < sizeof(chunk); offset += GCS_REPLAY_RECORD_BYTES) {
            const uint64_t value = record_floor(credential, chunk + offset);
            if (value > floor) {
                floor = value;
                active = address + offset;
            }
        }
    }
    if (!floor)
        return false;
    *journal = (GcsReplayJournal){.ops = *ops, .context = context, .credential = credential,
                                 .floor = floor, .offset = active};
    return true;
}

static bool erased(const uint8_t record[GCS_REPLAY_RECORD_BYTES])
{
    for (unsigned i = 0; i < GCS_REPLAY_RECORD_BYTES; ++i)
        if (record[i] != UINT8_MAX)
            return false;
    return true;
}

bool gcs_replay_reserve(GcsReplayJournal *journal, uint64_t floor)
{
    if (!journal->credential || floor <= journal->floor || floor >= STAMP_LIMIT)
        return false;
    uint8_t record[GCS_REPLAY_RECORD_BYTES], result[GCS_REPLAY_RECORD_BYTES];
    uint32_t offset = journal->offset;
    do {
        offset = (offset + GCS_REPLAY_RECORD_BYTES) % REGION_SIZE;
        if (offset % GCS_REPLAY_SECTOR_BYTES == 0u) {
            if (!journal->ops.erase_sector(journal->context, offset))
                return false;
            break;
        }
        if (!journal->ops.read(journal->context, offset, result, sizeof(result)))
            return false;
    } while (!erased(result));

    memcpy(record, "FGR1", 4);
    wire_u32(record + 4, journal->credential->credential_epoch);
    wire_u64(record + 8, floor);
    mavlink_signing_storage_tag(journal->credential->key, record, record + RECORD_PREFIX);
    if (!journal->ops.program(journal->context, offset, record, sizeof(record)) ||
        !journal->ops.read(journal->context, offset, result, sizeof(result)) ||
        memcmp(result, record, sizeof(record)))
        return false;
    journal->offset = offset;
    journal->floor = floor;
    return true;
}
