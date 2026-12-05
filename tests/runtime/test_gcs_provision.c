#include "mavlink/gcs_provision.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t nor[GCS_REPLAY_SECTOR_BYTES * GCS_REPLAY_SECTORS];
static bool tear_write;
static bool fail_read;
static unsigned erases;

static bool read_nor(void *ctx, uint32_t offset, uint8_t *data, size_t size)
{
    (void)ctx;
    assert(offset + size <= sizeof(nor));
    if (fail_read)
        return false;
    memcpy(data, nor + offset, size);
    return true;
}

static bool program_nor(void *ctx, uint32_t offset, const uint8_t *data, size_t size)
{
    (void)ctx;
    assert(offset + size <= sizeof(nor) && size == GCS_REPLAY_RECORD_BYTES);
    if (tear_write)
        size /= 2u;
    for (size_t i = 0; i < size; ++i) {
        assert(nor[offset + i] == UINT8_MAX);
        nor[offset + i] &= data[i];
    }
    return !tear_write;
}

static bool erase_nor(void *ctx, uint32_t offset)
{
    (void)ctx;
    assert(offset % GCS_REPLAY_SECTOR_BYTES == 0u && offset < sizeof(nor));
    memset(nor + offset, UINT8_MAX, GCS_REPLAY_SECTOR_BYTES);
    ++erases;
    return true;
}

static void load(const char *path, uint8_t *bytes, size_t size)
{
    FILE *file = fopen(path, "rb");
    assert(file && fread(bytes, 1u, size, file) == size && fgetc(file) == EOF);
    fclose(file);
}

int main(int argc, char **argv)
{
    assert(argc == 5);
    const GcsReplayOps ops = {read_nor, program_nor, erase_nor};
    const uint32_t uid[3] = {1u, 2u, 3u};
    const uint32_t other[3] = {1u, 2u, 4u};
    uint8_t credential_record[GCS_CREDENTIAL_BYTES];
    MavlinkSigningCredential credential, rotated;
    GcsReplayJournal journal;
    load(argv[1], credential_record, sizeof(credential_record));
    assert(!gcs_credential_decode(credential_record, other, &credential));
    assert(gcs_credential_decode(credential_record, uid, &credential));
    assert(credential.credential_epoch == 6u && credential.peer_system == 255u);
    credential_record[31] ^= 1u;
    assert(!gcs_credential_decode(credential_record, uid, &rotated));

    memset(nor, UINT8_MAX, sizeof(nor));
    assert(!gcs_replay_open(&journal, &ops, NULL, &credential));
    load(argv[2], nor, GCS_REPLAY_RECORD_BYTES);
    assert(gcs_replay_open(&journal, &ops, NULL, &credential));
    const uint64_t initial = journal.floor;
    assert(initial != 0u && journal.offset == 0u);
    fail_read = true;
    assert(!gcs_replay_open(&journal, &ops, NULL, &credential));
    fail_read = false;
    assert(gcs_replay_open(&journal, &ops, NULL, &credential));
    tear_write = true;
    assert(!gcs_replay_reserve(&journal, initial + 1u));
    tear_write = false;
    assert(gcs_replay_open(&journal, &ops, NULL, &credential) && journal.floor == initial);
    assert(gcs_replay_reserve(&journal, initial + 1u) && journal.offset == 2u * GCS_REPLAY_RECORD_BYTES);
    for (unsigned i = 2; i <= 1200; ++i)
        assert(gcs_replay_reserve(&journal, initial + i));
    assert(erases > GCS_REPLAY_SECTORS);
    assert(gcs_replay_open(&journal, &ops, NULL, &credential) && journal.floor == initial + 1200u);

    load(argv[3], credential_record, sizeof(credential_record));
    assert(gcs_credential_decode(credential_record, uid, &rotated) && rotated.credential_epoch == 7u);
    assert(!gcs_replay_open(&journal, &ops, NULL, &rotated));
    memset(nor, UINT8_MAX, sizeof(nor));
    load(argv[4], nor, GCS_REPLAY_RECORD_BYTES);
    assert(gcs_replay_open(&journal, &ops, NULL, &rotated));
    assert(!gcs_replay_open(&journal, &ops, NULL, &credential));
    puts("Factory media, device binding, torn write, replay rollover and key rotation: PASS");
}
