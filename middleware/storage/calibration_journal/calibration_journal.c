#include "calibration_journal.h"
#include <string.h>

enum {
    MAGIC_OFFSET = 0,
    SCHEMA_OFFSET = 4,
    RESERVED16_OFFSET = 6,
    PROFILE_OFFSET = 8,
    GENERATION_OFFSET = 12,
    PAYLOAD_LENGTH_OFFSET = 16,
    PAYLOAD_CRC_OFFSET = 20,
    HEADER_CRC_OFFSET = 24,
    RESERVED32_OFFSET = 28,
    PAYLOAD_OFFSET = 32,
    COMMIT_OFFSET = 480,
    CONFIRMED_OFFSET = 484
};

static const uint8_t magic[4] = {'F', 'C', 'A', 'L'};
static const uint32_t commit_word = 0x434f4d4du;   /* "COMM" */
static const uint32_t confirmed_word = 0x4845414cu; /* "HEAL" */

static uint32_t read_le32(const uint8_t *data)
{
    return (uint32_t)data[0] | ((uint32_t)data[1] << 8) | ((uint32_t)data[2] << 16) |
           ((uint32_t)data[3] << 24);
}

static void write_le32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);
}

static uint32_t crc32c(const uint8_t *data, size_t length)
{
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1u) ? UINT32_C(0x82f63b78) : 0u);
    }
    return ~crc;
}

static bool payload_valid(const CalibrationPayload *payload)
{
    return payload && payload->length > 0u && payload->length <= CAL_JOURNAL_MAX_PAYLOAD &&
           (payload->length % 4u) == 0u;
}

static void encode_record(uint8_t record[CAL_JOURNAL_RECORD_BYTES],
                          const CalibrationPayload *payload, uint32_t profile_id,
                          uint32_t generation)
{
    memset(record, 0xff, CAL_JOURNAL_RECORD_BYTES);
    memcpy(record + MAGIC_OFFSET, magic, sizeof(magic));
    record[SCHEMA_OFFSET] = 1u;
    record[SCHEMA_OFFSET + 1] = 0u;
    record[RESERVED16_OFFSET] = 0u;
    record[RESERVED16_OFFSET + 1] = 0u;
    write_le32(record + PROFILE_OFFSET, profile_id);
    write_le32(record + GENERATION_OFFSET, generation);
    write_le32(record + PAYLOAD_LENGTH_OFFSET, payload->length);
    memcpy(record + PAYLOAD_OFFSET, payload->data, payload->length);
    write_le32(record + PAYLOAD_CRC_OFFSET, crc32c(payload->data, payload->length));
    write_le32(record + RESERVED32_OFFSET, 0u);
    write_le32(record + HEADER_CRC_OFFSET, crc32c(record, HEADER_CRC_OFFSET));
    /* commit/confirmed stay erased (0xFF) until their programming steps. */
    memset(record + COMMIT_OFFSET, 0xff, 8u);
}

/* Validate a record read from one slot. */
static bool decode_record(const uint8_t record[CAL_JOURNAL_RECORD_BYTES],
                          uint32_t profile_id, CalibrationPayload *payload,
                          uint32_t *generation)
{
    const uint32_t length = read_le32(record + PAYLOAD_LENGTH_OFFSET);
    if (memcmp(record + MAGIC_OFFSET, magic, sizeof(magic)) != 0 ||
        record[SCHEMA_OFFSET] != 1u || record[SCHEMA_OFFSET + 1] != 0u ||
        record[RESERVED16_OFFSET] != 0u || record[RESERVED16_OFFSET + 1] != 0u ||
        read_le32(record + PROFILE_OFFSET) != profile_id ||
        read_le32(record + RESERVED32_OFFSET) != 0u || length == 0u ||
        length > CAL_JOURNAL_MAX_PAYLOAD || (length % 4u) != 0u ||
        read_le32(record + HEADER_CRC_OFFSET) != crc32c(record, HEADER_CRC_OFFSET) ||
        read_le32(record + PAYLOAD_CRC_OFFSET) != crc32c(record + PAYLOAD_OFFSET, length) ||
        read_le32(record + COMMIT_OFFSET) != commit_word ||
        read_le32(record + CONFIRMED_OFFSET) != confirmed_word)
        return false;
    *generation = read_le32(record + GENERATION_OFFSET);
    if (*generation == 0u)
        return false;
    payload->length = length;
    memcpy(payload->data, record + PAYLOAD_OFFSET, length);
    return true;
}

CalibrationJournalResult calibration_journal_open(CalibrationJournal *journal,
                                                 const CalibrationJournalOps *ops,
                                                 void *context, uint32_t profile_id)
{
    if (!journal || !profile_id)
        return CAL_JOURNAL_INVALID;
    *journal = (CalibrationJournal){.active_slot = CAL_JOURNAL_SLOT_COUNT};
    if (!ops || !ops->read || !ops->erase || !ops->program || !ops->lease_valid)
        return CAL_JOURNAL_INVALID;
    journal->ops = *ops;
    journal->context = context;
    journal->profile_id = profile_id;

    bool found = false;
    for (unsigned slot = 0; slot < CAL_JOURNAL_SLOT_COUNT; ++slot) {
        uint8_t record[CAL_JOURNAL_RECORD_BYTES];
        if (!journal->ops.read(journal->context, slot, CAL_JOURNAL_RECORD_OFFSET, record,
                               sizeof(record)))
            return CAL_JOURNAL_IO_ERROR;
        CalibrationPayload payload = {0};
        uint32_t generation = 0;
        if (!decode_record(record, profile_id, &payload, &generation))
            continue;
        if (!found || generation > journal->generation) {
            journal->payload = payload;
            journal->generation = generation;
            journal->active_slot = slot;
            found = true;
        } else if (generation == journal->generation &&
                   (payload.length != journal->payload.length ||
                    memcmp(payload.data, journal->payload.data, payload.length) != 0)) {
            return CAL_JOURNAL_CONFLICT;
        }
    }
    journal->writable = true;
    return found ? CAL_JOURNAL_OK : CAL_JOURNAL_DEFAULTS;
}

CalibrationJournalResult calibration_journal_save(CalibrationJournal *journal,
                                                  const CalibrationPayload *payload,
                                                  uint32_t maintenance_epoch)
{
    if (!journal || !payload_valid(payload))
        return CAL_JOURNAL_INVALID;
    if (!journal->writable)
        return CAL_JOURNAL_IO_ERROR;
    if (maintenance_epoch == 0u || !journal->ops.lease_valid(journal->context, maintenance_epoch))
        return CAL_JOURNAL_NOT_PERMITTED;
    const uint32_t generation = journal->generation + 1u;
    if (generation == 0u)
        return CAL_JOURNAL_NOT_PERMITTED; /* generation space exhausted */

    const unsigned target = journal->active_slot == 0u ? 1u : 0u;
    uint8_t sector[CAL_JOURNAL_SECTOR_BYTES];
    if (!journal->ops.read(journal->context, target, 0, sector, sizeof(sector)))
        return CAL_JOURNAL_IO_ERROR;
    uint8_t record[CAL_JOURNAL_RECORD_BYTES];
    encode_record(record, payload, journal->profile_id, generation);
    memcpy(sector + CAL_JOURNAL_RECORD_OFFSET, record, sizeof(record));
    if (!journal->ops.erase(journal->context, target) ||
        !journal->ops.program(journal->context, target, 0, sector, sizeof(sector)))
        return CAL_JOURNAL_IO_ERROR;

    /* Body + payload CRC must read back before the commit marker is written. */
    uint8_t check[CAL_JOURNAL_RECORD_BYTES];
    if (!journal->ops.read(journal->context, target, CAL_JOURNAL_RECORD_OFFSET, check,
                           sizeof(check)) ||
        memcmp(check, record, COMMIT_OFFSET) != 0)
        return CAL_JOURNAL_IO_ERROR;
    const uint8_t commit[4] = {0x4d, 0x4d, 0x4f, 0x43}; /* little-endian "COMM" */
    const uint8_t confirmed[4] = {0x4c, 0x41, 0x45, 0x48};
    if (!journal->ops.program(journal->context, target, CAL_JOURNAL_RECORD_OFFSET + COMMIT_OFFSET,
                              commit, sizeof(commit))) {
        /* The device may have finished; treat a clean readback as success. */
        if (!journal->ops.read(journal->context, target, CAL_JOURNAL_RECORD_OFFSET, check,
                               sizeof(check)) ||
            memcmp(check + COMMIT_OFFSET, commit, sizeof(commit)) != 0)
            return CAL_JOURNAL_ACTIVATION_FAILED;
    }
    if (!journal->ops.program(journal->context, target, CAL_JOURNAL_RECORD_OFFSET + CONFIRMED_OFFSET,
                              confirmed, sizeof(confirmed))) {
        if (!journal->ops.read(journal->context, target, CAL_JOURNAL_RECORD_OFFSET, check,
                               sizeof(check)) ||
            memcmp(check + CONFIRMED_OFFSET, confirmed, sizeof(confirmed)) != 0)
            return CAL_JOURNAL_ACTIVATION_FAILED;
    }
    if (!journal->ops.read(journal->context, target, CAL_JOURNAL_RECORD_OFFSET, check,
                           sizeof(check)))
        return CAL_JOURNAL_IO_ERROR;
    CalibrationPayload readback = {0};
    uint32_t readback_generation = 0;
    if (!decode_record(check, journal->profile_id, &readback, &readback_generation) ||
        readback_generation != generation || readback.length != payload->length ||
        memcmp(readback.data, payload->data, payload->length) != 0)
        return CAL_JOURNAL_ACTIVATION_FAILED;

    journal->payload = *payload;
    journal->generation = generation;
    journal->active_slot = target;
    return CAL_JOURNAL_OK;
}
