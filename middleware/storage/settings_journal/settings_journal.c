#include "settings_journal.h"
#include <string.h>

enum {
    PROFILE_OFFSET = 8,
    GENERATION_OFFSET = 12,
    VALUES_OFFSET = 20,
    CRC_OFFSET = 24,
    COMMIT_OFFSET = 28,
    CONFIRMED_OFFSET = 32
};

static const uint8_t header[] = {'F', 'S', 'E', 'T', 1, 0, 2, 0};
static const uint8_t commit_marker[] = {'C', 'M', 'I', 'T'};
static const uint8_t confirmed_marker[] = {'C', 'N', 'F', 'M'};
static const SettingsValues defaults = {1, 1};

static uint64_t read_le(const uint8_t *data, size_t size)
{
    uint64_t value = 0;
    while (size)
        value = (value << 8) | data[--size];
    return value;
}

static void write_le(uint8_t *data, uint64_t value, size_t size)
{
    for (size_t i = 0; i < size; ++i) {
        data[i] = (uint8_t)value;
        value >>= 8;
    }
}

static uint32_t crc32c(const uint8_t *data)
{
    uint32_t crc = UINT32_MAX;
    for (unsigned i = 0; i < CRC_OFFSET; ++i) {
        crc ^= data[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1u) ? UINT32_C(0x82f63b78) : 0u);
    }
    return ~crc;
}

static bool valid_settings(SettingsValues values)
{
    return values.log_detail_level <= 3u &&
           values.telem_debug_div >= 1u && values.telem_debug_div <= 8u;
}

static bool same_settings(SettingsValues a, SettingsValues b)
{
    return a.log_detail_level == b.log_detail_level &&
           a.telem_debug_div == b.telem_debug_div;
}

static bool matches_record(const SettingsJournal *j, unsigned slot,
                            const uint8_t expected[SETTINGS_JOURNAL_RECORD_BYTES])
{
    uint8_t actual[SETTINGS_JOURNAL_RECORD_BYTES];
    return j->ops.read(j->context, slot, 0, actual, sizeof(actual)) &&
           memcmp(actual, expected, sizeof(actual)) == 0;
}

SettingsJournalResult settings_journal_open(SettingsJournal *j, const SettingsJournalOps *ops,
                                            void *context, uint32_t profile_id)
{
    if (!j)
        return SETTINGS_INVALID;
    *j = (SettingsJournal){.values = defaults, .active_slot = SETTINGS_JOURNAL_SLOT_COUNT};
    if (!ops || !ops->read || !ops->erase || !ops->program || !ops->lease_valid ||
        !ops->activate || !ops->restore || !profile_id)
        return SETTINGS_INVALID;

    j->ops = *ops;
    j->context = context;
    j->profile_id = profile_id;
    for (unsigned slot = 0; slot < SETTINGS_JOURNAL_SLOT_COUNT; ++slot) {
        uint8_t record[SETTINGS_JOURNAL_RECORD_BYTES];
        if (!j->ops.read(j->context, slot, 0, record, sizeof(record))) {
            j->values = defaults;
            j->generation = 0;
            j->active_slot = SETTINGS_JOURNAL_SLOT_COUNT;
            return SETTINGS_IO_ERROR;
        }
        const SettingsValues values = {record[VALUES_OFFSET], record[VALUES_OFFSET + 1]};
        const uint64_t generation = read_le(record + GENERATION_OFFSET, 8);
        if (memcmp(record, header, sizeof(header)) != 0 ||
            read_le(record + PROFILE_OFFSET, 4) != profile_id ||
            !valid_settings(values) || record[22] != 0u || record[23] != 0u ||
            read_le(record + CRC_OFFSET, 4) != crc32c(record) ||
            memcmp(record + COMMIT_OFFSET, commit_marker, sizeof(commit_marker)) != 0 ||
            memcmp(record + CONFIRMED_OFFSET, confirmed_marker, sizeof(confirmed_marker)) != 0 ||
            generation == 0u)
            continue;

        if (generation > j->generation) {
            j->values = values;
            j->generation = generation;
            j->active_slot = slot;
        } else if (generation == j->generation && !same_settings(values, j->values)) {
            j->values = defaults;
            j->generation = 0;
            j->active_slot = SETTINGS_JOURNAL_SLOT_COUNT;
            return SETTINGS_CONFLICT;
        }
    }
    j->writable = true;
    return SETTINGS_OK;
}

SettingsJournalResult settings_journal_save(SettingsJournal *j, SettingsValues values,
                                            uint32_t maintenance_epoch)
{
    if (!j || !valid_settings(values))
        return SETTINGS_INVALID;
    if (!j->writable)
        return SETTINGS_IO_ERROR;
    if (!maintenance_epoch || !j->ops.lease_valid(j->context, maintenance_epoch))
        return SETTINGS_NOT_PERMITTED;
    if (same_settings(j->values, values))
        return SETTINGS_UNCHANGED;
    if (j->generation == UINT64_MAX)
        return SETTINGS_CONFLICT;

    const unsigned slot = j->active_slot == 0u ? 1u : 0u;
    uint8_t expected[SETTINGS_JOURNAL_RECORD_BYTES];
    memset(expected, 0xff, sizeof(expected));
    (void)j->ops.erase(j->context, slot);
    if (!matches_record(j, slot, expected))
        goto io_error;

    if (!j->ops.lease_valid(j->context, maintenance_epoch))
        return SETTINGS_NOT_PERMITTED;
    memcpy(expected, header, sizeof(header));
    write_le(expected + PROFILE_OFFSET, j->profile_id, 4);
    write_le(expected + GENERATION_OFFSET, j->generation + 1u, 8);
    expected[VALUES_OFFSET] = values.log_detail_level;
    expected[VALUES_OFFSET + 1] = values.telem_debug_div;
    expected[22] = expected[23] = 0;
    write_le(expected + CRC_OFFSET, crc32c(expected), 4);
    (void)j->ops.program(j->context, slot, 0, expected, COMMIT_OFFSET);
    if (!matches_record(j, slot, expected))
        goto io_error;

    if (!j->ops.lease_valid(j->context, maintenance_epoch))
        return SETTINGS_NOT_PERMITTED;
    memcpy(expected + COMMIT_OFFSET, commit_marker, sizeof(commit_marker));
    (void)j->ops.program(j->context, slot, COMMIT_OFFSET, commit_marker, sizeof(commit_marker));
    if (!matches_record(j, slot, expected))
        goto io_error;

    if (!j->ops.lease_valid(j->context, maintenance_epoch))
        return SETTINGS_NOT_PERMITTED;
    if (!j->ops.activate(j->context, values)) {
        j->ops.restore(j->context, j->values);
        return SETTINGS_ACTIVATION_FAILED;
    }
    if (!j->ops.lease_valid(j->context, maintenance_epoch)) {
        j->ops.restore(j->context, j->values);
        return SETTINGS_NOT_PERMITTED;
    }
    memcpy(expected + CONFIRMED_OFFSET, confirmed_marker, sizeof(confirmed_marker));
    (void)j->ops.program(j->context, slot, CONFIRMED_OFFSET,
                         confirmed_marker, sizeof(confirmed_marker));
    if (!matches_record(j, slot, expected)) {
        j->ops.restore(j->context, j->values);
        goto io_error;
    }

    j->active_slot = slot;
    j->values = values;
    ++j->generation;
    return SETTINGS_OK;

io_error:
    /* Transport failure could have left either a partial write or a complete
     * confirmation. Require a new scan before selecting another write slot. */
    j->writable = false;
    return SETTINGS_IO_ERROR;
}
