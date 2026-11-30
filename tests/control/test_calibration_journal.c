#include "calibration_journal.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct {
    uint8_t flash[CAL_JOURNAL_SLOT_COUNT][CAL_JOURNAL_SECTOR_BYTES];
    unsigned operation;
    unsigned interrupted_at;
    unsigned lease_revoked_after;
    bool read_error;
} SimNor;

static bool read_bytes(void *context, unsigned slot, size_t offset, uint8_t *out, size_t size)
{
    SimNor *nor = context;
    if (nor->read_error)
        return false;
    memcpy(out, nor->flash[slot] + offset, size);
    return true;
}

static bool erase_sector(void *context, unsigned slot)
{
    SimNor *nor = context;
    const bool complete = ++nor->operation != nor->interrupted_at;
    memset(nor->flash[slot], 0xff, complete ? CAL_JOURNAL_SECTOR_BYTES : 128u);
    return complete;
}

static bool program_bytes(void *context, unsigned slot, size_t offset,
                          const uint8_t *bytes, size_t size)
{
    SimNor *nor = context;
    const bool complete = ++nor->operation != nor->interrupted_at;
    for (size_t i = 0; i < (complete ? size : size / 2u); ++i)
        nor->flash[slot][offset + i] &= bytes[i];
    return complete;
}

static bool lease_valid(void *context, uint32_t epoch)
{
    const SimNor *nor = context;
    return epoch == 7u && nor->operation < nor->lease_revoked_after;
}

static const CalibrationJournalOps ops = {read_bytes, erase_sector, program_bytes, lease_valid};

int main(void)
{
    SimNor baseline = {.lease_revoked_after = 100u};
    memset(baseline.flash, 0xff, sizeof(baseline.flash));
    CalibrationJournal journal;
    const CalibrationPayload older = {.length = 4u, .data = {11u, 22u, 33u, 44u}};
    const CalibrationPayload current = {.length = 4u, .data = {42u, 24u, 12u, 77u}};

    assert(calibration_journal_open(&journal, &ops, &baseline, 1u) == CAL_JOURNAL_DEFAULTS);
    assert(calibration_journal_save(&journal, &older, 0u) == CAL_JOURNAL_NOT_PERMITTED);
    assert(baseline.operation == 0u);
    assert(calibration_journal_save(&journal, &older, 7u) == CAL_JOURNAL_OK);
    assert(journal.generation == 1 && journal.active_slot == 0);
    const unsigned operations = baseline.operation;
    assert(calibration_journal_save(&journal, &older, 7u) == CAL_JOURNAL_OK);
    assert(baseline.operation == operations);

    /* Reboot after each interrupted erase/body/commit/confirmation. */
    for (unsigned fault = 1; fault <= 4; ++fault) {
        SimNor trial = baseline;
        trial.interrupted_at = operations + fault;
        assert(calibration_journal_open(&journal, &ops, &trial, 1u) == CAL_JOURNAL_OK);
        assert(calibration_journal_save(&journal, &current, 7u) == CAL_JOURNAL_IO_ERROR);
        assert(!journal.writable);
        assert(calibration_journal_open(&journal, &ops, &trial, 1u) == CAL_JOURNAL_OK);
        assert(journal.generation == 1 && journal.payload.data[0] == older.data[0]);
    }
    for (unsigned phase = 1; phase <= 3; ++phase) {
        SimNor trial = baseline;
        trial.lease_revoked_after = operations + phase;
        assert(calibration_journal_open(&journal, &ops, &trial, 1u) == CAL_JOURNAL_OK);
        assert(calibration_journal_save(&journal, &current, 7u) == CAL_JOURNAL_NOT_PERMITTED);
        assert(calibration_journal_open(&journal, &ops, &trial, 1u) == CAL_JOURNAL_OK);
        assert(journal.generation == 1 && journal.payload.data[0] == older.data[0]);
    }
    assert(calibration_journal_open(&journal, &ops, &baseline, 1u) == CAL_JOURNAL_OK);
    assert(calibration_journal_save(&journal, &current, 7u) == CAL_JOURNAL_OK);
    assert(calibration_journal_open(&journal, &ops, &baseline, 1u) == CAL_JOURNAL_OK);
    assert(journal.generation == 2 && journal.payload.data[0] == current.data[0]);
    baseline.flash[journal.active_slot][CAL_JOURNAL_RECORD_OFFSET + 32u] ^= 1u;
    assert(calibration_journal_open(&journal, &ops, &baseline, 1u) == CAL_JOURNAL_OK);
    assert(journal.generation == 1 && journal.payload.data[0] == older.data[0]);
    assert(calibration_journal_open(&journal, &ops, &baseline, 2u) == CAL_JOURNAL_DEFAULTS);
    puts("Calibration NOR alternation, interrupted writes, lease expiry and CRC fallback: PASS");
    return 0;
}
