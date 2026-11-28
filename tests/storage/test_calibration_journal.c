#include "calibration_journal/calibration_journal.h"
#include <stdio.h>
#include <string.h>

static int failures;
#define CHECK(condition)                                                                       \
    do {                                                                                       \
        if (!(condition)) {                                                                    \
            ++failures;                                                                        \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition);                        \
        }                                                                                      \
    } while (0)

enum { PROFILE = 0x51554144u, EPOCH = 7u };

typedef struct {
    uint8_t sector[CAL_JOURNAL_SLOT_COUNT][CAL_JOURNAL_SECTOR_BYTES];
    unsigned write_budget; /* UINT32_MAX = unlimited */
    unsigned writes;
    bool lease;
} Fake;

static bool fake_read(void *context, unsigned slot, size_t offset, uint8_t *data, size_t length)
{
    Fake *fake = context;
    if (slot >= CAL_JOURNAL_SLOT_COUNT || offset + length > CAL_JOURNAL_SECTOR_BYTES)
        return false;
    memcpy(data, fake->sector[slot] + offset, length);
    return true;
}

static bool fake_erase(void *context, unsigned slot)
{
    Fake *fake = context;
    if (slot >= CAL_JOURNAL_SLOT_COUNT)
        return false;
    memset(fake->sector[slot], 0xff, CAL_JOURNAL_SECTOR_BYTES);
    return true;
}

static bool fake_program(void *context, unsigned slot, size_t offset, const uint8_t *data,
                         size_t length)
{
    Fake *fake = context;
    if (slot >= CAL_JOURNAL_SLOT_COUNT || offset + length > CAL_JOURNAL_SECTOR_BYTES)
        return false;
    size_t writable = length;
    if (fake->write_budget != UINT32_MAX) {
        if (fake->write_budget <= fake->writes)
            return false;
        writable = fake->write_budget - fake->writes;
        if (writable > length)
            writable = length;
    }
    memcpy(fake->sector[slot] + offset, data, writable);
    fake->writes += (unsigned)writable;
    return writable == length;
}

static bool fake_lease(void *context, uint32_t epoch)
{
    Fake *fake = context;
    return fake->lease && epoch == EPOCH;
}

static const CalibrationJournalOps ops = {
    .read = fake_read, .erase = fake_erase, .program = fake_program, .lease_valid = fake_lease};

static void init(Fake *fake)
{
    memset(fake, 0, sizeof(*fake));
    for (unsigned slot = 0; slot < CAL_JOURNAL_SLOT_COUNT; ++slot)
        memset(fake->sector[slot], 0xff, CAL_JOURNAL_SECTOR_BYTES);
    fake->write_budget = UINT32_MAX;
    fake->lease = true;
}

static CalibrationPayload make_payload(uint8_t seed, uint32_t length)
{
    CalibrationPayload payload = {.length = length};
    for (uint32_t i = 0; i < length; ++i)
        payload.data[i] = (uint8_t)(seed + i * 7u);
    return payload;
}

static CalibrationJournalResult open_journal(Fake *fake, CalibrationJournal *journal)
{
    return calibration_journal_open(journal, &ops, fake, PROFILE);
}

static void test_defaults_and_roundtrip(void)
{
    Fake fake;
    CalibrationJournal journal;
    init(&fake);
    CHECK(open_journal(&fake, &journal) == CAL_JOURNAL_DEFAULTS);
    const CalibrationPayload payload = make_payload(3, 228); /* 57 CAL_ and RC_ floats */
    CHECK(calibration_journal_save(&journal, &payload, EPOCH) == CAL_JOURNAL_OK);
    CHECK(open_journal(&fake, &journal) == CAL_JOURNAL_OK);
    CHECK(journal.generation == 1u);
    CHECK(journal.payload.length == payload.length);
    CHECK(memcmp(journal.payload.data, payload.data, payload.length) == 0);

    const CalibrationPayload second = make_payload(9, 228);
    CHECK(calibration_journal_save(&journal, &second, EPOCH) == CAL_JOURNAL_OK);
    CHECK(open_journal(&fake, &journal) == CAL_JOURNAL_OK);
    CHECK(journal.generation == 2u);
    CHECK(memcmp(journal.payload.data, second.data, second.length) == 0);
}

static void test_power_cut_matrix(void)
{
    /* A cut at every program byte must never produce a valid newer record. */
    Fake fake;
    CalibrationJournal journal;
    init(&fake);
    const CalibrationPayload first = make_payload(1, 228);
    for (unsigned budget = 0; budget < 6000; ++budget) {
        init(&fake);
        CHECK(open_journal(&fake, &journal) == CAL_JOURNAL_DEFAULTS);
        if (calibration_journal_save(&journal, &first, EPOCH) != CAL_JOURNAL_OK) { printf("first save failed at budget %u\n", budget); ++failures; }
        const CalibrationPayload second = make_payload(0xa5, 228);
        fake.write_budget = budget;
        const CalibrationJournalResult result =
            calibration_journal_save(&journal, &second, EPOCH);
        CHECK(result == CAL_JOURNAL_OK || result == CAL_JOURNAL_IO_ERROR ||
              result == CAL_JOURNAL_ACTIVATION_FAILED);
        fake.write_budget = UINT32_MAX;
        CalibrationJournal reopened;
        CHECK(open_journal(&fake, &reopened) == CAL_JOURNAL_OK);
        /* Either the old payload survived or the complete new one landed. */
        CHECK((reopened.generation == 1u &&
               memcmp(reopened.payload.data, first.data, first.length) == 0) ||
              (reopened.generation == 2u &&
               memcmp(reopened.payload.data, second.data, second.length) == 0));
    }
}

static void test_lease_and_validation(void)
{
    Fake fake;
    CalibrationJournal journal;
    init(&fake);
    CHECK(open_journal(&fake, &journal) == CAL_JOURNAL_DEFAULTS);
    const CalibrationPayload payload = make_payload(2, 228);
    fake.lease = false;
    CHECK(calibration_journal_save(&journal, &payload, EPOCH) == CAL_JOURNAL_NOT_PERMITTED);
    fake.lease = true;
    CHECK(calibration_journal_save(&journal, &payload, 0) == CAL_JOURNAL_NOT_PERMITTED);
    CHECK(calibration_journal_save(&journal, &(CalibrationPayload){.length = 0}, EPOCH) ==
          CAL_JOURNAL_INVALID);
    CHECK(calibration_journal_save(&journal, &(CalibrationPayload){.length = 3}, EPOCH) ==
          CAL_JOURNAL_INVALID);
    CHECK(calibration_journal_save(&journal,
                                   &(CalibrationPayload){.length = CAL_JOURNAL_MAX_PAYLOAD + 4},
                                   EPOCH) == CAL_JOURNAL_INVALID);
    CHECK(calibration_journal_save(NULL, &payload, EPOCH) == CAL_JOURNAL_INVALID);
}

static void test_corruption(void)
{
    const size_t offsets[] = {0, 4, 8, 12, 16, 20, 24, 32, 100, 480, 484};
    for (unsigned i = 0; i < sizeof(offsets) / sizeof(offsets[0]); ++i) {
        for (unsigned slot = 0; slot < CAL_JOURNAL_SLOT_COUNT; ++slot) {
            Fake fake;
            CalibrationJournal journal;
            init(&fake);
            CHECK(open_journal(&fake, &journal) == CAL_JOURNAL_DEFAULTS);
            const CalibrationPayload payload = make_payload(4, 228);
            CHECK(calibration_journal_save(&journal, &payload, EPOCH) == CAL_JOURNAL_OK);
            const unsigned written = journal.active_slot;
            fake.sector[written][CAL_JOURNAL_RECORD_OFFSET + offsets[i]] ^= 0x5au;
            CalibrationJournal reopened;
            CHECK(open_journal(&fake, &reopened) == CAL_JOURNAL_DEFAULTS);
            (void)slot;
        }
    }
}

static void test_profile_and_conflict(void)
{
    Fake fake;
    CalibrationJournal journal;
    init(&fake);
    CHECK(open_journal(&fake, &journal) == CAL_JOURNAL_DEFAULTS);
    const CalibrationPayload payload = make_payload(6, 228);
    CHECK(calibration_journal_save(&journal, &payload, EPOCH) == CAL_JOURNAL_OK);

    /* A different profile id must be ignored. */
    CalibrationJournal other;
    CHECK(calibration_journal_open(&other, &ops, &fake, PROFILE + 1u) == CAL_JOURNAL_DEFAULTS);

    /* Two committed records: the newest generation wins without conflict. */
    Fake conflict;
    init(&conflict);
    CalibrationJournal first;
    CHECK(open_journal(&conflict, &first) == CAL_JOURNAL_DEFAULTS);
    const CalibrationPayload p1 = make_payload(1, 228);
    CHECK(calibration_journal_save(&first, &p1, EPOCH) == CAL_JOURNAL_OK);
    CalibrationJournal second;
    CHECK(open_journal(&conflict, &second) == CAL_JOURNAL_OK);
    const CalibrationPayload p2 = make_payload(2, 228);
    CHECK(calibration_journal_save(&second, &p2, EPOCH) == CAL_JOURNAL_OK);
    CalibrationJournal third;
    CHECK(open_journal(&conflict, &third) == CAL_JOURNAL_OK);
    CHECK(third.generation == 2u);
    CHECK(memcmp(third.payload.data, p2.data, p2.length) == 0);
}

static void test_generation_exhaustion(void)
{
    Fake fake;
    CalibrationJournal journal;
    init(&fake);
    CHECK(open_journal(&fake, &journal) == CAL_JOURNAL_DEFAULTS);
    const CalibrationPayload payload = make_payload(8, 228);
    CHECK(calibration_journal_save(&journal, &payload, EPOCH) == CAL_JOURNAL_OK);
    /* Manually bump the in-memory generation to the ceiling. */
    journal.generation = UINT32_MAX;
    CHECK(calibration_journal_save(&journal, &payload, EPOCH) == CAL_JOURNAL_NOT_PERMITTED);
}

int main(void)
{
    test_defaults_and_roundtrip();
    test_power_cut_matrix();
    test_lease_and_validation();
    test_corruption();
    test_profile_and_conflict();
    test_generation_exhaustion();
    if (failures) {
        printf("calibration journal: %d failure(s)\n", failures);
        return 1;
    }
    printf("calibration journal: all checks passed\n");
    return 0;
}

