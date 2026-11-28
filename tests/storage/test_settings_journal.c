#include "settings_journal/settings_journal.h"
#include <stdio.h>
#include <string.h>

enum { PROFILE = 0x010001, MAINTENANCE_EPOCH = 17 };
static unsigned checks, failures;
#define CHECK(condition) do {                                              \
    ++checks;                                                              \
    if (!(condition)) {                                                    \
        ++failures;                                                        \
        printf("FAIL line %d: %s\n", __LINE__, #condition);                 \
    }                                                                      \
} while (0)

typedef struct {
    uint8_t slot[2][SETTINGS_JOURNAL_RECORD_BYTES];
    SettingsValues applied;
    int remaining_bytes;
    unsigned erases;
    bool connected, have_lease, reject_trial, expire_on_activation, report_write_error;
} Fixture;

static bool read_slot(void *context, unsigned slot, size_t offset,
                      uint8_t *data, size_t size)
{
    Fixture *f = context;
    if (!f->connected || slot >= 2u || offset + size > sizeof(f->slot[slot]))
        return false;
    memcpy(data, f->slot[slot] + offset, size);
    return true;
}

static bool consume_byte(Fixture *f)
{
    if (f->remaining_bytes == 0)
        f->connected = false;
    if (!f->connected)
        return false;
    if (f->remaining_bytes > 0)
        --f->remaining_bytes;
    return true;
}

static bool erase_slot(void *context, unsigned slot)
{
    Fixture *f = context;
    ++f->erases;
    for (unsigned i = 0; i < SETTINGS_JOURNAL_RECORD_BYTES; ++i) {
        if (!consume_byte(f))
            return false;
        f->slot[slot][i] = 0xff;
    }
    return true;
}

static bool program_slot(void *context, unsigned slot, size_t offset,
                         const uint8_t *data, size_t size)
{
    Fixture *f = context;
    for (size_t i = 0; i < size; ++i) {
        if (!consume_byte(f))
            return false;
        f->slot[slot][offset + i] &= data[i];
    }
    return !f->report_write_error;
}

static bool lease_valid(void *context, uint32_t epoch)
{
    return ((Fixture *)context)->have_lease && epoch == MAINTENANCE_EPOCH;
}

static bool activate(void *context, SettingsValues values)
{
    Fixture *f = context;
    f->applied = values;
    if (f->expire_on_activation)
        f->have_lease = false;
    return !f->reject_trial;
}

static void restore(void *context, SettingsValues values)
{
    ((Fixture *)context)->applied = values;
}

static const SettingsJournalOps ops = {
    read_slot, erase_slot, program_slot, lease_valid, activate, restore
};

static bool equal(SettingsValues a, SettingsValues b)
{
    return a.log_detail_level == b.log_detail_level &&
           a.telem_debug_div == b.telem_debug_div;
}

int main(void)
{
    const SettingsValues defaults = {1, 1}, older = {0, 2}, first = {2, 4}, second = {3, 8};
    Fixture initial = { .remaining_bytes = -1, .connected = true, .have_lease = true };
    SettingsJournal journal;
    memset(initial.slot, 0xff, sizeof(initial.slot));
    CHECK(settings_journal_open(&journal, &ops, &initial, PROFILE) == SETTINGS_OK);
    CHECK(equal(journal.values, defaults));
    CHECK(settings_journal_save(&journal, defaults, MAINTENANCE_EPOCH) == SETTINGS_UNCHANGED);
    CHECK(settings_journal_save(&journal, first, 0) == SETTINGS_NOT_PERMITTED);
    CHECK(settings_journal_save(&journal, (SettingsValues){4, 0}, MAINTENANCE_EPOCH) == SETTINGS_INVALID);
    CHECK(initial.erases == 0u);
    CHECK(settings_journal_save(&journal, older, MAINTENANCE_EPOCH) == SETTINGS_OK);
    initial.report_write_error = true;
    CHECK(settings_journal_save(&journal, first, MAINTENANCE_EPOCH) == SETTINGS_OK);
    initial.report_write_error = false;
    CHECK(equal(initial.applied, first) && journal.generation == 2);

    /* Test every byte interval through erase, body, commit and confirmation. */
    for (unsigned cut = 0; cut < 2u * SETTINGS_JOURNAL_RECORD_BYTES; ++cut) {
        Fixture f = initial;
        CHECK(settings_journal_open(&journal, &ops, &f, PROFILE) == SETTINGS_OK);
        f.remaining_bytes = (int)cut;
        CHECK(settings_journal_save(&journal, second, MAINTENANCE_EPOCH) == SETTINGS_IO_ERROR);
        f.connected = true;
        f.remaining_bytes = -1;
        CHECK(settings_journal_open(&journal, &ops, &f, PROFILE) == SETTINGS_OK);
        CHECK(journal.generation == 2 && equal(journal.values, first));
    }

    Fixture f = initial;
    CHECK(settings_journal_open(&journal, &ops, &f, PROFILE) == SETTINGS_OK);
    f.reject_trial = true;
    CHECK(settings_journal_save(&journal, second, MAINTENANCE_EPOCH) == SETTINGS_ACTIVATION_FAILED);
    CHECK(equal(journal.values, first) && equal(f.applied, first));
    CHECK(settings_journal_open(&journal, &ops, &f, PROFILE) == SETTINGS_OK);
    CHECK(equal(journal.values, first));
    f.reject_trial = false;
    f.expire_on_activation = true;
    CHECK(settings_journal_save(&journal, second, MAINTENANCE_EPOCH) == SETTINGS_NOT_PERMITTED);
    CHECK(equal(f.applied, first));
    f.expire_on_activation = false;
    f.have_lease = true;
    CHECK(settings_journal_save(&journal, second, MAINTENANCE_EPOCH) == SETTINGS_OK);
    CHECK(settings_journal_open(&journal, &ops, &f, PROFILE) == SETTINGS_OK);
    CHECK(journal.generation == 3 && equal(journal.values, second));

    const unsigned active_slot = journal.active_slot;
    f.slot[active_slot][20] ^= 1u;
    CHECK(settings_journal_open(&journal, &ops, &f, PROFILE) == SETTINGS_OK);
    CHECK(equal(journal.values, first));
    CHECK(settings_journal_open(&journal, &ops, &f, PROFILE + 1) == SETTINGS_OK);
    CHECK(equal(journal.values, defaults));
    f.connected = false;
    CHECK(settings_journal_open(&journal, &ops, &f, PROFILE) == SETTINGS_IO_ERROR);
    CHECK(settings_journal_save(&journal, second, MAINTENANCE_EPOCH) == SETTINGS_IO_ERROR);

    Fixture conflict = initial;
    memset(conflict.slot, 0xff, sizeof(conflict.slot));
    CHECK(settings_journal_open(&journal, &ops, &conflict, PROFILE) == SETTINGS_OK);
    CHECK(settings_journal_save(&journal, older, MAINTENANCE_EPOCH) == SETTINGS_OK);
    CHECK(settings_journal_save(&journal, second, MAINTENANCE_EPOCH) == SETTINGS_OK);
    memcpy(initial.slot[0], conflict.slot[journal.active_slot], SETTINGS_JOURNAL_RECORD_BYTES);
    CHECK(settings_journal_open(&journal, &ops, &initial, PROFILE) == SETTINGS_CONFLICT);
    CHECK(equal(journal.values, defaults));
    CHECK(settings_journal_save(&journal, first, MAINTENANCE_EPOCH) == SETTINGS_IO_ERROR);
    printf("TEST-V191-PARAM: %u checks, %u failures\n", checks, failures);
    return failures != 0u;
}
