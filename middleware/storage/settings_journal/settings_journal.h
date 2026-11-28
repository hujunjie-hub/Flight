#ifndef FLIGHT_SETTINGS_JOURNAL_H
#define FLIGHT_SETTINGS_JOURNAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { SETTINGS_JOURNAL_SLOT_COUNT = 2, SETTINGS_JOURNAL_RECORD_BYTES = 36 };

typedef struct {
    uint8_t log_detail_level;
    uint8_t telem_debug_div;
} SettingsValues;

typedef enum {
    SETTINGS_OK,
    SETTINGS_UNCHANGED,
    SETTINGS_INVALID,
    SETTINGS_NOT_PERMITTED,
    SETTINGS_IO_ERROR,
    SETTINGS_CONFLICT,
    SETTINGS_ACTIVATION_FAILED
} SettingsJournalResult;

typedef struct {
    bool (*read)(void *, unsigned slot, size_t offset, uint8_t *, size_t);
    bool (*erase)(void *, unsigned slot);
    bool (*program)(void *, unsigned slot, size_t offset, const uint8_t *, size_t);
    bool (*lease_valid)(void *, uint32_t maintenance_epoch);
    bool (*activate)(void *, SettingsValues);
    void (*restore)(void *, SettingsValues);
} SettingsJournalOps;

typedef struct {
    SettingsJournalOps ops;
    void *context;
    SettingsValues values;
    uint64_t generation;
    uint32_t profile_id;
    unsigned active_slot;
    bool writable;
} SettingsJournal;

/* The maintenance owner calls this after checking the firmware's profile and
 * CORE identity. Opening only reads the store and returns the selected view. */
SettingsJournalResult settings_journal_open(SettingsJournal *, const SettingsJournalOps *,
                                            void *context, uint32_t profile_id);

/* The serialized maintenance owner supplies a DISARMED lease. The backend
 * must finish program/erase before returning, including any error handling.
 * restore() discards a trial activation and reinstates the previous view. */
SettingsJournalResult settings_journal_save(SettingsJournal *, SettingsValues,
                                            uint32_t maintenance_epoch);

#endif
