#ifndef EVENT_JOURNAL_H
#define EVENT_JOURNAL_H

#include "ports/nor_storage.h"

enum {
    JOURNAL_SECTOR_BYTES = NOR_ERASE_BYTES,
    JOURNAL_SLOT_BYTES = 64,
    JOURNAL_DATA_BYTES = 56
};

typedef struct {
    NorRegion region;
    uint64_t generation;
    uint32_t sector;
    uint32_t next_offset;
    uint8_t last_record[JOURNAL_DATA_BYTES];
    bool has_last_record;
} EventJournal;

/* Single writer. Reopening after an ambiguous append and retrying the same
 * last record is idempotent. */
bool event_journal_open(EventJournal *journal);
bool event_journal_append(EventJournal *journal, const uint8_t body[JOURNAL_DATA_BYTES]);

#endif
