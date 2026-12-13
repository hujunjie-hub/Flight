#include "event_journal.h"
#include "base_types/byte_order.h"
#include <rtthread.h>
#include <string.h>

enum { CRC_OFFSET = JOURNAL_DATA_BYTES, COMMIT_OFFSET = 60, COMMIT_WORD = 0x434f4d4d,
       JOURNAL_READ_BYTES = 256 };

static uint32_t crc32c(const uint8_t *data)
{
    uint32_t crc = UINT32_MAX;
    for (unsigned i = 0; i < JOURNAL_DATA_BYTES; ++i)
    {
        crc ^= data[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1u) ? UINT32_C(0x82f63b78) : 0u);
    }
    return ~crc;
}

static uint64_t read_le(const uint8_t *data, unsigned length)
{
    uint64_t value = 0;
    while (length)
        value = (value << 8) | data[--length];
    return value;
}

static bool erased(const uint8_t *data, unsigned length)
{
    for (unsigned i = 0; i < length; ++i)
        if (data[i] != 0xffu)
            return false;
    return true;
}

static bool read_exact(EventJournal *journal, uint32_t address, uint8_t *data, unsigned length)
{
    return nor_region_read(&journal->region, address, data, length);
}

static uint64_t sector_generation(const uint8_t *data)
{
    if (memcmp(data, "FSEC\1\0\1\0", 8) != 0 ||
        read_le(data + COMMIT_OFFSET, 4) != COMMIT_WORD ||
        read_le(data + CRC_OFFSET, 4) != crc32c(data))
        return 0;
    return read_le(data + 8, 8);
}

static bool committed_event(const uint8_t *slot)
{
    return memcmp(slot, "FEVT", 4u) == 0 &&
           read_le(slot + COMMIT_OFFSET, 4) == COMMIT_WORD &&
           read_le(slot + CRC_OFFSET, 4) == crc32c(slot);
}

static bool commit_slot(EventJournal *journal, uint32_t address, uint8_t *data)
{
    uint8_t check[JOURNAL_SLOT_BYTES];
    store_le32(data + CRC_OFFSET, crc32c(data));
    store_le32(data + COMMIT_OFFSET, COMMIT_WORD);
    /* Read back even on a reported write error: the device may have finished. */
    (void)nor_region_program(&journal->region, address, data, COMMIT_OFFSET);
    if (!read_exact(journal, address, check, sizeof(check)) ||
        memcmp(check, data, COMMIT_OFFSET) != 0 ||
        !erased(check + COMMIT_OFFSET, sizeof(check) - COMMIT_OFFSET))
        return false;
    (void)nor_region_program(&journal->region, address + COMMIT_OFFSET,
                           data + COMMIT_OFFSET, sizeof(check) - COMMIT_OFFSET);
    return read_exact(journal, address, check, sizeof(check)) &&
           memcmp(check, data, sizeof(check)) == 0;
}

bool event_journal_open(EventJournal *journal)
{
    uint8_t page[JOURNAL_READ_BYTES];
    *journal = (EventJournal){.next_offset = JOURNAL_SECTOR_BYTES};
    if (!nor_region_open(&journal->region, NOR_EVENTS))
        return false;
    const uint32_t end = nor_region_size(NOR_EVENTS);
    bool ambiguous = false;
    for (uint32_t address = 0u; address < end; address += JOURNAL_SECTOR_BYTES)
    {
        if (!read_exact(journal, address, page, JOURNAL_SLOT_BYTES))
            return false;
        const uint64_t generation = sector_generation(page);
        if (generation > journal->generation)
        {
            journal->generation = generation;
            journal->sector = address;
            ambiguous = false;
        }
        else if (generation && generation == journal->generation)
            ambiguous = true;
        if ((address / JOURNAL_SECTOR_BYTES) % 8u == 7u)
            rt_thread_mdelay(1);
    }
    if (ambiguous)
        return false;
    if (!journal->generation)
        return true;

    journal->next_offset = JOURNAL_SLOT_BYTES;
    for (uint32_t offset = 0; offset < JOURNAL_SECTOR_BYTES; offset += sizeof(page))
    {
        if (!read_exact(journal, journal->sector + offset, page, sizeof(page)))
            return false;
        for (unsigned i = offset ? 0u : JOURNAL_SLOT_BYTES; i < sizeof(page); i += JOURNAL_SLOT_BYTES) {
            const uint8_t *slot = page + i;
            if (!erased(slot, JOURNAL_SLOT_BYTES))
                journal->next_offset = offset + i + JOURNAL_SLOT_BYTES;
            if (committed_event(slot)) {
                memcpy(journal->last_record, slot, JOURNAL_DATA_BYTES);
                journal->has_last_record = true;
            }
        }
    }
    return true;
}

static bool check_erased(EventJournal *journal, uint32_t address, bool *blank)
{
    uint8_t page[JOURNAL_READ_BYTES];
    *blank = false;
    for (unsigned offset = 0; offset < JOURNAL_SECTOR_BYTES; offset += sizeof(page))
    {
        if (!read_exact(journal, address + offset, page, sizeof(page)))
            return false;
        if (!erased(page, sizeof(page)))
            return true;
    }
    *blank = true;
    return true;
}

static bool check_reclaimable(EventJournal *journal, uint32_t address, bool *reclaimable)
{
    uint8_t page[JOURNAL_READ_BYTES];
    *reclaimable = false;
    for (unsigned offset = 0; offset < JOURNAL_SECTOR_BYTES; offset += sizeof(page)) {
        if (!read_exact(journal, address + offset, page, sizeof(page)))
            return false;
        for (unsigned i = offset ? 0u : JOURNAL_SLOT_BYTES; i < sizeof(page); i += JOURNAL_SLOT_BYTES) {
            if (committed_event(page + i))
                return true;
        }
    }
    *reclaimable = true;
    return true;
}

static bool next_sector(EventJournal *journal)
{
    uint8_t slot[JOURNAL_SLOT_BYTES];
    const uint32_t end = nor_region_size(NOR_EVENTS);
    uint32_t address = journal->generation ? journal->sector + JOURNAL_SECTOR_BYTES : 0u;
    uint32_t oldest_address = UINT32_MAX;
    uint64_t oldest = journal->generation;
    uint32_t target = UINT32_MAX;
    uint32_t interrupted = UINT32_MAX;
    if (journal->generation == UINT64_MAX)
        return false;
    for (unsigned count = 0; count < end / JOURNAL_SECTOR_BYTES; ++count)
    {
        if (address == end)
            address = 0u;
        if (!read_exact(journal, address, slot, sizeof(slot)))
            return false;
        if (erased(slot, sizeof(slot)))
        {
            bool blank;
            if (!check_erased(journal, address, &blank))
                return false;
            if (blank)
            {
                target = address;
                break;
            }
        }
        const uint64_t generation = sector_generation(slot);
        if (generation && generation < oldest)
        {
            oldest = generation;
            oldest_address = address;
        }
        if (interrupted == UINT32_MAX && !generation && read_le(slot + COMMIT_OFFSET, 4) != COMMIT_WORD) {
            /* An interrupted sector header is reusable if it has no committed
             * records. A damaged header above surviving records is preserved. */
            bool reclaimable;
            if (!check_reclaimable(journal, address, &reclaimable))
                return false;
            if (reclaimable)
                interrupted = address;
        }
        if (count % 8u == 7u)
            rt_thread_mdelay(1);
        address += JOURNAL_SECTOR_BYTES;
    }
    if (target == UINT32_MAX)
    {
        bool blank;
        target = interrupted != UINT32_MAX ? interrupted : oldest_address;
        if (target == UINT32_MAX || !nor_region_erase(&journal->region, target) ||
            !check_erased(journal, target, &blank) || !blank)
            return false;
    }
    memset(slot, 0xff, sizeof(slot));
    memcpy(slot, "FSEC\1\0\1\0", 8);
    store_le64(slot + 8, journal->generation + 1u);
    if (!commit_slot(journal, target, slot))
        return false;
    journal->sector = target;
    journal->generation++;
    journal->next_offset = JOURNAL_SLOT_BYTES;
    return true;
}

bool event_journal_append(EventJournal *journal, const uint8_t body[JOURNAL_DATA_BYTES])
{
    uint8_t slot[JOURNAL_SLOT_BYTES];
    if (journal->has_last_record && memcmp(journal->last_record, body, JOURNAL_DATA_BYTES) == 0)
        return true;
    if (journal->next_offset == JOURNAL_SECTOR_BYTES && !next_sector(journal))
        return false;
    memcpy(slot, body, JOURNAL_DATA_BYTES);
    if (!commit_slot(journal, journal->sector + journal->next_offset, slot))
        return false;
    memcpy(journal->last_record, body, JOURNAL_DATA_BYTES);
    journal->has_last_record = true;
    journal->next_offset += JOURNAL_SLOT_BYTES;
    return true;
}
