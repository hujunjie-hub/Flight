#ifndef FLIGHT_CALIBRATION_JOURNAL_H
#define FLIGHT_CALIBRATION_JOURNAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* A/B journal for the persisted sensor/RC calibration parameters.
 *
 * The two 4 KiB W25Q64 sectors reserved by spec/07 §7.1 (0x010000 and
 * 0x020000) carry the NONSAFETY_SETTINGS record in their first 64 B.  The
 * calibration record lives at offset 0x100 of each sector so both records
 * share the same A/B transaction: a save rewrites the whole sector with the
 * existing bytes preserved.
 *
 * Record layout (little-endian), 512 B:
 *   0   magic u32        'FCAL' (0x4C414346)
 *   4   wire_schema u16  1
 *   6   reserved u16     0
 *   8   profile_id u32
 *   12  generation u32   (1..UINT32_MAX, increasing)
 *   16  payload_length u32  (multiple of 4, <= CAL_JOURNAL_MAX_PAYLOAD)
 *   20  payload_crc32c u32  (over the payload bytes)
 *   24  header_crc32c u32   (over bytes 0..23)
 *   28  reserved u32     0
 *   32  payload bytes
 *   480 commit u32       0x434F4D4D ("COMM"), programmed last
 *   484 confirmed u32    0x4845414C ("HEAL"), programmed after commit readback
 *   488..511 0xFF
 *
 * CRC32C uses the reflected polynomial 0x82F63B78 with init/xorout 0xFFFFFFFF
 * (spec/08 §12).
 */
enum {
    CAL_JOURNAL_SLOT_COUNT = 2,
    CAL_JOURNAL_SECTOR_BYTES = 4096,
    CAL_JOURNAL_RECORD_OFFSET = 0x100,
    CAL_JOURNAL_RECORD_BYTES = 512,
    CAL_JOURNAL_MAX_PAYLOAD = 256
};

typedef struct {
    uint32_t length;
    uint8_t data[CAL_JOURNAL_MAX_PAYLOAD];
} CalibrationPayload;

typedef enum {
    CAL_JOURNAL_OK,
    CAL_JOURNAL_DEFAULTS,
    CAL_JOURNAL_INVALID,
    CAL_JOURNAL_NOT_PERMITTED,
    CAL_JOURNAL_IO_ERROR,
    CAL_JOURNAL_CONFLICT,
    CAL_JOURNAL_ACTIVATION_FAILED
} CalibrationJournalResult;

typedef struct {
    bool (*read)(void *context, unsigned slot, size_t offset, uint8_t *data, size_t length);
    bool (*erase)(void *context, unsigned slot);
    bool (*program)(void *context, unsigned slot, size_t offset, const uint8_t *data,
                    size_t length);
    bool (*lease_valid)(void *context, uint32_t maintenance_epoch);
} CalibrationJournalOps;

typedef struct {
    CalibrationJournalOps ops;
    void *context;
    uint32_t profile_id;
    uint32_t generation;
    unsigned active_slot;
    bool writable;
    CalibrationPayload payload;
} CalibrationJournal;

/* Read both slots and select the newest committed/confirmed valid record.
 * Returns CAL_JOURNAL_DEFAULTS when neither slot holds a valid record; the
 * caller then keeps the compiled defaults. */
CalibrationJournalResult calibration_journal_open(CalibrationJournal *journal,
                                                 const CalibrationJournalOps *ops,
                                                 void *context, uint32_t profile_id);

/* A DISARMED maintenance owner calls this. The backend must finish erase,
 * program and readback before returning. Returns NOT_PERMITTED without a valid
 * lease and never touches the active slot before the new one is committed. */
CalibrationJournalResult calibration_journal_save(CalibrationJournal *journal,
                                                  const CalibrationPayload *payload,
                                                  uint32_t maintenance_epoch);

#endif
