/* Boot reads precede Runtime owner start. After startup task_flash owns NOR. */
#include "runtime_internal.h"

#if defined(FLIGHT_NOR_LOG_ENABLE) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
#include "board_identity.h"
#include "calibration_journal/calibration_journal.h"
#include "parameter_store.h"
#include <drivers/mtd_nor.h>

static struct rt_mtd_nor_device *calibration_nor;
static CalibrationJournal journal __attribute__((section(".flash_work")));
static CalibrationPayload pending __attribute__((section(".flash_work")));
static CalibrationPayload writing __attribute__((section(".flash_work")));
static bool scanned_at_start;
static bool retry_wait;
static rt_tick_t last_attempt;
static uint32_t queued_version, saved_version, active_lease;
/* Open result, restored generation, committed generation, write result. */
static volatile uint32_t calibration_storage_probe[4];

static const uint32_t sector_addresses[] = {CAL_JOURNAL_SLOT_A, CAL_JOURNAL_SLOT_B};

static bool storage_read(void *device, unsigned slot, size_t offset, uint8_t *bytes, size_t size)
{
    return slot < CAL_JOURNAL_SLOT_COUNT && offset <= CAL_JOURNAL_SECTOR_BYTES &&
           size <= CAL_JOURNAL_SECTOR_BYTES - offset &&
           rt_mtd_nor_read(device, sector_addresses[slot] + offset, bytes, size) == (rt_ssize_t)size;
}

static bool storage_program(void *device, unsigned slot, size_t offset,
                            const uint8_t *bytes, size_t size)
{
    return slot < CAL_JOURNAL_SLOT_COUNT && offset <= CAL_JOURNAL_SECTOR_BYTES &&
           size <= CAL_JOURNAL_SECTOR_BYTES - offset &&
           rt_mtd_nor_write(device, sector_addresses[slot] + offset, bytes, size) == (rt_ssize_t)size;
}

static bool storage_erase(void *device, unsigned slot)
{
    return slot < CAL_JOURNAL_SLOT_COUNT &&
           rt_mtd_nor_erase_block(device, sector_addresses[slot], CAL_JOURNAL_SECTOR_BYTES) == RT_EOK;
}

static bool storage_lease_valid(void *device, uint32_t epoch)
{
    (void)device;
    return epoch == active_lease && runtime_bench_inhibit_active();
}

static CalibrationJournalResult open_journal(void)
{
    static const CalibrationJournalOps ops = {
        storage_read, storage_erase, storage_program, storage_lease_valid,
    };
    if (!calibration_nor) {
        rt_device_t dev = rt_device_find("nor0");
        if (!dev || dev->type != RT_Device_Class_MTD)
            return CAL_JOURNAL_IO_ERROR;
        struct rt_mtd_nor_device *nor = RT_MTD_NOR_DEVICE(dev);
        if (nor->block_size != CAL_JOURNAL_SECTOR_BYTES ||
            nor->block_start > CAL_JOURNAL_SLOT_A / CAL_JOURNAL_SECTOR_BYTES ||
            nor->block_end <= CAL_JOURNAL_SLOT_B / CAL_JOURNAL_SECTOR_BYTES)
            return CAL_JOURNAL_IO_ERROR;
        calibration_nor = nor;
    }
    return calibration_journal_open(&journal, &ops, calibration_nor, PRODUCT_PROFILE_ID);
}

void runtime_calibration_storage_load(void)
{
    if (scanned_at_start)
        return; /* The current powered session owns its live calibration. */
    scanned_at_start = true;
    const CalibrationJournalResult result = open_journal();
    calibration_storage_probe[0] = result;
    if (result == CAL_JOURNAL_OK) {
        uint32_t uid[3];
        board_hardware_uid(uid);
        if (parameter_store_restore_calibration(uid, journal.payload.data, journal.payload.length))
            calibration_storage_probe[1] = journal.generation;
        else
            calibration_storage_probe[0] = CAL_JOURNAL_INVALID;
    }
}

void runtime_calibration_storage_queue(void)
{
    if (!runtime_bench_inhibit_active())
        return;
    uint32_t uid[3];
    CalibrationPayload snapshot = {0};
    board_hardware_uid(uid);
    snapshot.length = parameter_store_encode_calibration(uid, snapshot.data, sizeof(snapshot.data));
    if (!snapshot.length)
        return;

    rt_enter_critical();
    pending = snapshot;
    if (++queued_version == 0u)
        ++queued_version;
    rt_exit_critical();
}

void runtime_calibration_storage_step(void)
{
    const rt_tick_t now = rt_tick_get();
    if (!runtime_bench_inhibit_active() ||
        (retry_wait && now - last_attempt < rt_tick_from_millisecond(2000u)))
        return;

    rt_enter_critical();
    const uint32_t version = queued_version;
    if (version != saved_version)
        writing = pending;
    rt_exit_critical();
    if (version == saved_version)
        return;

    last_attempt = now;
    CalibrationJournalResult result = open_journal();
    if (result == CAL_JOURNAL_OK || result == CAL_JOURNAL_DEFAULTS) {
        active_lease = version;
        result = calibration_journal_save(&journal, &writing, version);
        active_lease = 0u;
    }
    calibration_storage_probe[3] = result;
    retry_wait = result != CAL_JOURNAL_OK;
    if (!retry_wait) {
        saved_version = version;
        calibration_storage_probe[2] = journal.generation;
    }
}

void runtime_calibration_storage_print(void)
{
    rt_kprintf("Calibration NOR load=%u restored=%u saved=%u last_write=%u\n",
               (unsigned)calibration_storage_probe[0], (unsigned)calibration_storage_probe[1],
               (unsigned)calibration_storage_probe[2], (unsigned)calibration_storage_probe[3]);
}
#endif
