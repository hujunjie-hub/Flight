/* Boot reads precede Runtime owner start. After startup task_flash owns NOR. */
#include "runtime_internal.h"

#if defined(FLIGHT_NOR_LOG_ENABLE) && !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
#include "board_identity.h"
#include "calibration_journal/calibration_journal.h"
#include "control_interface.h"
#include "fms_contract/fms_contract.h"
#include "parameter_store.h"
#include "ports/nor_storage.h"

static NorRegion calibration_regions[CAL_JOURNAL_SLOT_COUNT];
static CalibrationJournal journal __attribute__((section(".flash_work")));
static CalibrationPayload pending __attribute__((section(".flash_work")));
static CalibrationPayload writing __attribute__((section(".flash_work")));
static bool scanned_at_start;
static bool retry_wait;
static rt_tick_t last_attempt;
static uint32_t queued_version, saved_version, active_lease;
enum { CALIBRATION_READ_ATTEMPTS = 3u, CALIBRATION_READ_RETRY_MS = 20u };
/* Open result, restored generation, committed generation, write result. */
static volatile uint32_t calibration_storage_probe[4];

/* Each journal owns both erase units. Replay ends at 0x108000. */
static const NorRegionId calibration_sectors[] = {NOR_CALIBRATION_A, NOR_CALIBRATION_B};
static const NorRegionId tuning_sectors[] = {NOR_TUNING_A, NOR_TUNING_B};
/* Boot and task_flash use the same journal scratch, one store at a time. */
static CalibrationPayload tuning_pending;
static uint32_t tuning_hash, tuning_queued, tuning_saved, tuning_lease;
static rt_tick_t tuning_edit_tick, tuning_attempt_tick;
static unsigned tuning_status;
static CalibrationJournalResult tuning_load_result;

static bool storage_read(void *context, unsigned slot, size_t offset, uint8_t *bytes, size_t size)
{
    (void)context;
    return slot < CAL_JOURNAL_SLOT_COUNT && offset <= CAL_JOURNAL_SECTOR_BYTES &&
           size <= CAL_JOURNAL_SECTOR_BYTES - offset &&
           nor_region_read(&calibration_regions[slot], (uint32_t)offset, bytes, size);
}

static bool storage_program(void *context, unsigned slot, size_t offset,
                            const uint8_t *bytes, size_t size)
{
    (void)context;
    return slot < CAL_JOURNAL_SLOT_COUNT && offset <= CAL_JOURNAL_SECTOR_BYTES &&
           size <= CAL_JOURNAL_SECTOR_BYTES - offset &&
           nor_region_program(&calibration_regions[slot], (uint32_t)offset, bytes, size);
}

static bool storage_erase(void *context, unsigned slot)
{
    (void)context;
    return slot < CAL_JOURNAL_SLOT_COUNT &&
           nor_region_erase(&calibration_regions[slot], 0u);
}

static bool tuning_disarmed(void)
{
    FmsStateSnapshot fms;
    PreArmCheckResult prearm;
    return runtime_bench_inhibit_active() && runtime_get_fms(&fms, &prearm) == STATUS_OK &&
           runtime_data_header_is_current(&fms.header, runtime_now_us()) &&
           fms.arm_state == ARM_STATE_DISARMED;
}

static bool storage_lease_valid(void *context, uint32_t epoch)
{
    if (context == tuning_sectors)
        return epoch == tuning_lease && tuning_disarmed();
    return epoch == active_lease && runtime_bench_inhibit_active();
}

static CalibrationJournalResult open_journal(const NorRegionId sectors[CAL_JOURNAL_SLOT_COUNT])
{
    static const CalibrationJournalOps ops = {
        storage_read, storage_erase, storage_program, storage_lease_valid,
    };
    for (unsigned i = 0; i < CAL_JOURNAL_SLOT_COUNT; ++i) {
        if (!nor_region_open(&calibration_regions[i], sectors[i]))
            return CAL_JOURNAL_IO_ERROR;
    }
    return calibration_journal_open(&journal, &ops, (void *)sectors, PRODUCT_PROFILE_ID);
}

void runtime_calibration_storage_load(void)
{
    if (scanned_at_start)
        return; /* The current powered session owns its live calibration. */
    CalibrationJournalResult result = CAL_JOURNAL_IO_ERROR;
    for (unsigned attempt = 0; attempt < CALIBRATION_READ_ATTEMPTS && !runtime_start_cancelled(); ++attempt) {
        if (attempt)
            rt_thread_mdelay(CALIBRATION_READ_RETRY_MS);
        if (runtime_start_cancelled())
            break;
        result = open_journal(calibration_sectors);
        if (result != CAL_JOURNAL_IO_ERROR)
            break;
    }
    calibration_storage_probe[0] = result;
    if (result == CAL_JOURNAL_IO_ERROR)
        return; /* A later Runtime start can recover a temporary NOR outage. */
    scanned_at_start = true;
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
    /* A locally accepted calibration supersedes older data still on NOR. */
    scanned_at_start = true;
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
    CalibrationJournalResult result = open_journal(calibration_sectors);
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
    rt_kprintf("Tuning NOR load=%u state=%u (0=no edits, 1=pending, 2=saved, 3=write error)\n",
               (unsigned)tuning_load_result, runtime_tuning_storage_status(NULL));
}

void runtime_tuning_storage_load(uint32_t config_hash)
{
    tuning_hash = config_hash;
    tuning_queued = tuning_saved = tuning_status = 0u;
    tuning_load_result = open_journal(tuning_sectors);
    if (tuning_load_result == CAL_JOURNAL_OK) {
        uint32_t uid[3];
        board_hardware_uid(uid);
        if (!parameter_store_restore_tuning(uid, tuning_hash, journal.payload.data,
                                            journal.payload.length, controller_apply_payload))
            tuning_load_result = CAL_JOURNAL_INVALID;
    }
}

void runtime_tuning_storage_queue(void)
{
    if (!runtime_bench_inhibit_active())
        return;
    uint32_t uid[3];
    board_hardware_uid(uid);
    CalibrationPayload snapshot = {0};
    snapshot.length = parameter_store_encode_tuning(uid, tuning_hash, snapshot.data,
                                                     sizeof(snapshot.data));
    rt_enter_critical();
    if (!snapshot.length) {
        tuning_status = 3u;
        rt_exit_critical();
        return;
    }
    tuning_pending = snapshot;
    if (++tuning_queued == 0u)
        ++tuning_queued;
    tuning_edit_tick = rt_tick_get();
    tuning_status = 1u;
    rt_exit_critical();
}

unsigned runtime_tuning_storage_status(uint32_t *revision)
{
    rt_base_t level = rt_hw_interrupt_disable();
    const unsigned status = tuning_status;
    if (revision)
        *revision = tuning_queued;
    rt_hw_interrupt_enable(level);
    return status;
}

void runtime_tuning_storage_step(void)
{
    const rt_tick_t now = rt_tick_get();
    if (!tuning_disarmed())
        return;
    rt_enter_critical();
    const uint32_t version = tuning_queued;
    const bool ready = version != tuning_saved &&
        now - tuning_edit_tick >= rt_tick_from_millisecond(1000u) &&
        (tuning_status != 3u || now - tuning_attempt_tick >= rt_tick_from_millisecond(2000u));
    if (ready)
        writing = tuning_pending;
    rt_exit_critical();
    if (!ready)
        return;

    CalibrationJournalResult result = open_journal(tuning_sectors);
    if (result == CAL_JOURNAL_OK || result == CAL_JOURNAL_DEFAULTS) {
        tuning_lease = version;
        result = calibration_journal_save(&journal, &writing, version);
        tuning_lease = 0u;
    }
    rt_enter_critical();
    tuning_attempt_tick = rt_tick_get();
    if (result == CAL_JOURNAL_OK)
        tuning_saved = version;
    if (version == tuning_queued)
        tuning_status = result == CAL_JOURNAL_OK ? 2u : 3u;
    rt_exit_critical();
}
#endif
