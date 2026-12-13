#include "runtime_internal.h"
#include "calibration_journal/calibration_journal.h"
#include <drivers/mtd_nor.h>
#include <assert.h>
#include <stdio.h>
#include <string.h>

static unsigned opens, restores, waits, failures;
static struct rt_mtd_nor_device device = {
    .parent.type = RT_Device_Class_MTD,
    .block_size = CAL_JOURNAL_SECTOR_BYTES, .block_end = 2048u
};

rt_device_t rt_device_find(const char *name)
{
    assert(strcmp(name, "nor0") == 0);
    return &device.parent;
}

rt_ssize_t rt_mtd_nor_read(struct rt_mtd_nor_device *dev, rt_off_t addr, uint8_t *data, rt_size_t size)
{
    (void)dev; (void)addr; (void)data; (void)size;
    assert(0 && "open is injected at the journal boundary");
    return -RT_EIO;
}

rt_ssize_t rt_mtd_nor_write(struct rt_mtd_nor_device *dev, rt_off_t addr, const uint8_t *data, rt_size_t size)
{
    (void)dev; (void)addr; (void)data; (void)size;
    assert(0 && "startup recovery is read only");
    return -RT_EIO;
}

rt_err_t rt_mtd_nor_erase_block(struct rt_mtd_nor_device *dev, rt_off_t addr, rt_size_t size)
{
    (void)dev; (void)addr; (void)size;
    assert(0 && "startup recovery is read only");
    return -RT_EIO;
}

bool runtime_bench_inhibit_active(void) { return false; }
int runtime_start_cancelled(void) { return 0; }
Status runtime_get_fms(FmsStateSnapshot *fms, PreArmCheckResult *prearm)
{ (void)fms; (void)prearm; return STATUS_NOT_READY; }
int runtime_data_header_is_current(const ContractHeader *header, uint64_t now)
{ (void)header; (void)now; return 0; }
Status clock_now_us(uint64_t *out) { *out = 1u; return STATUS_OK; }
rt_err_t rt_thread_mdelay(rt_int32_t ms) { assert(ms == 20); ++waits; return RT_EOK; }
void board_hardware_uid(uint32_t words[3]) { words[0] = 1u; words[1] = 2u; words[2] = 3u; }

int parameter_store_restore_calibration(const uint32_t uid[3], const uint8_t *record, size_t length)
{
    assert(uid[0] == 1u && uid[1] == 2u && uid[2] == 3u);
    assert(length == 4u && record[0] == 0x5au);
    ++restores;
    return 1;
}

CalibrationJournalResult calibration_journal_open(CalibrationJournal *journal,
    const CalibrationJournalOps *ops, void *context, uint32_t profile)
{
    assert(ops && context && profile == PRODUCT_PROFILE_ID);
    ++opens;
    if (failures) {
        --failures;
        return CAL_JOURNAL_IO_ERROR;
    }
    journal->generation = 1u;
    journal->payload.length = 4u;
    journal->payload.data[0] = 0x5au;
    return CAL_JOURNAL_OK;
}

int main(void)
{
    failures = 4u;
    runtime_calibration_storage_load();
    assert(opens == 3u && waits == 2u && restores == 0u);
    runtime_calibration_storage_load();
    assert(opens == 5u && waits == 3u && restores == 1u);
    runtime_calibration_storage_load();
    assert(opens == 5u && restores == 1u);
    puts("NOR calibration: bounded read retries and recovery across Runtime starts PASS");
    return 0;
}
