#include "drivers/mtd_nor.h"
#include "event_journal/event_journal.h"
#include "board_identity.h"
#include "runtime_internal.h"
#include "task_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

enum { JOURNAL_BEGIN = 0x040000, JOURNAL_END = 0x100000 };
static uint8_t flash[JOURNAL_END - JOURNAL_BEGIN];
static struct rt_mtd_nor_device nor = {
    .parent.type = RT_Device_Class_MTD, .block_size = JOURNAL_SECTOR_BYTES,
    .block_end = JOURNAL_END / JOURNAL_SECTOR_BYTES
};
static unsigned popped, committed, retry_waits;
static unsigned read_calls;
static bool short_page;
static bool running;
static bool lose_read;
static bool wrote_torn_boot, wrote_event;
static bool expect_reclaim;
static uint32_t backup[BOARD_FAULT_RECORD_WORDS];
static uint64_t boot_id = UINT64_C(0xfedcba9800000004);
static uint64_t now_us = UINT64_C(0x1234567800000064);
static bool clock_failed;
static bool reject_ack;
static uint32_t erased_address;
RuntimeStats runtime_stats;

rt_device_t rt_device_find(const char *name)
{
    assert(strcmp(name, "nor0") == 0);
    return &nor.parent;
}

rt_ssize_t rt_mtd_nor_read(struct rt_mtd_nor_device *device, rt_off_t address,
                          uint8_t *data, rt_size_t length)
{
    assert(device == &nor && address >= JOURNAL_BEGIN && address + (rt_off_t)length <= JOURNAL_END);
    ++read_calls;
    if (lose_read) {
        lose_read = false;
        return -RT_EIO;
    }
    memcpy(data, flash + (address - JOURNAL_BEGIN), length);
    if (short_page && length == 256u)
        return (rt_ssize_t)(length - 1u);
    return (rt_ssize_t)length;
}

rt_ssize_t rt_mtd_nor_write(struct rt_mtd_nor_device *device, rt_off_t address,
                           const uint8_t *data, rt_size_t length)
{
    assert(device == &nor && address >= JOURNAL_BEGIN && address + (rt_off_t)length <= JOURNAL_END);
    uint8_t *dst = flash + (address - JOURNAL_BEGIN);
    if (!wrote_torn_boot && length == 60u && memcmp(data, "FEVT", 4u) == 0 && data[6] == 1u) {
        wrote_torn_boot = true;
        dst[0] &= data[0];
        return -RT_EIO;
    }
    for (size_t i = 0; i < length; ++i)
        dst[i] &= data[i];
    if (length == 4u && memcmp(dst - 60u, "FEVT", 4u) == 0) {
        ++committed;
        if (dst[-54] == 2u && dst[-32] != 0u && !wrote_event) {
            wrote_event = true;
            lose_read = true;
        }
    }
    return (rt_ssize_t)length;
}

rt_err_t rt_mtd_nor_erase_block(struct rt_mtd_nor_device *device, rt_off_t address, rt_size_t length)
{
    assert(expect_reclaim && device == &nor && length == JOURNAL_SECTOR_BYTES);
    assert(address > JOURNAL_BEGIN && address + (rt_off_t)length <= JOURNAL_END);
    assert(erased_address == 0u);
    erased_address = (uint32_t)address;
    memset(flash + (address - JOURNAL_BEGIN), 0xff, length);
    return RT_EOK;
}

Status clock_read(ClockInstant *clock)
{
    if (clock_failed)
        return STATUS_NOT_READY;
    *clock = (ClockInstant){.monotonic_us = now_us, .boot_id = boot_id, .time_epoch = 1u};
    return STATUS_OK;
}

uint32_t board_reset_flags(void) { return 0x8u; }
uint64_t board_boot_id(void) { return boot_id; }

rt_base_t rt_hw_interrupt_disable(void) { return 0; }
void rt_hw_interrupt_enable(rt_base_t level) { assert(level == 0); }

void board_fault_record_read(uint32_t words[BOARD_FAULT_RECORD_WORDS])
{
    memcpy(words, backup, sizeof(backup));
}

bool board_fault_record_write(const uint32_t words[BOARD_FAULT_RECORD_WORDS])
{
    if (words) {
        memcpy(backup, words, sizeof(backup));
    } else {
        if (reject_ack) {
            reject_ack = false;
            return false;
        }
        backup[0] = 0u;
    }
    return true;
}

int runtime_running(void) { return running; }
bool runtime_nor_writes_allowed(void) { return running; }

bool runtime_data_take_critical_event(RuntimeEvent *event)
{
    if (popped == 2u) {
        running = false;
        return false;
    }
    *event = (RuntimeEvent){.boot_id = 5u, .time_epoch = 1u, .event_id = ++popped};
    return true;
}

rt_err_t rt_thread_mdelay(rt_int32_t milliseconds)
{
    if (milliseconds == 50 && !runtime_stats.nor_recording) {
        ++retry_waits;
        assert(retry_waits <= 130u);
    }
    return RT_EOK;
}

static void test_header_reclaim_preserves_committed_events(void)
{
    /* Keep the earlier committed records but damage their sector header.
     * Fill the rest of the region with interrupted sector preparations. */
    flash[60] = 0u;
    for (unsigned offset = JOURNAL_SECTOR_BYTES; offset < sizeof(flash); offset += JOURNAL_SECTOR_BYTES)
        flash[offset] = 'F';
    uint8_t old_events[JOURNAL_SECTOR_BYTES - JOURNAL_SLOT_BYTES];
    memcpy(old_events, flash + JOURNAL_SLOT_BYTES, sizeof(old_events));
    expect_reclaim = true;
    EventJournal journal;
    assert(event_journal_open(&journal) && journal.generation == 0u);
    uint8_t event[JOURNAL_DATA_BYTES] = "FEVT\1\0\2";
    event[28] = 3u;
    assert(event_journal_append(&journal, event));
    assert(erased_address == JOURNAL_BEGIN + JOURNAL_SECTOR_BYTES);
    assert(memcmp(old_events, flash + JOURNAL_SLOT_BYTES, sizeof(old_events)) == 0);
    assert(event_journal_open(&journal));
    assert(journal.has_last_record && journal.last_record[28] == 3u);
}

int main(void)
{
    NorRegion event_area;
    uint8_t byte = 0u;
    assert(nor_region_open(&event_area, NOR_EVENTS));
    assert(nor_region_size(NOR_EVENTS) == sizeof(flash));
    assert(!nor_region_read(&event_area, sizeof(flash), &byte, 1u));
    assert(!nor_region_program(&event_area, sizeof(flash) - 1u, &byte, 2u));
    assert(!nor_region_erase(&event_area, 1u));
    assert(!nor_region_erase(&event_area, sizeof(flash)));
    assert(read_calls == 0u);
    RuntimeEvent shutdown;
    assert(!runtime_read_shutdown_fault(&shutdown));
    runtime_record_shutdown_fault(RUNTIME_SUPERVISOR_TASK_EXIT, now_us - 5u);
    runtime_record_shutdown_fault(RUNTIME_SUPERVISOR_WATCHDOG_FAILED, now_us);
    assert(runtime_read_shutdown_fault(&shutdown));
    assert(shutdown.reason_code == RUNTIME_SUPERVISOR_TASK_EXIT && shutdown.event_id == 0u);
    assert(shutdown.boot_id == boot_id && shutdown.time_us == now_us - 5u && shutdown.time_epoch == 1u);
    backup[3] ^= 1u;
    assert(!runtime_read_shutdown_fault(&shutdown));
    backup[0] = 0u;
    assert(!runtime_read_shutdown_fault(&shutdown));
    clock_failed = true;
    runtime_record_shutdown_fault(RUNTIME_SUPERVISOR_CLOCK_FAILED, 0u);
    clock_failed = false;
    assert(runtime_read_shutdown_fault(&shutdown));
    assert(shutdown.boot_id == boot_id && shutdown.time_us == 0u && shutdown.time_epoch == 0u);
    assert(shutdown.reason_namespace == RUNTIME_EVENT_SUPERVISOR);
    ++boot_id;
    reject_ack = true;
    memset(flash, 0xff, sizeof(flash));
    running = true;
    task_flash.entry(NULL);
    assert(wrote_torn_boot && wrote_event && retry_waits >= 2u);
    assert(committed == 4u && popped == 2u && !reject_ack);
    assert(!runtime_read_shutdown_fault(&shutdown));
    assert(runtime_stats.nor_io_errors == 3u && runtime_stats.critical_event_drops == 0u);
    const uint8_t *fault = flash + JOURNAL_SLOT_BYTES;
    assert(fault[6] == 2u && fault[8] == 4u && fault[36] == RUNTIME_SUPERVISOR_CLOCK_FAILED);
    assert(fault[2u * JOURNAL_SLOT_BYTES + 6u] == 1u);
    EventJournal recovered;
    short_page = true;
    assert(!event_journal_open(&recovered));
    short_page = false;
    const unsigned before_scan = read_calls;
    assert(event_journal_open(&recovered));
    assert(read_calls - before_scan == sizeof(flash) / JOURNAL_SECTOR_BYTES + JOURNAL_SECTOR_BYTES / 256u);
    assert(recovered.next_offset == 6u * JOURNAL_SLOT_BYTES);
    assert(recovered.has_last_record && recovered.last_record[28] == 2u);
    test_header_reclaim_preserves_committed_events();
    puts("NOR retry, ordered recovery and interrupted sector reclaim PASS");
    return 0;
}
