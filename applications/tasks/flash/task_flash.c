#include "task_config.h"
#include "runtime_internal.h"
#include "board_identity.h"
#include "event_journal/event_journal.h"
#include "base_types/byte_order.h"
#include <string.h>

static bool store_event(EventJournal *journal, const RuntimeEvent *event, bool boot)
{
    uint8_t body[JOURNAL_DATA_BYTES] = {0};
    memcpy(body, "FEVT", 4);
    store_le16(body + 4, 1u);
    body[6] = boot ? 1u : 2u;
    body[7] = event->severity;
    store_le64(body + 8, event->boot_id);
    store_le64(body + 16, event->time_us);
    store_le32(body + 24, event->time_epoch);
    store_le32(body + 28, event->event_id);
    store_le16(body + 32, event->source_id);
    store_le16(body + 34, event->reason_namespace);
    store_le32(body + 36, event->reason_code);
    store_le32(body + 40, event->authority_epoch);
    store_le32(body + 44, event->directive_epoch);
    store_le32(body + 48, event->permit_epoch);
    store_le32(body + 52, boot ? board_reset_flags() : 0u);
    return event_journal_append(journal, body);
}

static void task_flash_entry(void *parameter)
{
    EventJournal journal;
    ClockInstant clock;
    (void)parameter;
    if (clock_read(&clock) != STATUS_OK)
        return;
    const RuntimeEvent boot_event = {
        .boot_id = clock.boot_id, .time_us = clock.monotonic_us,
        .time_epoch = clock.time_epoch, .source_id = SOURCE_PLATFORM, .severity = 1u
    };
    bool pending_boot = true;
    bool pending_event = false;
    RuntimeEvent event;
    while (runtime_running())
    {
#ifdef FLIGHT_GCS_SIGNING_ENABLED
        runtime_gcs_persistence_step();
#endif
        if (!runtime_nor_writes_allowed()) {
            runtime_delay_while_running(TASK_FLASH_PERIOD_MS);
            continue;
        }
#if !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
        runtime_calibration_storage_step();
        runtime_tuning_storage_step();
#endif
        bool ready = event_journal_open(&journal);
        if (ready && pending_boot && runtime_nor_writes_allowed())
        {
            RuntimeEvent shutdown;
            if (runtime_read_shutdown_fault(&shutdown))
                ready = store_event(&journal, &shutdown, false) && runtime_clear_shutdown_fault();
            if (ready && runtime_nor_writes_allowed())
                ready = store_event(&journal, &boot_event, true);
            else
                ready = false;
            pending_boot = !ready;
        }
        runtime_stats.nor_recording = ready;
        while (ready && runtime_nor_writes_allowed())
        {
#ifdef FLIGHT_GCS_SIGNING_ENABLED
            runtime_gcs_persistence_step();
#endif
#if !defined(FLIGHT_SIM_LINK) && !defined(FLIGHT_HOST_TEST)
            runtime_calibration_storage_step();
            runtime_tuning_storage_step();
#endif
            if (!pending_event)
                pending_event = runtime_data_take_critical_event(&event);
            if (pending_event) {
                ready = store_event(&journal, &event, false);
                pending_event = !ready;
            }
            if (ready)
                rt_thread_mdelay(TASK_FLASH_PERIOD_MS);
        }
        runtime_stats.nor_recording = false;
        if (!ready)
            runtime_stats.nor_io_errors++;
        runtime_delay_while_running(2000u);
    }
}

static uint8_t task_flash_stack[2304] __attribute__((section(".flash_work"), aligned(8)));
const TaskDescriptor task_flash = {
    "flash", task_flash_entry, task_flash_stack, sizeof(task_flash_stack), TASK_FLASH_PRIORITY
};
