#include "runtime_internal.h"

#ifdef FLIGHT_NOR_LOG_ENABLE
#include "board_identity.h"

enum {
    FAULT_MARKER, FAULT_BOOT_LOW, FAULT_BOOT_HIGH, FAULT_TIME_LOW,
    FAULT_TIME_HIGH, FAULT_TIME_EPOCH, FAULT_REASON, FAULT_CRC
};
#define SHUTDOWN_FAULT_V1 UINT32_C(0x464c5301)

static uint32_t fault_crc(const uint32_t words[BOARD_FAULT_RECORD_WORDS])
{
    uint32_t crc = UINT32_MAX;
    for (unsigned i = FAULT_BOOT_LOW; i < FAULT_CRC; ++i) {
        crc ^= words[i];
        for (unsigned bit = 0; bit < 32u; ++bit)
            crc = (crc >> 1) ^ ((crc & 1u) ? UINT32_C(0x82f63b78) : 0u);
    }
    return ~crc;
}

static bool valid_fault(const uint32_t words[BOARD_FAULT_RECORD_WORDS])
{
    return words[FAULT_MARKER] == SHUTDOWN_FAULT_V1 &&
           (words[FAULT_BOOT_LOW] || words[FAULT_BOOT_HIGH]) &&
           words[FAULT_CRC] == fault_crc(words);
}

bool runtime_read_shutdown_fault(RuntimeEvent *event)
{
    uint32_t words[BOARD_FAULT_RECORD_WORDS];
    const rt_base_t level = rt_hw_interrupt_disable();
    board_fault_record_read(words);
    rt_hw_interrupt_enable(level);
    if (!valid_fault(words))
        return false;
    *event = (RuntimeEvent){
        .boot_id = ((uint64_t)words[FAULT_BOOT_HIGH] << 32) | words[FAULT_BOOT_LOW],
        .time_us = ((uint64_t)words[FAULT_TIME_HIGH] << 32) | words[FAULT_TIME_LOW],
        .time_epoch = words[FAULT_TIME_EPOCH], .reason_code = words[FAULT_REASON],
        .source_id = SOURCE_PLATFORM, .reason_namespace = RUNTIME_EVENT_SUPERVISOR,
        .severity = 3u,
    };
    return true;
}

bool runtime_clear_shutdown_fault(void)
{
    const rt_base_t level = rt_hw_interrupt_disable();
    const bool cleared = board_fault_record_write(NULL);
    rt_hw_interrupt_enable(level);
    return cleared;
}
#endif

void runtime_record_shutdown_fault(unsigned reason, uint64_t now)
{
#ifdef FLIGHT_NOR_LOG_ENABLE
    uint32_t words[BOARD_FAULT_RECORD_WORDS];
    const uint64_t boot = board_boot_id();
    ClockInstant clock;
    if (now && (clock_read(&clock) != STATUS_OK || clock.boot_id != boot ||
                now > clock.monotonic_us))
        now = 0u;
    const rt_base_t level = rt_hw_interrupt_disable();
    board_fault_record_read(words);
    if (boot && !valid_fault(words)) {
        words[FAULT_MARKER] = SHUTDOWN_FAULT_V1;
        words[FAULT_BOOT_LOW] = (uint32_t)boot;
        words[FAULT_BOOT_HIGH] = (uint32_t)(boot >> 32);
        words[FAULT_TIME_LOW] = (uint32_t)now;
        words[FAULT_TIME_HIGH] = (uint32_t)(now >> 32);
        words[FAULT_TIME_EPOCH] = now ? clock.time_epoch : 0u;
        words[FAULT_REASON] = reason;
        words[FAULT_CRC] = fault_crc(words);
        if (!board_fault_record_write(words))
            runtime_stats.critical_event_drops++;
    }
    rt_hw_interrupt_enable(level);
#else
    runtime_data_record_event(SOURCE_PLATFORM, RUNTIME_EVENT_SUPERVISOR, reason, 3u, now);
#endif
}
