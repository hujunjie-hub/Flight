#include "ports/port_api.h"
#include "systime.h"
#include <assert.h>
#include <stdbool.h>
#include <stdio.h>

static uint64_t ticks;
static uint32_t timer_epoch;
static unsigned fast_depth;
static unsigned thread_lock_calls;
static bool thread_locked;
static bool available = true;

static Status read_tick(uint64_t *value, uint32_t *epoch)
{
    if (!available)
        return STATUS_NOT_READY;
    *value = ticks;
    *epoch = timer_epoch;
    return STATUS_OK;
}

static uintptr_t fast_lock(void)
{
    return fast_depth++;
}

static void fast_unlock(uintptr_t previous)
{
    assert(fast_depth == previous + 1u);
    --fast_depth;
}

static void thread_lock(void *context)
{
    (void)context;
    assert(!thread_locked);
    thread_locked = true;
    ++thread_lock_calls;
}

static void thread_unlock(void *context)
{
    (void)context;
    assert(thread_locked);
    thread_locked = false;
}

static void test_frequency_and_reanchor(uint32_t rate)
{
    TimeConfig config = {.boot_id = 8u, .time_epoch = 3u, .tick_hz = rate};
    ticks = 0u;
    timer_epoch = config.time_epoch;
    assert(systime_init(&config, read_tick) == STATUS_OK);
    const uint64_t interval_ticks = (uint64_t)rate * 5u / 4u;
    uint64_t anchors[TIME_SEGMENT_COUNT + 3u];
    for (unsigned second = 0; second <= TIME_SEGMENT_COUNT + 2u; ++second) {
        ticks = second * interval_ticks;
        ClockInstant before, regular, after;
        assert(clock_read_fast(&before) == STATUS_OK);
        uint64_t now;
        const unsigned prior_locks = thread_lock_calls;
        assert(clock_now_us(&now) == STATUS_OK && now == before.monotonic_us);
        assert(thread_lock_calls == prior_locks);
        assert(clock_read(&regular) == STATUS_OK);
        anchors[second] = regular.monotonic_us;
        assert(clock_read_fast(&after) == STATUS_OK);
        assert(before.monotonic_us == regular.monotonic_us && after.monotonic_us == regular.monotonic_us);
        assert(after.boot_id == config.boot_id && after.time_epoch == config.time_epoch);
    }
    const uint64_t half = interval_ticks / 2u;
    const uint64_t offset_us = half * ((UINT64_C(1000000) << 32) / rate) >> 32;
    uint64_t mapped;
    assert(clock_ticks_to_mono_us(3u * interval_ticks - 1u, timer_epoch, &mapped) == STATUS_STALE_DATA);
    for (unsigned i = 3u; i <= TIME_SEGMENT_COUNT + 2u; ++i) {
        assert(clock_ticks_to_mono_us(i * interval_ticks, timer_epoch, &mapped) == STATUS_OK);
        assert(mapped == anchors[i]);
        assert(clock_ticks_to_mono_us(i * interval_ticks + half, timer_epoch, &mapped) == STATUS_OK);
        assert(mapped == anchors[i] + offset_us);
    }
    ClockInstant sample;
    ++timer_epoch;
    assert(clock_read_fast(&sample) == STATUS_STALE_DATA);
    assert(clock_read(&sample) == STATUS_STALE_DATA);
    assert(clock_now_us(&mapped) == STATUS_STALE_DATA && mapped == 0u);
    config.time_epoch = timer_epoch;
    assert(systime_init(&config, read_tick) == STATUS_OK);
    assert(clock_read_fast(&sample) == STATUS_OK && sample.time_epoch == timer_epoch);

    available = false;
    assert(systime_init(&config, read_tick) == STATUS_NOT_READY);
    available = true;
    assert(clock_read_fast(&sample) == STATUS_NOT_READY);
    assert(clock_read(&sample) == STATUS_NOT_READY);
    assert(systime_stop() == STATUS_OK);
    assert(fast_depth == 0u);
}

int main(void)
{
    systime_set_access_hooks(thread_lock, thread_unlock, NULL);
    systime_set_fast_access_hooks(fast_lock, fast_unlock);
    TimeConfig invalid = {.boot_id = 1u, .time_epoch = 1u, .tick_hz = 100000u};
    assert(systime_init(&invalid, read_tick) == STATUS_INVALID_ARGUMENT);
    invalid.tick_hz = TIME_MIN_TICK_HZ - 1u;
    assert(systime_init(&invalid, read_tick) == STATUS_INVALID_ARGUMENT);
    test_frequency_and_reanchor(TIME_MIN_TICK_HZ);
    test_frequency_and_reanchor(10000000u);
    systime_set_fast_access_hooks(NULL, NULL);
    TimeConfig standalone = {.boot_id = 12u, .time_epoch = timer_epoch, .tick_hz = TIME_MIN_TICK_HZ};
    assert(systime_init(&standalone, read_tick) == STATUS_OK);
    ticks += 1250000u;
    const unsigned prior_locks = thread_lock_calls;
    uint64_t now;
    assert(clock_now_us(&now) == STATUS_OK && now == 1250000u);
    assert(thread_lock_calls == prior_locks + 1u && !thread_locked);
    assert(systime_stop() == STATUS_OK);
    puts("Time service: fast access, wrapped history, fallback and epoch transition PASS");
    return 0;
}
