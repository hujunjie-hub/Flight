#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "sim/hil_link.h"
#include "mavlink/mavlink_hil.h"

static unsigned serial_open;
static unsigned close_calls;
static unsigned close_failures;

const char *hil_serial_device_name(void) { return "hil-test-uart"; }
bool hil_serial_open(void) { serial_open = 1u; return true; }
bool hil_serial_is_open(void) { return serial_open != 0u; }
bool hil_serial_close(void)
{
    if (!serial_open) return true;
    ++close_calls;
    if (close_failures) { --close_failures; return false; }
    serial_open = 0u;
    return true;
}
size_t hil_serial_read(uint8_t *buffer, size_t capacity)
{
    memset(buffer, 0, capacity);
    return capacity;
}
size_t hil_serial_write(const uint8_t *buffer, size_t size)
{
    (void)buffer;
    return serial_open ? size : 0u;
}

uint16_t mavlink_hil_rx_feed(mavlink_hil_rx_t *rx, const uint8_t *data, uint16_t count)
{
    (void)data;
    /* Deterministic parser-side accounting: the wrapper exposes rx.dropped in
     * HilLinkStats, allowing us to observe whether failed Close erased RX state. */
    rx->dropped += count;
    return count;
}
int mavlink_hil_rx_next(mavlink_hil_rx_t *rx, mavlink_hil_frame_t *out)
{
    (void)rx;
    (void)out;
    return 0;
}
size_t mavlink_hil_build_actuator(uint64_t time_us, const float controls[4], uint8_t mode,
                                  uint8_t sequence, uint8_t *out, size_t capacity)
{
    (void)time_us; (void)controls; (void)mode; (void)sequence; (void)out; (void)capacity;
    return 0u;
}
size_t mavlink_hil_build_heartbeat(uint8_t sequence, uint8_t *out, size_t capacity)
{
    (void)sequence; (void)out; (void)capacity;
    return 0u;
}

static bool ignore_frame(const mavlink_hil_frame_t *frame) { (void)frame; return true; }

int main(void)
{
    HilLinkStats before;
    assert(hil_link_open() == STATUS_OK);
    assert(hil_link_is_open());

    hil_link_poll_receive(ignore_frame);
    before = hil_link_stats();
    assert(before.rx_bytes > 0u);
    assert(before.discarded_bytes > 0u);

    close_failures = 1u;
    assert(hil_link_close() == STATUS_NOT_READY);
    assert(hil_link_is_open() && serial_open);
    assert(hil_link_stats().discarded_bytes == before.discarded_bytes);
    assert(close_calls == 1u);

    assert(hil_link_close() == STATUS_OK);
    assert(!hil_link_is_open() && !serial_open);
    assert(hil_link_stats().discarded_bytes == 0u);
    assert(hil_link_close() == STATUS_OK);

    assert(hil_link_open() == STATUS_OK);
    assert(hil_link_close() == STATUS_OK);
    puts("HIL link shutdown ownership tests: PASS");
    return 0;
}
