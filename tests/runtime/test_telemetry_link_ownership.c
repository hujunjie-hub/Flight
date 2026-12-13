#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "telemetry_link/telemetry_link.h"
#include <rtthread.h>
#include "telemetry/data_radio/data_radio.h"

static unsigned adapter_open_calls;
static unsigned adapter_close_calls;
static unsigned queue_init_calls;
static unsigned queue_detach_calls;
static unsigned fail_queue_init;
static unsigned fail_queue_detach;
static unsigned fail_adapter_close;
static unsigned fail_adapter_open_after_acquire;
static unsigned adapter_owned;
static unsigned adapter_callback_ready;
#ifdef FLIGHT_GCS_SIGNING_ENABLED
static uint8_t incoming[64], outgoing[128];
static size_t incoming_size, outgoing_size;
static uint64_t replay_floor;
static uint64_t signing_time = 10000000u;
static unsigned delivered;
static bool storage_ready;
#endif

bool data_radio_open(void)
{
    ++adapter_open_calls;
    adapter_owned = 1u;
    adapter_callback_ready = 1u;
    if (fail_adapter_open_after_acquire)
    {
        --fail_adapter_open_after_acquire;
        return false;
    }
    return true;
}

bool data_radio_close(void)
{
    ++adapter_close_calls;
    if (fail_adapter_close)
    {
        --fail_adapter_close;
        return false;
    }
    adapter_owned = 0u;
    adapter_callback_ready = 0u;
    return true;
}

bool data_radio_stop(void) { return data_radio_close(); }

size_t data_radio_read(uint8_t *buffer, size_t capacity)
{
#ifdef FLIGHT_GCS_SIGNING_ENABLED
    assert(incoming_size <= capacity);
    const size_t count = incoming_size;
    memcpy(buffer, incoming, count);
    incoming_size = 0u;
    return count;
#else
    (void)buffer;
    (void)capacity;
    return 0u;
#endif
}

bool data_radio_tx_busy(void) { return false; }
size_t data_radio_write(const uint8_t *data, size_t length)
{
    (void)data;
    return length;
}

bool elrs_open(void) { return true; }
bool elrs_close(void) { return true; }
size_t elrs_read(uint8_t *buffer, size_t capacity)
{
    (void)buffer;
    (void)capacity;
    return 0u;
}
uint32_t elrs_poll_channels(uint16_t out_channels[16], uint8_t *out_link_quality)
{
    (void)out_channels;
    (void)out_link_quality;
    return 0u;
}
int16_t elrs_rssi_dbm(void) { return (int16_t)-32768; }
bool elrs_send_bind(void) { return true; }

#ifndef FLIGHT_GCS_SIGNING_ENABLED
size_t wire_encode(uint32_t message_id, uint8_t crc_extra, const uint8_t *payload,
                   size_t length, uint8_t sequence, uint8_t *out, size_t capacity)
{
    (void)message_id;
    (void)crc_extra;
    (void)payload;
    (void)sequence;
    (void)out;
    (void)capacity;
    return length;
}
#endif

rt_err_t rt_mq_init(struct rt_messagequeue *mq, const char *name, void *pool,
                    rt_size_t msg_size, rt_size_t pool_size, unsigned flag)
{
    (void)pool;
    (void)msg_size;
    (void)pool_size;
    (void)flag;
    ++queue_init_calls;
    if (fail_queue_init)
    {
        --fail_queue_init;
        return -1;
    }
    mq->name = name;
    mq->count = 0u;
    mq->initialized = 1;
    return RT_EOK;
}

rt_err_t rt_mq_detach(struct rt_messagequeue *mq)
{
    assert(mq && mq->initialized);
    ++queue_detach_calls;
    if (fail_queue_detach)
    {
        --fail_queue_detach;
        return -1;
    }
    mq->initialized = 0;
    return RT_EOK;
}

rt_err_t rt_mq_send(struct rt_messagequeue *mq, const void *buffer, rt_size_t size)
{
#ifdef FLIGHT_GCS_SIGNING_ENABLED
    assert(mq && mq->initialized && size <= sizeof(outgoing));
    memcpy(outgoing, buffer, size);
    outgoing_size = size;
    return RT_EOK;
#else
    (void)buffer;
    (void)size;
    return mq && mq->initialized ? RT_EOK : -1;
#endif
}

rt_ssize_t rt_mq_recv(struct rt_messagequeue *mq, void *buffer, rt_size_t size,
                      rt_int32_t timeout)
{
    (void)buffer;
    (void)size;
    (void)timeout;
    return mq && mq->initialized ? 0 : -1;
}

rt_tick_t rt_tick_get(void) { return 0u; }
rt_tick_t rt_tick_from_millisecond(rt_int32_t ms) { return (rt_tick_t)ms; }
int rt_kprintf(const char *format, ...) { (void)format; return 0; }

static void reset_state(void)
{
    assert(!adapter_owned);
    adapter_open_calls = 0u;
    adapter_close_calls = 0u;
    queue_init_calls = 0u;
    queue_detach_calls = 0u;
    fail_queue_init = 0u;
    fail_queue_detach = 0u;
    fail_adapter_close = 0u;
    fail_adapter_open_after_acquire = 0u;
    adapter_callback_ready = 0u;
}

static void test_partial_adapter_open_is_closed_even_without_radio_active(void)
{
    reset_state();

    /* The first adapter open acquires the UART but reports callback setup
     * failure. telemetry_link has not set radio_active yet. */
    fail_adapter_open_after_acquire = 1u;
    telemetry_link_poll_receive(NULL);
    assert(adapter_open_calls == 1u);
    assert(adapter_owned);
    assert(queue_init_calls == 0u);

    assert(telemetry_link_release_radio() == STATUS_OK);
    assert(adapter_close_calls == 1u);
    assert(!adapter_owned);

    /* Reclaim is also idempotent and starts a fresh radio owner. */
    assert(telemetry_link_reclaim_radio() == STATUS_OK);
    assert(adapter_open_calls == 2u);
    assert(adapter_owned);
    assert(queue_init_calls == 1u);

    assert(telemetry_link_release_radio() == STATUS_OK);
    assert(!adapter_owned);
    assert(queue_detach_calls == 1u);
}

static void test_queue_init_failure_close_is_retryable(void)
{
    reset_state();
    fail_queue_init = 1u;
    fail_adapter_close = 1u;

    /* Adapter open succeeds; queue creation fails; adapter close also fails.
     * radio_active stays false, but the UART owner must remain recoverable. */
    telemetry_link_poll_receive(NULL);
    assert(adapter_open_calls == 1u);
    assert(adapter_owned);
    assert(queue_init_calls == 1u);
    assert(adapter_close_calls == 1u);

    assert(telemetry_link_release_radio() == STATUS_OK);
    assert(adapter_close_calls == 2u);
    assert(!adapter_owned);

    assert(telemetry_link_reclaim_radio() == STATUS_OK);
    assert(adapter_owned);
    assert(queue_init_calls == 2u);
    assert(telemetry_link_release_radio() == STATUS_OK);
    assert(telemetry_link_reclaim_radio() == STATUS_OK);
    assert(adapter_owned);
    assert(telemetry_link_release_radio() == STATUS_OK);
    assert(!adapter_owned);
}

static void test_close_failure_keeps_release_pending_for_retry(void)
{
    reset_state();
    telemetry_link_poll_receive(NULL);
    assert(adapter_owned && queue_init_calls == 1u);

    fail_adapter_close = 1u;
    assert(telemetry_link_release_radio() == STATUS_NOT_READY);
    assert(adapter_owned);
    assert(queue_detach_calls == 0u);

    /* A failed close leaves the release transaction pending. Reclaim retries
     * the exact adapter owner before detaching the TX queue and reopening. */
    assert(telemetry_link_reclaim_radio() == STATUS_OK);
    assert(adapter_owned && adapter_open_calls == 2u);
    assert(queue_detach_calls == 1u);
    assert(telemetry_link_release_radio() == STATUS_OK);
    assert(!adapter_owned && queue_detach_calls == 2u);
}

static void test_queue_detach_failure_retains_queue_owner(void)
{
    reset_state();
    telemetry_link_poll_receive(NULL);
    assert(adapter_owned && queue_init_calls == 1u);

    const uint8_t payload = 0u;
    telemetry_link_send(0u, 0u, &payload, sizeof(payload));
    assert(!telemetry_link_tx_idle());
    fail_queue_detach = 1u;
    assert(telemetry_link_release_radio() == STATUS_NOT_READY);
    assert(!adapter_owned);
    assert(queue_detach_calls == 1u);

    /* UART close succeeded, but the TX queue is still owned. Reclaim must
     * detach that exact queue before creating a replacement or reopening. */
    assert(telemetry_link_reclaim_radio() == STATUS_OK);
    assert(adapter_owned);
    assert(adapter_open_calls == 2u);
    assert(adapter_close_calls == 2u);
    assert(queue_detach_calls == 2u);
    assert(queue_init_calls == 2u);
    assert(telemetry_link_tx_idle()); /* Pending frames belonged to the detached queue. */

    assert(telemetry_link_release_radio() == STATUS_OK);
    assert(!adapter_owned);
    assert(queue_detach_calls == 3u);
}

#ifdef FLIGHT_GCS_SIGNING_ENABLED
static bool save_floor(void *context, uint32_t epoch, uint64_t timestamp)
{
    assert(context == NULL && epoch == 4u && timestamp > replay_floor);
    if (!storage_ready)
        return false;
    replay_floor = timestamp;
    return true;
}

static uint64_t signing_now(void *context) { assert(context == NULL); return signing_time; }

static void signed_packet(uint8_t id, const uint8_t *p, uint8_t system, uint8_t component, uint32_t session)
{
    assert(id == COMMAND_LONG && p[28] == 44u && p[29] == 1u);
    assert(system == 255u && component == 190u && session == 4u);
    ++delivered;
}

static void receive_demo_packet(void)
{
    const char hex[] = "fd21010019ffbe4c00000000803f0000000000000000000000000000000000000000000000002c010100009d4a03809698000000c02e456e880d";
    incoming_size = (sizeof(hex) - 1u) / 2u;
    for (size_t i = 0; i < incoming_size; ++i) {
        unsigned value;
        assert(sscanf(hex + 2u * i, "%2x", &value) == 1);
        incoming[i] = (uint8_t)value;
    }
    telemetry_link_poll_receive(signed_packet);
}

static void test_signed_radio(void)
{
    receive_demo_packet();
    assert(!delivered && !replay_floor);
    assert(telemetry_link_release_radio() == STATUS_OK);
    MavlinkSigningCredential credential = {
        .peer_system = 255u, .peer_component = 190u, .peer_link = 3u, .local_link = 4u, .credential_epoch = 4u
    };
    for (unsigned i = 0u; i < sizeof(credential.key); ++i)
        credential.key[i] = (uint8_t)(i + 1u);
    assert(telemetry_link_configure_signing(&credential, replay_floor, save_floor, signing_now, NULL));
    assert(telemetry_link_reclaim_radio() == STATUS_OK);
    assert(!telemetry_link_configure_signing(&credential, replay_floor, save_floor, signing_now, NULL));
    const uint8_t heartbeat[] = {0u, 0u, 0u, 0u, 2u, 0u, 0u, 0u, 3u};
    signing_time = 0u;
    telemetry_link_send(0u, 50u, heartbeat, sizeof(heartbeat));
    assert(outgoing_size == 21u && outgoing[2] == 0u);
    signing_time = 10000000u;
    telemetry_link_send(0u, 50u, heartbeat, sizeof(heartbeat));
    assert(outgoing_size == 34u && outgoing[2] == 1u && outgoing[7] == 0u);
    signing_time = 0u;
    outgoing_size = 0u;
    telemetry_link_send(0u, 50u, heartbeat, sizeof(heartbeat));
    assert(outgoing_size == 0u);
    signing_time = 10000000u;
    receive_demo_packet();
    assert(!delivered && !replay_floor);
    storage_ready = true;
    telemetry_link_poll_receive(signed_packet);
    assert(delivered == 1u && replay_floor == 10000000u);
    receive_demo_packet();
    assert(delivered == 1u);
    const uint8_t reply[3] = {44, 1, 0};
    assert(!telemetry_link_send_authenticated(0u, COMMAND_ACK, 143u, reply, sizeof(reply)));
    assert(telemetry_link_send_authenticated(4u, COMMAND_ACK, 143u, reply, sizeof(reply)));
    assert(outgoing_size == 27u && outgoing[2] == 1u && outgoing[7] == COMMAND_ACK && outgoing[14] == 4u);
    assert(telemetry_link_release_radio() == STATUS_OK);
}
#endif

int main(int argc, char **argv)
{
    assert(argc == 2);
    if (strcmp(argv[1], "partial") == 0)
    {
        test_partial_adapter_open_is_closed_even_without_radio_active();
    }
    else if (strcmp(argv[1], "queue-failure") == 0)
    {
        test_queue_init_failure_close_is_retryable();
    }
    else if (strcmp(argv[1], "close-retry") == 0)
    {
        test_close_failure_keeps_release_pending_for_retry();
    }
    else if (strcmp(argv[1], "queue-detach-failure") == 0)
    {
        test_queue_detach_failure_retains_queue_owner();
    }
#ifdef FLIGHT_GCS_SIGNING_ENABLED
    else if (strcmp(argv[1], "signed-radio") == 0)
    {
        test_signed_radio();
    }
#endif
    else
    {
        assert(0 && "unknown telemetry ownership scenario");
    }
    puts("telemetry link ownership tests: PASS");
    return 0;
}
