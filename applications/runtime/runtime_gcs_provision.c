#include "runtime_internal.h"

#ifdef FLIGHT_GCS_SIGNING_ENABLED
#include "board_identity.h"
#include "mavlink/gcs_provision.h"
#include "telemetry_link/telemetry_link.h"
#include "ports/nor_storage.h"

static NorRegion replay_region;
#define MAVLINK_EPOCH_NS UINT64_C(1420070400000000000)
#define NS_PER_SIGNING_TICK UINT64_C(10000)
#define REPLAY_RESERVATION_TICKS UINT64_C(500000)
#define MAX_SIGNING_TIMESTAMP UINT64_C(0xffffffffffff)

static MavlinkSigningCredential credential;
static GcsReplayJournal journal;
/* Shared between the radio and the low-priority NOR owner. 64-bit loads and
 * stores are protected against tearing on Cortex-M7. No SPI I/O happens here. */
static uint64_t reserved_until, requested_until;
static rt_tick_t last_write_failure;
static bool retry_wait;

static bool nor_read(void *device, uint32_t offset, uint8_t *bytes, size_t size)
{
    return nor_region_read(device, offset, bytes, size);
}

static bool nor_program(void *device, uint32_t offset, const uint8_t *bytes, size_t size)
{
    return nor_region_program(device, offset, bytes, size);
}

static bool nor_erase(void *device, uint32_t offset)
{
    return nor_region_erase(device, offset);
}

static uint64_t signing_clock(void *context)
{
    (void)context;
    TimeServiceStatus time;
    if (time_get_status(&time) != STATUS_OK || !time.utc_valid ||
        time.utc_uncertainty_ns > UINT64_C(100000000) || time.holdover_duration_us > 5000000u ||
        time.utc_estimate_ns < MAVLINK_EPOCH_NS)
        return 0u;
    return (time.utc_estimate_ns - MAVLINK_EPOCH_NS) / NS_PER_SIGNING_TICK;
}

static bool reserve_floor(void *context, uint32_t epoch, uint64_t timestamp)
{
    (void)context;
    if (epoch != credential.credential_epoch || timestamp >= MAX_SIGNING_TIMESTAMP - REPLAY_RESERVATION_TICKS)
        return false;
    const rt_base_t flags = rt_hw_interrupt_disable();
    const bool durable = timestamp <= reserved_until;
    if (!durable && timestamp > requested_until)
        requested_until = timestamp + REPLAY_RESERVATION_TICKS;
    rt_hw_interrupt_enable(flags);
    return durable;
}

bool runtime_gcs_provision_load(void)
{
    static const GcsReplayOps ops = {nor_read, nor_program, nor_erase};
    const uint8_t *record = board_factory_credential_record();
    if (!record)
        return false;
    uint32_t uid[3];
    board_hardware_uid(uid);
    if (!gcs_credential_decode(record, uid, &credential))
        return false;
    if (nor_region_size(NOR_SIGNING_REPLAY) != GCS_REPLAY_SECTOR_BYTES * GCS_REPLAY_SECTORS ||
        !nor_region_open(&replay_region, NOR_SIGNING_REPLAY) ||
        !gcs_replay_open(&journal, &ops, &replay_region, &credential))
        return false;
    requested_until = reserved_until = journal.floor;
    return telemetry_link_configure_signing(&credential, journal.floor, reserve_floor, signing_clock, NULL);
}

void runtime_gcs_persistence_step(void)
{
    const rt_base_t flags = rt_hw_interrupt_disable();
    const uint64_t requested = requested_until;
    rt_hw_interrupt_enable(flags);
    const rt_tick_t now = rt_tick_get();
    if (requested <= journal.floor ||
        (retry_wait && now - last_write_failure < rt_tick_from_millisecond(1000u)))
        return;
    retry_wait = !gcs_replay_reserve(&journal, requested);
    if (retry_wait) {
        last_write_failure = now;
    } else {
        const rt_base_t previous = rt_hw_interrupt_disable();
        reserved_until = journal.floor;
        rt_hw_interrupt_enable(previous);
    }
}
#endif
