#include "runtime_internal.h"

#ifdef FLIGHT_GCS_SIGNING_ENABLED
#include "board.h"
#include "board_identity.h"
#include "mavlink/gcs_provision.h"
#include "telemetry_link/telemetry_link.h"
#include <drivers/mtd_nor.h>

enum { REPLAY_BASE = 0x100000u, KEY_SECTOR = 7u };
#define MAVLINK_EPOCH_NS UINT64_C(1420070400000000000)
#define NS_PER_SIGNING_TICK UINT64_C(10000)
#define REPLAY_RESERVATION_TICKS UINT64_C(500000)
#define MAX_SIGNING_TIMESTAMP UINT64_C(0xffffffffffff)

extern const uint8_t __gcs_credential_start[GCS_CREDENTIAL_BYTES];
static MavlinkSigningCredential credential;
static GcsReplayJournal journal;
/* Shared between the radio and the low-priority NOR owner. 64-bit loads and
 * stores are protected against tearing on Cortex-M7. No SPI I/O happens here. */
static uint64_t reserved_until, requested_until;
static rt_tick_t last_write_failure;
static bool retry_wait;

static bool nor_read(void *device, uint32_t offset, uint8_t *bytes, size_t size)
{
    return rt_mtd_nor_read(device, REPLAY_BASE + offset, bytes, size) == (rt_ssize_t)size;
}

static bool nor_program(void *device, uint32_t offset, const uint8_t *bytes, size_t size)
{
    return rt_mtd_nor_write(device, REPLAY_BASE + offset, bytes, size) == (rt_ssize_t)size;
}

static bool nor_erase(void *device, uint32_t offset)
{
    return rt_mtd_nor_erase_block(device, REPLAY_BASE + offset, GCS_REPLAY_SECTOR_BYTES) == RT_EOK;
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
    /* Hardware protection is configured by the factory, before firmware boot.
     * The field image does not erase flash or write option bytes. */
    const uint32_t rdp = FLASH->OPTSR_CUR & FLASH_OPTSR_RDP;
    if ((rdp != OB_RDP_LEVEL_1 && rdp != OB_RDP_LEVEL_2) ||
        (FLASH->WPSN_CUR1 & (UINT32_C(1) << KEY_SECTOR)))
        return false;
    uint32_t uid[3];
    board_hardware_uid(uid);
    if (!gcs_credential_decode(__gcs_credential_start, uid, &credential))
        return false;
    const rt_device_t device = rt_device_find("nor0");
    if (!device || device->type != RT_Device_Class_MTD)
        return false;
    struct rt_mtd_nor_device *nor = RT_MTD_NOR_DEVICE(device);
    if (nor->block_size != GCS_REPLAY_SECTOR_BYTES ||
        nor->block_start > REPLAY_BASE / GCS_REPLAY_SECTOR_BYTES ||
        nor->block_end < REPLAY_BASE / GCS_REPLAY_SECTOR_BYTES + GCS_REPLAY_SECTORS ||
        !gcs_replay_open(&journal, &ops, nor, &credential))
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
