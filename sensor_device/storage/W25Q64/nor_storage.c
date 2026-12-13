#include "ports/nor_storage.h"
#include <rtdevice.h>
#include <drivers/mtd_nor.h>

static const struct { uint32_t start, size; } partitions[NOR_REGION_COUNT] = {
    [NOR_CALIBRATION_A] = {0x011000u, NOR_ERASE_BYTES},
    [NOR_CALIBRATION_B] = {0x021000u, NOR_ERASE_BYTES},
    [NOR_TUNING_A] = {0x108000u, NOR_ERASE_BYTES},
    [NOR_TUNING_B] = {0x109000u, NOR_ERASE_BYTES},
    [NOR_EVENTS] = {0x040000u, 0x0c0000u},
    [NOR_SIGNING_REPLAY] = {0x100000u, 0x008000u},
};

uint32_t nor_region_size(NorRegionId id)
{
    return (unsigned)id < NOR_REGION_COUNT ? partitions[id].size : 0u;
}

bool nor_region_open(NorRegion *region, NorRegionId id)
{
    if (!region)
        return false;
    *region = (NorRegion){0};
    if (!nor_region_size(id))
        return false;
    rt_device_t native = rt_device_find("nor0");
    if (!native || native->type != RT_Device_Class_MTD)
        return false;
    struct rt_mtd_nor_device *device = RT_MTD_NOR_DEVICE(native);
    const uint32_t start = partitions[id].start;
    if (device->block_size != NOR_ERASE_BYTES || device->block_start > start / NOR_ERASE_BYTES ||
        device->block_end < (start + partitions[id].size) / NOR_ERASE_BYTES)
        return false;
    *region = (NorRegion){device, id};
    return true;
}

static bool region_contains(const NorRegion *region, uint32_t offset, size_t size)
{
    if (!region || !region->device || !size)
        return false;
    const uint32_t limit = nor_region_size(region->id);
    return offset < limit && size <= limit - offset;
}

bool nor_region_read(const NorRegion *region, uint32_t offset, uint8_t *bytes, size_t size)
{
    return bytes && region_contains(region, offset, size) &&
        rt_mtd_nor_read(region->device, partitions[region->id].start + offset,
                        bytes, size) == (rt_ssize_t)size;
}

bool nor_region_program(const NorRegion *region, uint32_t offset, const uint8_t *bytes, size_t size)
{
    return bytes && region_contains(region, offset, size) &&
        rt_mtd_nor_write(region->device, partitions[region->id].start + offset,
                         bytes, size) == (rt_ssize_t)size;
}

bool nor_region_erase(const NorRegion *region, uint32_t offset)
{
    return offset % NOR_ERASE_BYTES == 0u && region_contains(region, offset, NOR_ERASE_BYTES) &&
        rt_mtd_nor_erase_block(region->device, partitions[region->id].start + offset,
                               NOR_ERASE_BYTES) == RT_EOK;
}
