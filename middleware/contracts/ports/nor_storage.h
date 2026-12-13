#ifndef FLIGHT_NOR_STORAGE_H
#define FLIGHT_NOR_STORAGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    NOR_CALIBRATION_A, NOR_CALIBRATION_B, NOR_TUNING_A, NOR_TUNING_B,
    NOR_EVENTS, NOR_SIGNING_REPLAY, NOR_REGION_COUNT
} NorRegionId;

enum { NOR_ERASE_BYTES = 4096 };

typedef struct {
    void *device;
    NorRegionId id;
} NorRegion;

bool nor_region_open(NorRegion *region, NorRegionId id);
uint32_t nor_region_size(NorRegionId id);
bool nor_region_read(const NorRegion *region, uint32_t offset, uint8_t *bytes, size_t size);
bool nor_region_program(const NorRegion *region, uint32_t offset, const uint8_t *bytes, size_t size);
bool nor_region_erase(const NorRegion *region, uint32_t offset);

#endif
