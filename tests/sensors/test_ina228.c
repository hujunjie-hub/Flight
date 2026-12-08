#include "pmu/ina228.h"
#include <assert.h>
#include <stdio.h>

static void pack(int32_t count, uint8_t bytes[3])
{
    const uint32_t raw = (uint32_t)count << 4;
    bytes[0] = (uint8_t)(raw >> 16);
    bytes[1] = (uint8_t)(raw >> 8);
    bytes[2] = (uint8_t)raw;
}

int main(void)
{
    assert(ina228_identified(0x5449u, 0x2281u));
    assert(!ina228_identified(0x5449u, 0x2291u));
    assert(!ina228_identified(0xffffu, 0x2281u));
    assert(!ina228_ready(0u) && !ina228_ready(1u) && !ina228_ready(2u));
    assert(ina228_ready(3u));
    uint8_t bytes[3];
    uint32_t mv;
    int32_t ma;
    pack(64512, bytes);
    assert(ina228_voltage_mv(bytes, &mv) && mv == 12600u);
    pack(-1, bytes);
    assert(!ina228_voltage_mv(bytes, &mv));
    pack(435201, bytes);
    assert(!ina228_voltage_mv(bytes, &mv));
    pack(123200, bytes);
    assert(ina228_current_ma(bytes, 500u, false, &ma) && ma == 77000);
    assert(ina228_current_ma(bytes, 500u, true, &ma) && ma == -77000);
    pack(-16000, bytes);
    assert(ina228_current_ma(bytes, 500u, false, &ma) && ma == -10000);
    assert(!ina228_current_ma(bytes, 0u, false, &ma));
    pack(-524288, bytes);
    assert(!ina228_current_ma(bytes, 500u, false, &ma));
    pack(524287, bytes);
    assert(!ina228_current_ma(bytes, 500u, false, &ma));
    puts("INA228 identity, conversion ready, voltage and signed shunt scaling: PASS");
}
