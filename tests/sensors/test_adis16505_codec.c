#include "adis16505.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

int main(void)
{
    const Adis16505Encoding encoding = adis16505_default_encoding();
    ImuReading reading;
    uint8_t burst[32] = {0};

    assert(adis16505_payload_checksum(burst, 20u) == SENSOR_ERR_CHECKSUM);
    assert(adis16505_payload_checksum(burst, sizeof(burst)) == SENSOR_ERR_CHECKSUM);
    assert(adis16505_decode_payload(&encoding, burst, sizeof(burst), &reading) == SENSOR_ERR_CHECKSUM);

    /* Big-endian halves, low word first. The sample counter legitimately
     * rolls over to zero while the physical sample and checksum stay valid. */
    burst[4] = 0x00;
    burst[5] = 0x28;    /* +1 deg/s on native X */
    burst[8] = 0xff;
    burst[9] = 0xd8;    /* -1 deg/s on native Y */
    burst[27] = 250u;   /* 25 C */
    unsigned checksum = 0u;
    for (unsigned i = 0; i + 2u < sizeof(burst); ++i)
        checksum += burst[i];
    burst[30] = (uint8_t)(checksum >> 8);
    burst[31] = (uint8_t)checksum;
    assert(adis16505_decode_payload(&encoding, burst, sizeof(burst), &reading) == SENSOR_OK);
    assert(reading.sequence == 0u);
    assert(fabsf(reading.gyro_dps[0] - 1.0f) < 1.0e-6f);
    assert(fabsf(reading.gyro_dps[1] + 1.0f) < 1.0e-6f);
    burst[31] ^= 1u;
    assert(adis16505_decode_payload(&encoding, burst, sizeof(burst), &reading) == SENSOR_ERR_CHECKSUM);
    puts("PASS: all-zero rejection, valid counter rollover, signed fields and checksum mismatch");
    return 0;
}
