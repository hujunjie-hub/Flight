#include "dshot_packet.h"
#define FLIGHT_DRIVER_CODEC_TEST
#include "../../sensor_device/imu/adis16505.c"
#include "../../sensor_device/barometer/bmp585.c"
#include "../../sensor_device/time_base/timer_capture.c"
#include "../../sensor_device/actuator/dshot.c"
#undef FLIGHT_DRIVER_CODEC_TEST
#include <math.h>
#include <stdio.h>
#include <stdint.h>
static unsigned checks,failures;
#define CHECK(value) do { checks++; if (!(value)) { failures++; printf("FAIL line %u\n",(unsigned)__LINE__); } } while(0)

static void check_adis_temperature(void)
{
    const uint8_t extended[32] = {[26] = 0x00, [27] = 0xfa, [31] = 0xfa};
    const uint8_t basic[20] = {[14] = 0xfe, [15] = 0x70, [18] = 0x01, [19] = 0x6e};
    Adis16505Encoding encoding = adis16505_default_encoding();
    ImuReading reading = {0};

    CHECK(adis16505_decode_payload(&encoding, extended, sizeof(extended), &reading) == SENSOR_OK);
    CHECK(fabsf(reading.temperature_c - 25.0f) < 0.01f);
    encoding.extended = false;
    CHECK(adis16505_decode_payload(&encoding, basic, sizeof(basic), &reading) == SENSOR_OK);
    CHECK(fabsf(reading.temperature_c - (-40.0f)) < 0.01f);
}

static void check_bmp585_payload(void)
{
    const uint8_t below_zero[6] = {0x00, 0x80, 0xf3, 0x00, 0xa8, 0x61};
    const uint8_t above_zero[6] = {0x00, 0x40, 0x19, 0x00, 0xa8, 0x61};
    /* Signed 24.6 pressure: all-ones must decode to -1 LSB = -1/64 Pa, not to
     * +262143.98 Pa. */
    const uint8_t negative_pressure[6] = {0x00, 0x00, 0x00, 0xff, 0xff, 0xff};
    BarometerReading reading = {0};

    CHECK(bmp585_decode_payload(below_zero, &reading) == SENSOR_OK);
    CHECK(reading.temperature_c == -12.5 && reading.pressure_pa == 100000.0);
    CHECK(bmp585_decode_payload(above_zero, &reading) == SENSOR_OK);
    CHECK(reading.temperature_c == 25.25 && reading.pressure_pa == 100000.0);
    CHECK(bmp585_decode_payload(negative_pressure, &reading) == SENSOR_OK);
    CHECK(reading.pressure_pa == -0.015625);
}

static void check_bmp585_capture_tick(void)
{
    uint64_t capture = 0;
    const uint32_t tick_hz = 10000000u;

    /* Normal case: DRDY edge 10000 ticks (1 ms) before the task-side read. */
    CHECK(bmp585_resolve_capture_tick(1000000u, 990000u, tick_hz, &capture) && capture == 990000u);
    /* 32-bit TIM2 wrap between the capture and the resolution read. */
    CHECK(bmp585_resolve_capture_tick(UINT64_C(0x100000000) + 10000u, 0xfffffff0u, tick_hz,
                                      &capture) &&
          capture == UINT64_C(0xfffffff0));
    CHECK(bmp585_resolve_capture_tick(1000000u, 920001u, tick_hz, &capture) && capture == 920001u);
    CHECK(!bmp585_resolve_capture_tick(1000000u, 920000u, tick_hz, &capture));
    CHECK(!bmp585_resolve_capture_tick(1000000u, 900000u, tick_hz, &capture));
    CHECK(!bmp585_resolve_capture_tick(10000u, 0xfffffff0u, tick_hz, &capture));
    /* Impossible future capture, missing tick rate and null output are rejected. */
    CHECK(!bmp585_resolve_capture_tick(1000000u, 1000001u, tick_hz, &capture));
    /* A 70 ms old capture is outside the acceptance window. */
    CHECK(!bmp585_resolve_capture_tick(100000000u, 99300000u, tick_hz, &capture));
    CHECK(!bmp585_resolve_capture_tick(1000000u, 900000u, 0u, &capture));
    CHECK(!bmp585_resolve_capture_tick(1000000u, 900000u, tick_hz, NULL));
}

static void check_bmp585_retry_edge(void)
{
    CHECK(bmp585_retry_edge(true, true, 4u, 4u));
    CHECK(!bmp585_retry_edge(true, false, 4u, 4u));
    CHECK(!bmp585_retry_edge(false, true, 4u, 4u));
    CHECK(!bmp585_retry_edge(true, true, UINT32_MAX, 0u));
    CHECK(bmp585_retry_window(169999u, 100000u, 10000000u));
    CHECK(!bmp585_retry_window(170000u, 100000u, 10000000u));
    CHECK(bmp585_retry_window(20000u, 0xfffffff0u, 10000000u));
    CHECK(!bmp585_retry_window(20000u, 10000u, 0u));
    /* A failed transaction keeps the conversion only while the same latched
     * edge is still pending; a newer edge replaced it. */
    CHECK(bmp585_edge_retryable(1u, true, 5u, 5u));
    CHECK(!bmp585_edge_retryable(0u, true, 5u, 5u));
    CHECK(!bmp585_edge_retryable(1u, false, 5u, 5u));
    CHECK(!bmp585_edge_retryable(1u, true, 5u, 6u));
}

int main(void)
{
    uint16_t words[17], frame[4]={0x8000u,0x0001u,0xaaaau,0x5555u};
    uint8_t wire[34]; uint32_t out[68]; unsigned i;
    CHECK(dshot_encode_packet(0,0)==0x0000u);
    CHECK(dshot_encode_packet(48,0)==0x0606u);
    CHECK(dshot_encode_packet(2047,1)==0xffffu);
    CHECK(dshot_encode_packet(2048,0)==0u);
    CHECK(dshot_encode_packet(48,2)==0u);
    dshot_encode_dma(frame,344,688,out);
    /* Golden serialization: preloaded MSB is excluded from DMA; channel1's
     * only one is already sent, channel2's LSB must be the final data bit. */
    for(i=0;i<15;i++) CHECK(out[i*4u]==344u);
    for(i=0;i<14;i++) CHECK(out[i*4u+1u]==344u);
    CHECK(out[57]==688u);
    CHECK(out[2]==344u && out[6]==688u && out[58]==344u);
    CHECK(out[3]==688u && out[7]==344u && out[59]==688u);
    for(i=60;i<68;i++) CHECK(out[i]==0u);
    words[0]=0xdeadu;
    for(i=1;i<16;i++) words[i]=(uint16_t)(0x0100u+i);
    words[16]=0x0087u; /* sum of 15 high bytes (1) and low bytes 1..15 */
    imu_burst_to_bytes(words,wire);
    CHECK(wire[0]==0xdeu && wire[1]==0xadu && wire[2]==1u && wire[3]==1u);
    CHECK(wire[30]==1u && wire[31]==15u && wire[32]==0u && wire[33]==0x87u);
    CHECK(imu_burst_checksum_valid(wire));
    wire[0]^=0xffu; CHECK(imu_burst_checksum_valid(wire));
    wire[3]^=1u; CHECK(!imu_burst_checksum_valid(wire)); wire[3]^=1u;
    wire[33]^=1u; CHECK(!imu_burst_checksum_valid(wire));
    check_adis_temperature();
    check_bmp585_payload();
    check_bmp585_capture_tick();
    check_bmp585_retry_edge();
    CHECK(timer_extend_capture(7,0,100,110)==UINT64_C(0x700000064));
    CHECK(timer_extend_capture(7,1,0xfffffffeu,3)==UINT64_C(0x7fffffffe));
    CHECK(timer_extend_capture(7,1,2,3)==UINT64_C(0x800000002));
    CHECK(timer_extend_capture(0xffffffffu,1,2,3)==2u);
    printf("driver codec: %u checks, %u failures\n",checks,failures);
    return failures ? 1 : 0;
}
