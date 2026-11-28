#include "um982.h"
#include "unicore_ascii/unicore_ascii.h"
#include <stdio.h>
#include <string.h>

static unsigned checks, failures;
#define CHECK(value) do { ++checks; if (!(value)) { ++failures; printf("FAIL line %u\n", __LINE__); } } while (0)

static size_t accepted;
static size_t write_limit;
static char tx_bytes[64];

rt_device_t rt_device_find(const char *name) { (void)name; return RT_NULL; }
rt_err_t rt_device_control(rt_device_t device, int command, void *arg)
{
    (void)device; (void)command; (void)arg;
    return -RT_ERROR;
}
rt_err_t rt_device_open(rt_device_t device, rt_uint16_t flags)
{
    (void)device; (void)flags;
    return -RT_ERROR;
}
rt_ssize_t rt_device_write(rt_device_t device, int pos, const void *data, size_t len)
{
    (void)device; (void)pos;
    const size_t count = len < write_limit ? len : write_limit;
    if (count > sizeof(tx_bytes) - accepted)
        return -RT_ERROR;
    memcpy(tx_bytes + accepted, data, count);
    accepted += count;
    return (rt_ssize_t)count;
}

int main(void)
{
    rt_device_t device = (rt_device_t)&accepted;
    rt_size_t offset = 0;
    write_limit = 7;
    CHECK(!um982_request_navigation_logs(device, "COM1", &offset) && offset == 7);
    write_limit = 0;
    CHECK(!um982_request_navigation_logs(device, "COM1", &offset) && offset == 7);
    write_limit = sizeof(tx_bytes);
    CHECK(um982_request_navigation_logs(device, "COM1", &offset) && offset == 0);
    CHECK(strcmp(tx_bytes, "BESTNAVA COM1 0.1\r\nRECTIMEA COM1 1\r\nCONFIG\r\n") == 0);
    offset = UINT32_MAX;
    CHECK(!um982_request_navigation_logs(device, "COM1", &offset));
    CHECK(!um982_request_navigation_logs(RT_NULL, "COM1", &offset));
    CHECK(!um982_request_navigation_logs(device, "TOO-LONG-PORT", &offset));

    UnicoreAsciiParser parser = {0};
    UnicoreAsciiMessage message;
    CHECK(unicore_ascii_feed(&parser, '#', &message) == 0);
    for (unsigned i = 0; i < 2u * UNICORE_ASCII_LINE_CAPACITY; ++i)
        (void)unicore_ascii_feed(&parser, 'x', &message);
    CHECK(parser.overflows == 1 && parser.valid_frames == 0);
    CHECK(unicore_ascii_feed(&parser, '#', &message) == 0 && parser.length == 1);
    const char rectime[] = "#RECTIMEA,97,GPS,FINE,2190,365121000,0,0,18,12;VALID,3.580410506e-04,0.000000000e+00,-18.00000000000,2021,12,30,5,25,3000,VALID*7e364e74\r\n";
    for (size_t i = 0; i < sizeof(rectime) - 1; ++i)
        (void)unicore_ascii_feed(&parser, (uint8_t)rectime[i], &message);
    CHECK(parser.valid_frames == 1 && message.kind == UNICORE_ASCII_RECTIME);

    const char pps_config[] = "$CONFIG,PPS,CONFIG PPS ENABLE GPS POSITIVE 500000 1000 0 0*6E\r\n";
    int result = 0;
    for (size_t i = 0; i < sizeof(pps_config) - 1; ++i)
        result = unicore_ascii_feed(&parser, (uint8_t)pps_config[i], &message);
    CHECK(result == 1 && message.kind == UNICORE_ASCII_PPS_CONFIGURATION);
    CHECK(message.pps_configuration_valid);
    for (size_t i = 0; i < sizeof(pps_config) - 1; ++i) {
        const uint8_t byte = (uint8_t)(i == 44u ? '9' : pps_config[i]);
        result = unicore_ascii_feed(&parser, byte, &message);
    }
    CHECK(result == -2 && parser.crc_errors == 1u);
    const char wrong_polarity[] = "$CONFIG,PPS,CONFIG PPS ENABLE GPS NEGATIVE 500000 1000 0 0*66\r\n";
    for (size_t i = 0; i < sizeof(wrong_polarity) - 1; ++i)
        result = unicore_ascii_feed(&parser, (uint8_t)wrong_polarity[i], &message);
    CHECK(result == 1 && message.kind == UNICORE_ASCII_PPS_CONFIGURATION);
    CHECK(!message.pps_configuration_valid);
    const char different_width[] = "$CONFIG,PPS,CONFIG PPS ENABLE GPS POSITIVE 100000 1000 0 0*6A\r\n";
    for (size_t i = 0; i < sizeof(different_width) - 1; ++i)
        result = unicore_ascii_feed(&parser, (uint8_t)different_width[i], &message);
    CHECK(result == 1 && message.kind == UNICORE_ASCII_PPS_CONFIGURATION);
    CHECK(message.pps_configuration_valid);
    const char shifted_edge[] = "$CONFIG,PPS,CONFIG PPS ENABLE GPS POSITIVE 500000 1000 1 0*6F\r\n";
    for (size_t i = 0; i < sizeof(shifted_edge) - 1; ++i)
        result = unicore_ascii_feed(&parser, (uint8_t)shifted_edge[i], &message);
    CHECK(result == 1 && message.kind == UNICORE_ASCII_PPS_CONFIGURATION);
    CHECK(!message.pps_configuration_valid);

    /* Indoor/no-fix captures from the real receiver (HM-2026-11-27 bench):
     * structurally valid logs with UNKNOWN/INSUFFICIENT_OBS must count as
     * "no solution", not as malformed frames. */
    UnicoreAsciiParser indoor = {0};
    const char bestnav_unknown[] =
        "#BESTNAVA,84,GPS,UNKNOWN,1,3500,18975,0,18,1;INSUFFICIENT_OBS,NONE,"
        "0.00000000000,0.00000000000,0.0000,0.0000,ERROR,0.0000,0.0000,0.0000,\"\","
        "0.000,0.000,0,0,0,0,0,00,00,00,INSUFFICIENT_OBS,NONE,0.000,0.000,0.0000,"
        "0.000000,0.0000,0.0000,0.0000*e4780d69\r\n";
    for (size_t i = 0; i < sizeof(bestnav_unknown) - 1; ++i)
        CHECK(unicore_ascii_feed(&indoor, (uint8_t)bestnav_unknown[i], &message) <= 2);
    CHECK(indoor.valid_frames == 0 && indoor.malformed_frames == 0 &&
          indoor.no_solution_frames == 1 && indoor.crc_errors == 0);
    CHECK(message.kind == UNICORE_ASCII_BESTNAV && message.pvt.valid_flags == 0);
    const char rectime_invalid[] =
        "#RECTIMEA,97,GPS,UNKNOWN,1,3500,18975,0,18,1;INVALID,0.000000000e+00,"
        "0.000000000e+00,0.00000000000,2026,11,27,8,0,0,INVALID*781fb8a9\r\n";
    for (size_t i = 0; i < sizeof(rectime_invalid) - 1; ++i)
        CHECK(unicore_ascii_feed(&indoor, (uint8_t)rectime_invalid[i], &message) <= 2);
    CHECK(indoor.malformed_frames == 0 && indoor.no_solution_frames == 2);
    CHECK(message.kind == UNICORE_ASCII_RECTIME);
    printf("UM982 transport: %u checks, %u failures\n", checks, failures);
    return failures != 0;
}
