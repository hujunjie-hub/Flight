#include "mavlink/mavlink_signing.h"
#include "mavlink/mavlink_frame.h"
#include <string.h>

#define MAVLINK_HELPER static
#include "vendor/mavlink_sha256.h"
#undef MAVLINK_HELPER

enum { SIGNED_FLAG = 1, SIGNING_PREFIX_SIZE = 7, DIGEST_SIZE = 6 };
#define TIMESTAMP_MAX UINT64_C(0xffffffffffff)
#define MAX_PAST_TICKS UINT64_C(6000000)
#define MAX_FUTURE_TICKS UINT64_C(500000)

static void wipe(void *memory, size_t size)
{
    volatile uint8_t *bytes = memory;
    while (size-- != 0u)
        *bytes++ = 0u;
}

static void sha_final(mavlink_sha256_ctx *ctx, uint8_t output[32])
{
    uint8_t truncated[6];
    mavlink_sha256_final_48(ctx, truncated);
    for (unsigned i = 0; i < 32u; ++i)
        output[i] = (uint8_t)(ctx->counter[i / 4u] >> (24u - 8u * (i % 4u)));
    wipe(truncated, sizeof(truncated));
}

void mavlink_signing_storage_tag(const uint8_t key[MAVLINK_SIGNING_KEY_SIZE],
                                 const uint8_t record[16], uint8_t tag[16])
{
    static const char domain[] = "Flight GCS replay v1";
    mavlink_sha256_ctx ctx;
    uint8_t pad[64], digest[32];
    for (unsigned i = 0; i < sizeof(pad); ++i)
        pad[i] = (i < MAVLINK_SIGNING_KEY_SIZE ? key[i] : 0u) ^ 0x36u;
    mavlink_sha256_init(&ctx);
    mavlink_sha256_update(&ctx, pad, sizeof(pad));
    mavlink_sha256_update(&ctx, domain, sizeof(domain) - 1u);
    mavlink_sha256_update(&ctx, record, 16u);
    sha_final(&ctx, digest);
    for (unsigned i = 0; i < sizeof(pad); ++i)
        pad[i] ^= 0x36u ^ 0x5cu;
    mavlink_sha256_init(&ctx);
    mavlink_sha256_update(&ctx, pad, sizeof(pad));
    mavlink_sha256_update(&ctx, digest, sizeof(digest));
    sha_final(&ctx, digest);
    memcpy(tag, digest, 16u);
    wipe(&ctx, sizeof(ctx));
    wipe(pad, sizeof(pad));
    wipe(digest, sizeof(digest));
}

void mavlink_signing_close(MavlinkSigning *signing)
{
    wipe(signing, sizeof(*signing));
}

bool mavlink_signing_open(MavlinkSigning *signing, const MavlinkSigningCredential *credential,
                         uint64_t rx_floor, MavlinkSigningStoreFloor store_floor, void *context)
{
    mavlink_signing_close(signing);
    if (!credential || !store_floor || !credential->peer_system || credential->peer_system == 1u ||
        !credential->peer_component || !credential->credential_epoch || rx_floor >= TIMESTAMP_MAX)
        return false;

    uint8_t any_key_bit = 0u;
    for (size_t i = 0; i < sizeof(credential->key); ++i)
        any_key_bit |= credential->key[i];
    if (!any_key_bit)
        return false;

    signing->credential = *credential;
    signing->store_floor = store_floor;
    signing->context = context;
    signing->rx_floor = rx_floor;
    return true;
}

static uint64_t timestamp_read(const uint8_t *bytes)
{
    uint64_t value = 0u;
    for (unsigned i = 0; i < DIGEST_SIZE; ++i)
        value |= (uint64_t)bytes[i] << (8u * i);
    return value;
}

static void digest_frame(const MavlinkSigning *signing, const uint8_t *frame, size_t size,
                         uint8_t digest[DIGEST_SIZE])
{
    mavlink_sha256_ctx sha;
    mavlink_sha256_init(&sha);
    mavlink_sha256_update(&sha, signing->credential.key, MAVLINK_SIGNING_KEY_SIZE);
    mavlink_sha256_update(&sha, frame, (uint32_t)size);
    mavlink_sha256_final_48(&sha, digest);
    wipe(&sha, sizeof(sha));
}

static bool signed_header(const uint8_t *frame, size_t frame_size)
{
    return frame_size >= MAVLINK_V2_HEADER_SIZE + MAVLINK_CRC_SIZE &&
           frame[0] == MAVLINK_V2_MAGIC && frame[2] == SIGNED_FLAG &&
           frame_size == MAVLINK_V2_HEADER_SIZE + MAVLINK_CRC_SIZE + frame[1];
}

MavlinkSigningResult mavlink_signing_verify(MavlinkSigning *signing, const uint8_t *frame,
                                          size_t length, uint64_t now)
{
    if (!signing->store_floor || !now || now > TIMESTAMP_MAX || length < MAVLINK_SIGNATURE_SIZE ||
        !signed_header(frame, length - MAVLINK_SIGNATURE_SIZE))
        return MAVLINK_SIGNING_REJECTED;
    const uint8_t *prefix = frame + length - MAVLINK_SIGNATURE_SIZE;
    if (frame[5] != signing->credential.peer_system || frame[6] != signing->credential.peer_component ||
        prefix[0] != signing->credential.peer_link)
        return MAVLINK_SIGNING_REJECTED;
    const uint64_t stamp = timestamp_read(prefix + 1);
    if (stamp <= signing->rx_floor || (stamp < now && now - stamp > MAX_PAST_TICKS) ||
        (stamp > now && stamp - now > MAX_FUTURE_TICKS))
        return MAVLINK_SIGNING_REJECTED;

    uint8_t expected[DIGEST_SIZE];
    digest_frame(signing, frame, length - DIGEST_SIZE, expected);
    uint8_t difference = 0u;
    for (unsigned i = 0; i < DIGEST_SIZE; ++i)
        difference |= expected[i] ^ prefix[SIGNING_PREFIX_SIZE + i];
    if (difference)
        return MAVLINK_SIGNING_REJECTED;
    if (!signing->store_floor(signing->context, signing->credential.credential_epoch, stamp))
        return MAVLINK_SIGNING_PENDING;
    signing->rx_floor = stamp;
    return MAVLINK_SIGNING_VERIFIED;
}

size_t mavlink_signing_append(MavlinkSigning *signing, uint8_t *frame, size_t length,
                              size_t capacity, uint64_t now)
{
    if (!signing->store_floor || !now || now > TIMESTAMP_MAX || signing->last_tx == TIMESTAMP_MAX ||
        length > capacity || capacity - length < MAVLINK_SIGNATURE_SIZE || !signed_header(frame, length))
        return 0u;
    const uint64_t stamp = now > signing->last_tx ? now : signing->last_tx + 1u;
    uint8_t *prefix = frame + length;
    prefix[0] = signing->credential.local_link;
    for (unsigned i = 0; i < DIGEST_SIZE; ++i)
        prefix[1u + i] = (uint8_t)(stamp >> (8u * i));
    digest_frame(signing, frame, length + SIGNING_PREFIX_SIZE, prefix + SIGNING_PREFIX_SIZE);
    signing->last_tx = stamp;
    return length + MAVLINK_SIGNATURE_SIZE;
}
