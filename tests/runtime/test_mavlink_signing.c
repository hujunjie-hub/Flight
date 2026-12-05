#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "mavlink/mavlink_signing.h"

/* Independently generated with Python hashlib and MAVLink X.25 CRC. */
static const char first_hex[] =
    "fd21010019ffbe4c00000000803f0000000000000000000000000000000000000000000000002c010100009d4a03809698000000c02e456e880d";
static const char second_hex[] =
    "fd21010019ffbe4c00000000803f0000000000000000000000000000000000000000000000002c010100009d4a03819698000000e0efd039d3d0";

static void decode(const char *hex, uint8_t *out, size_t size)
{
    assert(strlen(hex) == size * 2u);
    for (size_t i = 0; i < size; ++i) {
        unsigned value;
        assert(sscanf(hex + 2u * i, "%2x", &value) == 1);
        out[i] = (uint8_t)value;
    }
}

typedef struct { uint64_t saved; bool offline; } TestStorage;

static bool store_floor(void *context, uint32_t epoch, uint64_t value)
{
    TestStorage *storage = context;
    assert(epoch == 4u && value > storage->saved);
    if (storage->offline)
        return false;
    storage->saved = value;
    return true;
}

int main(void)
{
    const uint64_t now = 10000000u;
    uint8_t first[(sizeof(first_hex) - 1u) / 2u], second[sizeof(first)], signed_frame[sizeof(first)];
    decode(first_hex, first, sizeof(first));
    decode(second_hex, second, sizeof(second));
    MavlinkSigningCredential credential = {
        .peer_system = 255u, .peer_component = 190u, .peer_link = 3u, .local_link = 3u,
        .credential_epoch = 4u
    };
    MavlinkSigning signing;
    TestStorage storage = {0};
    assert(!mavlink_signing_open(&signing, &credential, 0u, store_floor, &storage));
    for (unsigned i = 0; i < sizeof(credential.key); ++i)
        credential.key[i] = (uint8_t)(i + 1u);
    assert(mavlink_signing_open(&signing, &credential, storage.saved, store_floor, &storage));
    assert(!mavlink_signing_verify(&signing, first, sizeof(first), 0u));
    assert(!mavlink_signing_verify(&signing, first, sizeof(first) - 1u, now));
    assert(!mavlink_signing_verify(&signing, first, sizeof(first), now + 6000001u));
    assert(!mavlink_signing_verify(&signing, first, sizeof(first), now - 500001u));
    first[12] ^= 1u;
    assert(!mavlink_signing_verify(&signing, first, sizeof(first), now));
    first[12] ^= 1u;
    first[sizeof(first) - MAVLINK_SIGNATURE_SIZE] ^= 1u;
    assert(!mavlink_signing_verify(&signing, first, sizeof(first), now));
    first[sizeof(first) - MAVLINK_SIGNATURE_SIZE] ^= 1u;
    assert(storage.saved == 0u);
    storage.offline = true;
    assert(mavlink_signing_verify(&signing, first, sizeof(first), now) == MAVLINK_SIGNING_PENDING);
    assert(storage.saved == 0u);
    storage.offline = false;
    assert(mavlink_signing_verify(&signing, first, sizeof(first), now) == MAVLINK_SIGNING_VERIFIED);
    assert(storage.saved == now);
    assert(!mavlink_signing_verify(&signing, first, sizeof(first), now));
    assert(mavlink_signing_open(&signing, &credential, storage.saved, store_floor, &storage));
    assert(!mavlink_signing_verify(&signing, first, sizeof(first), now));
    assert(mavlink_signing_verify(&signing, second, sizeof(second), now) == MAVLINK_SIGNING_VERIFIED);

    const size_t body = sizeof(signed_frame) - MAVLINK_SIGNATURE_SIZE;
    memcpy(signed_frame, first, body);
    assert(mavlink_signing_append(&signing, signed_frame, body, body, now) == 0u);
    assert(mavlink_signing_append(&signing, signed_frame, body, sizeof(signed_frame), now) == sizeof(first));
    assert(memcmp(signed_frame, first, sizeof(first)) == 0);
    assert(mavlink_signing_append(&signing, signed_frame, body, sizeof(signed_frame), now) == sizeof(second));
    assert(memcmp(signed_frame, second, sizeof(second)) == 0);
    mavlink_signing_close(&signing);
    assert(!mavlink_signing_verify(&signing, second, sizeof(second), now));
    puts("MAVLink signing vectors, peer binding and restart replay protection: PASS");
}
