#!/usr/bin/env python3
"""Create one H723 credential and replay seed on an offline factory station."""

import argparse
import hashlib
import hmac
import json
import os
from pathlib import Path
import secrets
import struct
import time

KEY_ADDRESS = 0x080E0000
REPLAY_ADDRESS = 0x100000
REPLAY_SECTORS = 8
SECTOR_SIZE = 4096
MAVLINK_EPOCH_NS = 1_420_070_400_000_000_000


def crc32c(data):
    value = 0xFFFFFFFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0x82F63B78 if value & 1 else 0)
    return value ^ 0xFFFFFFFF


def private_file(path, data):
    flags = os.O_CREAT | os.O_EXCL | os.O_WRONLY | getattr(os, "O_BINARY", 0)
    with os.fdopen(os.open(path, flags, 0o600), "wb") as file:
        file.write(data)


def create(output, uid, epoch, previous_epoch, peer, component, peer_link, local_link):
    if not 0 <= previous_epoch < epoch <= 0xFFFFFFFF:
        raise ValueError("Credential epoch must be greater than the previous epoch")
    if len(uid) != 3 or not all(0 <= word <= 0xFFFFFFFF for word in uid) or not any(uid):
        raise ValueError("Supply the three 32-bit STM32 UID words in address order")
    if not 2 <= peer <= 255 or not 1 <= component <= 255 or not all(
        0 <= link <= 255 for link in (peer_link, local_link)
    ):
        raise ValueError("Invalid MAVLink peer or link identifier")
    floor = (time.time_ns() - MAVLINK_EPOCH_NS) // 10_000
    if not 0 < floor < 0xFFFFFFFFFFFF:
        raise ValueError("Factory station UTC is outside the MAVLink timestamp range")

    output.mkdir(mode=0o700)
    key = secrets.token_bytes(32)
    credential = struct.pack("<4sIBBBBIII32sI", b"FGC1", epoch, peer, component,
                             peer_link, local_link, *uid, key, 0)
    seed = struct.pack("<4sIQ", b"FGR1", epoch, floor)
    tag = hmac.digest(key, b"Flight GCS replay v1" + seed, hashlib.sha256)[:16]
    private_file(output / "credential.bin", credential + struct.pack("<I", crc32c(credential)))
    private_file(output / "replay-seed.bin", seed + tag)
    private_file(output / "ground-signing-key.bin", key)
    public_layout = {
        "credential_epoch": epoch,
        "internal_flash_address": f"0x{KEY_ADDRESS:08x}",
        "external_nor_offset": f"0x{REPLAY_ADDRESS:06x}",
        "external_nor_bytes": REPLAY_SECTORS * SECTOR_SIZE,
        "peer_system": peer,
        "peer_component": component,
        "peer_link": peer_link,
        "local_link": local_link,
    }
    private_file(output / "provision-layout.json", (json.dumps(public_layout, indent=2) + "\n").encode())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True, help="New folder under protected factory storage")
    parser.add_argument("--uid", type=lambda value: int(value, 0), nargs=3, required=True)
    parser.add_argument("--epoch", type=int, required=True)
    parser.add_argument("--previous-epoch", type=int, default=0)
    parser.add_argument("--peer", type=int, required=True)
    parser.add_argument("--component", type=int, required=True)
    parser.add_argument("--peer-link", type=int, required=True)
    parser.add_argument("--local-link", type=int, required=True)
    args = parser.parse_args()
    try:
        create(args.output, args.uid, args.epoch, args.previous_epoch,
               args.peer, args.component, args.peer_link, args.local_link)
    except (OSError, ValueError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
