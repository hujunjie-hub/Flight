#!/usr/bin/env python3
"""Sign or verify an offline release artifact with a caller-supplied Ed25519 key.

Verification binds the image to the expected profile, source commit and
minimum security version. This tool performs no installation or board I/O.
"""
import argparse
import base64
from hashlib import sha256
import json
from pathlib import Path
import re
import subprocess
import tempfile


SCHEMA = "flight-release-artifact/v1"
MANIFEST_FIELDS = {"schema", "profile", "commit", "security_version", "size", "sha256"}
ED25519_SPKI_PREFIX = bytes.fromhex("302a300506032b6570032100")


def unique_members(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON field {key}")
        result[key] = value
    return result


def canonical(manifest):
    return json.dumps(manifest, sort_keys=True, separators=(",", ":"),
                      ensure_ascii=True, allow_nan=False).encode("ascii")


def image_digest(path):
    digest = sha256()
    size = 0
    with path.open("rb") as image:
        for data in iter(lambda: image.read(256 * 1024), b""):
            digest.update(data)
            size += len(data)
    if not size:
        raise ValueError("image is empty")
    return size, digest.hexdigest()


def openssl(*arguments):
    result = subprocess.run(["openssl", *map(str, arguments)], check=False,
                            stdin=subprocess.DEVNULL, capture_output=True, timeout=30)
    if result.returncode:
        raise ValueError("OpenSSL operation failed")
    return result.stdout


def signature_for(manifest, key, verify_signature=None):
    key = key.resolve(strict=True)
    public = [] if verify_signature is None else ["-pubin"]
    der = openssl("pkey", *public, "-in", key, "-pubout", "-outform", "DER")
    if not der.startswith(ED25519_SPKI_PREFIX) or len(der) != len(ED25519_SPKI_PREFIX) + 32:
        raise ValueError("an Ed25519 key is required")

    with tempfile.TemporaryDirectory(prefix="flight-release-") as temp:
        data = Path(temp) / "manifest"
        data.write_bytes(canonical(manifest))
        if verify_signature is None:
            signature = openssl("pkeyutl", "-sign", "-rawin", "-inkey", key, "-in", data)
            if len(signature) != 64:
                raise ValueError("unexpected Ed25519 signature size")
            return signature

        sig_file = Path(temp) / "signature"
        sig_file.write_bytes(verify_signature)
        openssl("pkeyutl", "-verify", "-rawin", "-pubin", "-inkey", key,
                "-in", data, "-sigfile", sig_file)
        return None


def sign(args):
    size, digest = image_digest(args.image)
    manifest = {"schema": SCHEMA, "profile": args.profile, "commit": args.commit,
                "security_version": args.security_version, "size": size, "sha256": digest}
    signature = base64.b64encode(signature_for(manifest, args.key)).decode("ascii")
    with args.envelope.open("x", encoding="utf-8", newline="\n") as output:
        json.dump({"manifest": manifest, "signature": signature}, output, indent=2)
        output.write("\n")


def verify(args):
    with args.envelope.open("rb") as source:
        data = source.read(16385)
    if len(data) > 16384:
        raise ValueError("release envelope exceeds its size limit")
    envelope = json.loads(data, object_pairs_hook=unique_members)
    if not isinstance(envelope, dict) or set(envelope) != {"manifest", "signature"}:
        raise ValueError("invalid release envelope")
    manifest = envelope["manifest"]
    if not isinstance(manifest, dict) or set(manifest) != MANIFEST_FIELDS:
        raise ValueError("invalid release manifest")
    if (manifest["schema"] != SCHEMA or manifest["profile"] != args.profile or
            manifest["commit"] != args.commit):
        raise ValueError("release schema, profile or source commit mismatch")
    version = manifest["security_version"]
    if type(version) is not int or not args.min_security_version <= version <= 0xFFFFFFFF:
        raise ValueError("release security version is invalid or below the minimum")
    if type(manifest["size"]) is not int or manifest["size"] <= 0:
        raise ValueError("invalid firmware size")
    signature = envelope["signature"]
    if not isinstance(signature, str):
        raise ValueError("invalid signature encoding")
    signature = base64.b64decode(signature, validate=True)
    if len(signature) != 64:
        raise ValueError("invalid Ed25519 signature size")
    signature_for(manifest, args.key, signature)
    if image_digest(args.image) != (manifest["size"], manifest["sha256"]):
        raise ValueError("release image size or SHA256 mismatch")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="action", required=True)
    for name in ("sign", "verify"):
        command = sub.add_parser(name)
        command.add_argument("--image", required=True, type=Path)
        command.add_argument("--envelope", required=True, type=Path)
        command.add_argument("--key", required=True, type=Path)
        command.add_argument("--profile", required=True)
        command.add_argument("--commit", required=True)
    sub.choices["sign"].add_argument("--security-version", required=True, type=int)
    sub.choices["verify"].add_argument("--min-security-version", required=True, type=int)
    args = parser.parse_args()
    if not re.fullmatch(r"[A-Za-z0-9_.-]{1,80}", args.profile):
        parser.error("invalid profile identifier")
    if not re.fullmatch(r"[0-9a-f]{40}", args.commit):
        parser.error("a full lowercase Git commit is required")
    version = args.security_version if args.action == "sign" else args.min_security_version
    if not 1 <= version <= 0xFFFFFFFF:
        parser.error("security versions must be positive 32-bit integers")
    try:
        if args.action == "sign":
            sign(args)
        else:
            verify(args)
    except (OSError, ValueError, subprocess.TimeoutExpired) as error:
        parser.exit(1, f"Release artifact rejected: {error}\n")
    outcome = "signed" if args.action == "sign" else "verified"
    print(f"Release artifact {outcome}")


if __name__ == "__main__":
    main()
