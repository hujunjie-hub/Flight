#!/usr/bin/env python3
"""Report ARM EABI enum-size attributes for all objects and the final ELF."""

import argparse
import collections
import re
import shutil
import subprocess
from pathlib import Path


def enum_attribute(readelf, path):
    result = subprocess.run(
        [readelf, "-A", str(path)],
        check=True, capture_output=True, text=True,
    )
    match = re.search(r"Tag_ABI_enum_size:\s*(.+)", result.stdout)
    return match.group(1).strip() if match else "unspecified"


def build_report(build_root, elf, readelf):
    objects = sorted(Path(build_root).rglob("*.o"))
    counts = collections.Counter()
    by_attribute = collections.defaultdict(list)
    for obj in objects:
        try:
            attribute = enum_attribute(readelf, obj)
        except subprocess.CalledProcessError:
            attribute = "readelf-error"
        counts[attribute] += 1
        by_attribute[attribute].append(obj.as_posix())

    elf_attribute = enum_attribute(readelf, elf)
    lines = [
        "ARM EABI enum-size attribute report",
        "ELF: %s" % Path(elf).as_posix(),
        "ELF Tag_ABI_enum_size: %s" % elf_attribute,
        "Object files inspected: %d" % len(objects),
        "Object attribute counts:",
    ]
    for attribute, count in sorted(counts.items()):
        lines.append("  %s: %d" % (attribute, count))

    for attribute in ("small", "unspecified", "readelf-error"):
        paths = by_attribute.get(attribute, [])
        if paths:
            lines.append("%s objects:" % attribute)
            lines.extend("  " + path for path in paths)

    if elf_attribute.lower() not in ("int", "forced"):
        lines.append(
            "WARNING: final ELF does not advertise 32-bit enum size. "
            "Do not treat the ABI enum-width check as passed."
        )
    return "\n".join(lines) + "\n"


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--build-root", default="build")
    parser.add_argument("--elf", default="Flight.elf")
    parser.add_argument("--readelf", default=shutil.which("arm-none-eabi-readelf") or "readelf")
    parser.add_argument("--output", default="")
    parser.add_argument("--require-int", action="store_true")
    args = parser.parse_args()

    report = build_report(args.build_root, args.elf, args.readelf)
    print(report, end="")
    if args.output:
        output = Path(args.output)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(report, encoding="utf-8")
    if args.require_int:
        elf_attribute = enum_attribute(args.readelf, args.elf).lower()
        object_attributes = [
            enum_attribute(args.readelf, obj).lower()
            for obj in Path(args.build_root).rglob("*.o")
        ]
        return 0 if elf_attribute in ("int", "forced") and all(
            attribute in ("int", "forced") for attribute in object_attributes
        ) else 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
