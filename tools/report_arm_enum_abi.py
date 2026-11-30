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


ENUM_NEUTRAL_ASSEMBLY = {
    "h723_reset_enum_neutral.o", "cortex_m7_context_enum_neutral.o",
}


def build_report(build_root, elf, readelf, expected, link_map):
    if link_map:
        loaded = re.findall(r"^LOAD (.+\.o)\s*$",
                            Path(link_map).read_text(encoding="utf-8"), re.MULTILINE)
        base = Path(build_root).resolve()
        objects = sorted({Path(name) for name in loaded
                          if Path(name).resolve().is_relative_to(base)})
    else:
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

    compatible = {expected, "forced"} if expected == "int" else {expected}
    mismatches = [
        (attribute, path) for attribute, paths in by_attribute.items()
        for path in paths if attribute.lower() not in compatible and
        not (attribute == "unspecified" and Path(path).name in ENUM_NEUTRAL_ASSEMBLY)
    ]
    passed = bool(objects) and elf_attribute.lower() in compatible and not mismatches
    lines.append("Expected matching build convention: %s" % expected)
    if not passed:
        lines.append(
            "ERROR: final ELF and build objects must match the expected enum convention."
        )
        lines.extend("  %s: %s" % item for item in mismatches)
    else:
        lines.append("Enum convention: PASS")
    return "\n".join(lines) + "\n", passed


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--build-root", default="build")
    parser.add_argument("--elf", default="Flight.elf")
    parser.add_argument("--map", dest="link_map")
    parser.add_argument("--readelf", default=shutil.which("arm-none-eabi-readelf") or "readelf")
    parser.add_argument("--output", default="")
    gates = parser.add_mutually_exclusive_group()
    gates.add_argument("--require-int", action="store_true")
    gates.add_argument("--require-uniform", choices=("small", "int"))
    args = parser.parse_args()

    report, passed = build_report(args.build_root, args.elf, args.readelf,
                                  args.require_uniform or "int", args.link_map)
    print(report, end="")
    if args.output:
        output = Path(args.output)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(report, encoding="utf-8")
    if args.require_int or args.require_uniform:
        return 0 if passed else 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
