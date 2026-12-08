#!/usr/bin/env python3
"""Summarize downloaded Flight STATE and EVENTS CSV logs by boot and clock epoch."""
import argparse
import csv
from dataclasses import dataclass, field
import json
from pathlib import Path
import re
import sys


STATE_FIELDS = ("arm", "mode", "authority", "failsafe", "mission", "mission_id",
                "nav_valid_mask")
DIAGNOSTIC_FIELDS = ("battery_energy", "guidance_state", "guidance_reason",
                     "permit_reason", "actuator_fault_mask")
EVENT_FIELDS = ("event_id", "source_id", "reason_namespace", "reason_code", "severity",
                "authority_epoch", "directive_epoch", "permit_epoch")
MODES = {
    "arm": ("DISARMED", "ARMING", "ARMED", "DISARMING"),
    "mode": ("NONE", "MANUAL_RATE", "MANUAL_ATTITUDE", "ALT_HOLD", "POS_HOLD",
             "AUTO_MISSION", "AUTO_RETURN", "AUTO_LAND", "EMERGENCY_LAND"),
    "authority": ("NONE", "PILOT", "MISSION", "GCS_SUPERVISED"),
    "failsafe": ("NORMAL", "DEGRADED", "ACTION_REQUIRED", "TERMINAL"),
    "mission": ("IDLE", "LOADED", "RUNNING", "PAUSED", "ABORTED", "COMPLETED"),
    "battery_energy": ("UNKNOWN", "NORMAL", "LOW", "CRITICAL"),
}
TIMELINE_FIELDS = ("boot_id", "time_epoch", "time_us", "kind", "field", "previous", "value",
                   *EVENT_FIELDS)


def timestamp_us(value):
    whole, dot, fraction = value.partition(".")
    if not whole.isascii() or not whole.isdecimal() or (
        dot and (not fraction.isascii() or not fraction.isdecimal() or len(fraction) > 6)
    ):
        raise ValueError(f"invalid monotonic time {value!r}")
    return int(whole) * 1_000_000 + (int(fraction.ljust(6, "0")) if dot else 0)


def display(field_name, number):
    labels = MODES.get(field_name, ())
    return labels[number] if number < len(labels) else number


@dataclass
class Segment:
    first_us: int | None = None
    last_us: int = 0
    previous_state_us: int | None = None
    max_state_gap_us: int = 0
    state_rows: int = 0
    event_rows: int = 0
    event_drops_first: int | None = None
    event_drops_last: int | None = None
    highest_failsafe: int | None = None
    state: dict = field(default_factory=dict)

    def observe(self, when):
        self.first_us = when if self.first_us is None else min(self.first_us, when)
        self.last_us = max(self.last_us, when)

    def record_state(self, when, values, drops):
        if self.previous_state_us is not None:
            if when < self.previous_state_us:
                raise ValueError("state time moved backwards within one boot and epoch")
            self.max_state_gap_us = max(self.max_state_gap_us, when - self.previous_state_us)
        self.observe(when)
        self.previous_state_us = when
        self.state_rows += 1
        if self.event_drops_first is None:
            self.event_drops_first = drops
        self.event_drops_last = drops
        self.highest_failsafe = max(self.highest_failsafe or 0, values["failsafe"])
        changes = [(name, self.state.get(name), value) for name, value in values.items()
                   if self.state.get(name) != value]
        self.state = values
        return changes

    def summary(self):
        return {key: getattr(self, key) for key in (
            "first_us", "last_us", "state_rows", "event_rows", "max_state_gap_us",
            "event_drops_first", "event_drops_last", "highest_failsafe",
        )}


def unsigned(value):
    if not value.isascii() or not value.isdecimal():
        raise ValueError(f"invalid unsigned integer {value!r}")
    return int(value)


def analyze(paths, with_timeline=True):
    segments = {}
    timeline = []
    truncated = []
    inputs = {}
    for path in paths:
        with path.open(encoding="utf-8-sig", newline="") as stream:
            fields = next(csv.reader([stream.readline()], strict=True), [])
            if "record_time_s" in fields:
                state_fields = (*STATE_FIELDS, *(name for name in DIAGNOSTIC_FIELDS if name in fields))
                kind, time_field, numeric = "state", "record_time_s", (*state_fields, "event_drops")
            elif "event_time_s" in fields:
                kind, time_field, numeric = "event", "event_time_s", EVENT_FIELDS
            else:
                raise ValueError(f"{path}: not a Flight STATE or EVENTS log")
            required = {"boot_id_hex", time_field, *numeric}
            if len(fields) != len(set(fields)) or not required.issubset(fields):
                raise ValueError(f"{path}: invalid CSV columns, missing {sorted(required - set(fields))}")
            if kind in inputs:
                raise ValueError(f"{path}: provide only one {kind} log")
            inputs[kind] = str(path)
            for line_number, line in enumerate(stream, start=2):
                try:
                    row = next(csv.reader([line], strict=True))
                    if len(row) != len(fields):
                        raise ValueError(f"expected {len(fields)} columns, got {len(row)}")
                    values = dict(zip(fields, row))
                    boot = values["boot_id_hex"].lower()
                    if not re.fullmatch(r"[0-9a-f]{16}", boot) or int(boot, 16) == 0:
                        raise ValueError("invalid boot_id_hex")
                    epoch = unsigned(values.get("time_epoch", "0"))
                    when = timestamp_us(values[time_field])
                    data = {name: unsigned(values[name]) for name in numeric}
                except (ValueError, csv.Error) as error:
                    # A reset may leave one partial line at physical EOF.
                    if not line.endswith(("\n", "\r")):
                        truncated.append({"path": str(path), "line": line_number})
                        break
                    raise ValueError(f"{path}:{line_number}: {error}") from error
                segment = segments.setdefault((boot, epoch), Segment())
                identity = {"boot_id": boot, "time_epoch": epoch, "time_us": when}
                if kind == "state":
                    changes = segment.record_state(when, {name: data[name] for name in state_fields},
                                                   data["event_drops"])
                    if with_timeline:
                        for name, previous, value in changes:
                            timeline.append(dict(identity, kind="state", field=name,
                                                 previous=None if previous is None else display(name, previous),
                                                 value=display(name, value)))
                else:
                    segment.observe(when)
                    segment.event_rows += 1
                    if with_timeline:
                        timeline.append(dict(identity, kind="event", **data))
    timeline.sort(key=lambda row: (row["boot_id"], row["time_epoch"], row["time_us"]))
    summary = {
        "inputs": inputs,
        "truncated_tail": truncated,
        "segments": [dict(boot_id=boot, time_epoch=epoch, **segment.summary())
                     for (boot, epoch), segment in sorted(segments.items())],
    }
    return summary, timeline


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path, nargs="+", help="one STATE and/or one EVENTS file")
    parser.add_argument("--timeline", type=Path, help="write state changes and events to a new CSV")
    args = parser.parse_args()
    try:
        summary, timeline = analyze(args.logs, with_timeline=args.timeline is not None)
        if args.timeline:
            with args.timeline.open("x", encoding="utf-8", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=TIMELINE_FIELDS)
                writer.writeheader()
                writer.writerows(timeline)
    except (OSError, ValueError, csv.Error) as error:
        print(f"Flight log: {error}", file=sys.stderr)
        return 1
    print(json.dumps(summary, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
