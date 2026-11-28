"""H723 four-driver HIL bench (target-board evidence, not Host/SIL).

Talks to the flight console (default COM7, 115200) and samples the on-board
diagnostic commands every interval:

  driver_status  timebase / IMU / MAG / BARO / UART counters
  sensors        slow-sensor sample, timestamp and submission counters
  link_status    GNSS parser / UART / RC / radio counters
  ps, free       stack high-water marks and heap state

Counters are absolute and may be reset by a target reboot, so every rate is
computed per interval and intervals with a decreasing counter are recorded as
``reset`` instead of producing a bogus negative rate.

Exit code 0 only when all configured checks pass. Raw console text and a JSON
summary are written to --out.

Usage (needs pyserial):
  python tests/drivers/hil_driver_bench.py --duration 60 --out build/validation/....
  python tests/drivers/hil_driver_bench.py --require-gnss-frames

This script requires the physical board and a BENCH_INHIBIT bench image. It is
NOT part of the Host/CI driver gate (tests/drivers/check_drivers.py).
"""
import argparse
import json
import re
import sys
import time
from pathlib import Path

try:
    import serial
except ImportError:  # pragma: no cover - environment guard
    print("pyserial is required (pip install pyserial)", file=sys.stderr)
    raise SystemExit(2)


def send(port, command, wait_s=0.9):
    port.write(("\r" + command + "\r").encode())
    end = time.monotonic() + wait_s
    raw = bytearray()
    while time.monotonic() < end:
        raw.extend(port.read(port.in_waiting or 1))
    return raw.decode("utf-8", "backslashreplace")


def parse_counters(text):
    """Return a flat dict of the counters printed by the diagnostic commands."""
    out = {}
    m = re.search(r"timebase: tick=(\d+) Hz lost=(\d+) imu_capture=(\d+)", text)
    if m:
        out["tick_hz"] = int(m.group(1))
        out["timebase_lost"] = int(m.group(2))
        out["imu_capture"] = int(m.group(3))
    m = re.search(r"imu: received=(\d+) dropped=(\d+) errors=(\d+) checksum=(\d+) ring_drop=(\d+)", text)
    if m:
        out["imu_received"] = int(m.group(1))
        out["imu_dropped"] = int(m.group(2))
        out["imu_errors"] = int(m.group(3))
        out["imu_checksum"] = int(m.group(4))
        out["imu_ring_drop"] = int(m.group(5))
    m = re.search(r"mag_sensor: samples=(\d+) errors=(\d+)", text)
    if m:
        out["mag_samples"] = int(m.group(1))
        out["mag_errors"] = int(m.group(2))
    m = re.search(r"barometer: samples=(\d+) errors=(\d+) drdy=(\d+) missed=(\d+)", text)
    if m:
        out["baro_samples"] = int(m.group(1))
        out["baro_errors"] = int(m.group(2))
        out["baro_drdy"] = int(m.group(3))
        out["baro_missed"] = int(m.group(4))
    m = re.search(r"uart2 rx=(\d+) lost=(\d+) err=(\d+); uart3 rx=(\d+) lost=(\d+) err=(\d+); "
                  r"uart4 rx=(\d+) lost=(\d+) err=(\d+)", text)
    if m:
        out["uart2_rx"], out["uart2_lost"], out["uart2_err"] = (int(m.group(i)) for i in (1, 2, 3))
        out["uart3_rx"], out["uart3_lost"], out["uart3_err"] = (int(m.group(i)) for i in (4, 5, 6))
        out["uart4_rx"], out["uart4_lost"], out["uart4_err"] = (int(m.group(i)) for i in (7, 8, 9))
    m = re.search(r"GNSS frames=(\d+) crc=(\d+) malformed=(\d+) overflow=(\d+) unmapped=(\d+) rejected=(\d+)", text)
    if m:
        out["gnss_frames"], out["gnss_crc"], out["gnss_malformed"] = (int(m.group(i)) for i in (1, 2, 3))
        out["gnss_overflow"], out["gnss_unmapped"], out["gnss_rejected"] = (int(m.group(i)) for i in (4, 5, 6))
    m = re.search(r"GNSS stream_gaps=(\d+) budget_full=(\d+) log_requests=(\d+)", text)
    if m:
        out["gnss_stream_gaps"] = int(m.group(1))
        out["gnss_budget_full"] = int(m.group(2))
        out["gnss_log_requests"] = int(m.group(3))
    m = re.search(r"baro=(\d+) mag=(\d+) rejected=(\d+) untrusted_sample_time=(\d+) submitted=(\d+)", text)
    if m:
        out["m2_baro"] = int(m.group(1))
        out["m2_mag"] = int(m.group(2))
        out["m2_rejected"] = int(m.group(3))
        out["m2_untrusted"] = int(m.group(4))
        out["m2_baro_submitted"] = int(m.group(5))
    m = re.search(r"pressure=(-?\d+) Pa altitude=(-?\d+) cm mag_sensor=\((-?\d+),(-?\d+),(-?\d+)\)", text)
    if m:
        out["baro_pa"] = int(m.group(1))
        out["altitude_cm"] = int(m.group(2))
        out["mag_nt"] = [int(m.group(i)) for i in (3, 4, 5)]
    m = re.search(r"RC frames=(\d+) quality=(\d+) last_age_us=(\d+)", text)
    if m:
        out["rc_frames"] = int(m.group(1))
        out["rc_quality"] = int(m.group(2))
    return out


def sample(port, out_dir, index):
    text = ""
    for command in ("driver_status", "sensors", "link_status", "ps", "free"):
        text += send(port, command)
    (out_dir / f"sample-{index:03d}.log").write_text(text, encoding="utf-8")
    counters = parse_counters(text)
    counters["host_monotonic_s"] = time.monotonic()
    return counters


def delta(prev, cur, keys):
    values = {}
    reset = False
    for key in keys:
        if key not in prev or key not in cur:
            continue
        d = cur[key] - prev[key]
        if d < 0:
            reset = True
        values[key] = d
    return values, reset


COUNTER_KEYS = [
    "imu_received", "imu_dropped", "imu_errors", "imu_checksum", "imu_ring_drop",
    "mag_samples", "mag_errors", "baro_samples", "baro_errors", "baro_drdy", "baro_missed",
    "uart4_rx", "uart4_lost", "uart4_err",
    "gnss_frames", "gnss_crc", "gnss_malformed", "gnss_overflow", "gnss_unmapped",
    "gnss_rejected", "gnss_stream_gaps", "gnss_budget_full", "gnss_log_requests",
    "m2_baro", "m2_mag", "m2_rejected", "m2_untrusted", "m2_baro_submitted",
]



def resolve_console(requested):
    """Return a serial port whose flight console answers driver_status."""
    if requested and requested.lower() != "auto":
        return requested
    try:
        from serial.tools import list_ports
    except ImportError:
        return None
    for device in [p.device for p in list_ports.comports()]:
        try:
            with serial.Serial(device, 115200, timeout=0.2) as probe:
                probe.reset_input_buffer()
                probe.write(b"\rdriver_status\r")
                time.sleep(0.6)
                data = probe.read(4000).decode("utf-8", "ignore")
            if "Flight driver devices" in data:
                print(f"console port: {device}")
                return device
        except Exception:
            continue
    return None

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="auto", help="COM port or auto")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--duration", type=float, default=60.0)
    parser.add_argument("--interval", type=float, default=5.0)
    parser.add_argument("--out", default="build/validation/hil_driver_bench")
    parser.add_argument("--require-gnss-frames", action="store_true",
                        help="fail when the GNSS parser produces no valid frame during the run")
    args = parser.parse_args()
    args.port = resolve_console(args.port)
    if not args.port:
        print("BLOCKED: no flight console found (wire the probe VCP to UART1 or use "
              "tests/drivers/hil_swd_status.py)", file=sys.stderr)
        return 2
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    intervals = []
    failures = []
    with serial.Serial(args.port, args.baud, timeout=0.05) as port:
        port.reset_input_buffer()
        prev = sample(port, out_dir, 0)
        start = prev["host_monotonic_s"]
        while prev["host_monotonic_s"] - start < args.duration:
            time.sleep(args.interval)
            cur = sample(port, out_dir, len(intervals) + 1)
            dt = cur["host_monotonic_s"] - prev["host_monotonic_s"]
            values, reset = delta(prev, cur, COUNTER_KEYS)
            record = {"dt_s": dt, "reset": reset, "counters": values,
                      "values": {k: cur[k] for k in ("baro_pa", "altitude_cm", "mag_nt")
                                 if k in cur}}
            if not reset and dt > 0:
                record["rates"] = {
                    "imu_hz": values.get("imu_received", 0) / dt,
                    "mag_hz": values.get("mag_samples", 0) / dt,
                    "baro_hz": values.get("baro_samples", 0) / dt,
                    "uart4_bytes_per_s": values.get("uart4_rx", 0) / dt,
                    "gnss_malformed_per_s": values.get("gnss_malformed", 0) / dt,
                }
                baro = values.get("baro_samples", 0)
                record["ratios"] = {
                    "baro_drdy_ratio": (values.get("baro_drdy", 0) / baro) if baro else 0.0,
                    "baro_untrusted_ratio": (values.get("m2_untrusted", 0) / baro) if baro else 0.0,
                    "baro_submitted_ratio": (values.get("m2_baro_submitted", 0) / baro) if baro else 0.0,
                }
                for name in ("imu_dropped", "imu_errors", "imu_checksum", "imu_ring_drop",
                             "mag_errors", "baro_errors", "uart4_lost", "uart4_err",
                             "gnss_overflow", "gnss_stream_gaps"):
                    if values.get(name, 0) != 0:
                        failures.append(f"interval {len(intervals)}: {name} +{values[name]}")
                if not (940.0 <= record["rates"]["imu_hz"] <= 1060.0):
                    failures.append(f"interval {len(intervals)}: IMU rate {record['rates']['imu_hz']:.1f} Hz")
                for name, rate in (("mag", record["rates"]["mag_hz"]), ("baro", record["rates"]["baro_hz"])):
                    if not (85.0 <= rate <= 115.0):
                        failures.append(f"interval {len(intervals)}: {name} rate {rate:.1f} Hz")
                if record["ratios"]["baro_drdy_ratio"] < 0.85:
                    failures.append(f"interval {len(intervals)}: baro DRDY ratio "
                                    f"{record['ratios']['baro_drdy_ratio']:.3f}")
                if record["ratios"]["baro_submitted_ratio"] < 0.80:
                    failures.append(f"interval {len(intervals)}: baro submitted ratio "
                                    f"{record['ratios']['baro_submitted_ratio']:.3f}")
            intervals.append(record)
            prev = cur
        summary = {"port": args.port, "duration_s": prev["host_monotonic_s"] - start,
                   "intervals": intervals, "failures": failures,
                   "first": {k: v for k, v in prev.items() if k != "host_monotonic_s"}}
        total_frames = sum(i["counters"].get("gnss_frames", 0) for i in intervals if not i["reset"])
        summary["gnss_frames_total"] = total_frames
        if args.require_gnss_frames and total_frames == 0:
            failures.append("no valid GNSS native frame during the run")
        (out_dir / "bench-summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")

    for index, record in enumerate(intervals):
        if record["reset"]:
            print(f"[{index:02d}] RESET detected, interval skipped")
            continue
        print(f"[{index:02d}] imu={record['rates']['imu_hz']:7.2f}Hz "
              f"mag={record['rates']['mag_hz']:6.2f}Hz baro={record['rates']['baro_hz']:6.2f}Hz "
              f"uart4={record['rates']['uart4_bytes_per_s']:7.1f}B/s "
              f"drdy={record['ratios']['baro_drdy_ratio']:.3f} "
              f"untrusted={record['ratios']['baro_untrusted_ratio']:.3f} "
              f"submitted={record['ratios']['baro_submitted_ratio']:.3f} "
              f"gnss_malformed={record['rates']['gnss_malformed_per_s']:.1f}/s")
    print(f"total GNSS native frames: {total_frames}")
    if failures:
        print("FAIL:")
        for failure in failures:
            print(" -", failure)
        return 1
    print("PASS: four-driver bench checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
