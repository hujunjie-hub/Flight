"""Static-board sensor plausibility validation for the H723 bench.

The counter-based bench (hil_driver_bench.py) proves the drivers keep up; this
script proves the decoded physics are plausible. It samples ``driver_sample``
on the flight console and checks a static board:

  IMU   |accel| ~ 9.8 m/s^2, near-zero angular rate, stable per-axis values
  BARO  indoor pressure in 90..106 kPa with small scatter, plausible temperature
  MAG   field magnitude a few tens of uT with small scatter

The IMU tick deltas are also reduced modulo the 1 ms sample period to confirm
the DRDY capture timestamps have hardware resolution (10 MHz TIM2).

Usage (needs pyserial):
  python tests/drivers/hil_sensor_validation.py --samples 60 --out build/validation/....

Requires a static board and a BENCH_INHIBIT bench image. Not part of CI.
"""
import argparse
import json
import math
import re
import statistics
import sys
import time
from pathlib import Path

try:
    import serial
except ImportError:  # pragma: no cover - environment guard
    print("pyserial is required (pip install pyserial)", file=sys.stderr)
    raise SystemExit(2)


def command(port, text, wait_s=1.0):
    port.write(("\r" + text + "\r").encode())
    end = time.monotonic() + wait_s
    raw = bytearray()
    while time.monotonic() < end:
        raw.extend(port.read(port.in_waiting or 1))
    return raw.decode("utf-8", "backslashreplace")


def parse_samples(text):
    """Parse the fixed-point console format (rt_kprintf has no float support)."""
    imu, baro, mag = [], [], []
    for match in re.finditer(
            r"imu tick=(\d+) gyro_mdps=(-?\d+),(-?\d+),(-?\d+) "
            r"accel_mmps2=(-?\d+),(-?\d+),(-?\d+) temp_cc=(-?\d+)", text):
        imu.append({"tick": int(match.group(1)),
                    "gyro": [int(match.group(i)) / 1000.0 for i in (2, 3, 4)],
                    "accel": [int(match.group(i)) / 1000.0 for i in (5, 6, 7)],
                    "temp": int(match.group(8)) / 100.0})
    for match in re.finditer(r"baro tick=\d+ pressure_pa=(-?\d+) temp_cc=(-?\d+) drdy=(\d)", text):
        baro.append({"pressure_pa": float(match.group(1)),
                     "temp": int(match.group(2)) / 100.0,
                     "drdy": int(match.group(3))})
    for match in re.finditer(r"mag ut_cu=(-?\d+),(-?\d+),(-?\d+) temp_cc=(-?\d+)", text):
        mag.append({"ut": [int(match.group(i)) / 100.0 for i in (1, 2, 3)],
                    "temp": int(match.group(4)) / 100.0})
    return imu, baro, mag


def mean_of(rows, key):
    return statistics.fmean(row[key] for row in rows)


def stdev_of(rows, key):
    values = [row[key] for row in rows]
    return statistics.pstdev(values) if len(values) > 1 else 0.0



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
    parser.add_argument("--samples", type=int, default=40)
    parser.add_argument("--out", default="build/validation/hil_sensor_validation")
    args = parser.parse_args()
    args.port = resolve_console(args.port)
    if not args.port:
        print("BLOCKED: no flight console found (wire the probe VCP to UART1 or use "
              "tests/drivers/hil_swd_status.py)", file=sys.stderr)
        return 2
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)
    failures = []

    with serial.Serial(args.port, args.baud, timeout=0.05) as port:
        port.reset_input_buffer()
        status_before = command(port, "driver_status")
        raw = command(port, f"driver_sample {args.samples}",
                      wait_s=1.5 + 0.06 * args.samples)
        status_after = command(port, "driver_status")
    (out_dir / "driver-sample.raw.log").write_text(raw, encoding="utf-8")
    (out_dir / "driver-status-before.log").write_text(status_before, encoding="utf-8")
    (out_dir / "driver-status-after.log").write_text(status_after, encoding="utf-8")

    imu, baro, mag = parse_samples(raw)
    result = {"samples_requested": args.samples, "imu": len(imu), "baro": len(baro),
              "mag": len(mag), "failures": failures}
    # The IMU sample ring is consumed by the M2 task, so a console peek is not a
    # reliable source for IMU values; ADIS16505 physics is validated by
    # hil_imu_swd.py straight from the acquisition ring. Only baro/mag are
    # required here, IMU console samples are reported when available.
    minimum = max(10, args.samples // 4)
    if len(baro) < minimum or len(mag) < minimum:
        failures.append(f"too few decoded samples: baro={len(baro)} mag={len(mag)}")

    if imu:
        accel_norm = [math.sqrt(sum(a * a for a in row["accel"])) for row in imu]
        gyro_norm = [math.sqrt(sum(g * g for g in row["gyro"])) for row in imu]
        deltas = [(b["tick"] - a["tick"]) for a, b in zip(imu, imu[1:]) if b["tick"] > a["tick"]]
        residuals = [d % 10000 for d in deltas]  # 10 MHz TIM2 -> 1 ms at 1 kHz
        stats = {
            "accel_norm_mean": statistics.fmean(accel_norm),
            "accel_norm_stdev": statistics.pstdev(accel_norm) if len(accel_norm) > 1 else 0.0,
            "accel_axis_stdev": [stdev_of(imu, None) if False else
                                 statistics.pstdev([row["accel"][axis] for row in imu])
                                 for axis in range(3)],
            "gyro_norm_mean": statistics.fmean(gyro_norm),
            "gyro_axis_stdev": [statistics.pstdev([row["gyro"][axis] for row in imu])
                                for axis in range(3)],
            "temp_mean": mean_of(imu, "temp"),
            "tick_delta_min": min(deltas) if deltas else 0,
            "tick_delta_max": max(deltas) if deltas else 0,
            "tick_1ms_residual_max": max(residuals) if residuals else 0,
        }
        result["imu_stats"] = stats
        if not (9.55 <= stats["accel_norm_mean"] <= 10.05):
            failures.append(f"IMU |accel| mean {stats['accel_norm_mean']:.3f} m/s^2 outside 9.55..10.05")
        if stats["accel_norm_stdev"] > 0.15:
            failures.append(f"IMU |accel| stdev {stats['accel_norm_stdev']:.4f} > 0.15")
        if max(stats["accel_axis_stdev"]) > 0.15:
            failures.append(f"IMU per-axis accel stdev {max(stats['accel_axis_stdev']):.4f} > 0.15")
        if stats["gyro_norm_mean"] > 1.5:
            failures.append(f"IMU |gyro| mean {stats['gyro_norm_mean']:.3f} dps > 1.5 (static board)")
        if max(stats["gyro_axis_stdev"]) > 0.5:
            failures.append(f"IMU per-axis gyro stdev {max(stats['gyro_axis_stdev']):.4f} dps > 0.5")
        if not (10.0 <= stats["temp_mean"] <= 45.0):
            failures.append(f"IMU temperature {stats['temp_mean']:.2f} C implausible")
        if stats["tick_1ms_residual_max"] > 2000:
            failures.append(f"IMU tick residual {stats['tick_1ms_residual_max']} > 2000 ticks")

    if baro:
        stats = {
            "pressure_mean_pa": mean_of(baro, "pressure_pa"),
            "pressure_stdev_pa": stdev_of(baro, "pressure_pa"),
            "temp_mean": mean_of(baro, "temp"),
            "drdy_ratio": sum(row["drdy"] for row in baro) / len(baro),
        }
        result["baro_stats"] = stats
        if not (90000.0 <= stats["pressure_mean_pa"] <= 106000.0):
            failures.append(f"baro pressure {stats['pressure_mean_pa']:.1f} Pa outside 90..106 kPa")
        if stats["pressure_stdev_pa"] > 100.0:
            failures.append(f"baro pressure stdev {stats['pressure_stdev_pa']:.2f} Pa > 100")
        if not (10.0 <= stats["temp_mean"] <= 45.0):
            failures.append(f"baro temperature {stats['temp_mean']:.2f} C implausible")

    if mag:
        norms = [math.sqrt(sum(c * c for c in row["ut"])) for row in mag]
        stats = {
            "field_norm_mean_ut": statistics.fmean(norms),
            "field_norm_stdev_ut": statistics.pstdev(norms) if len(norms) > 1 else 0.0,
            "axis_stdev_ut": [statistics.pstdev([row["ut"][axis] for row in mag])
                              for axis in range(3)],
            "temp_mean": mean_of(mag, "temp"),
        }
        result["mag_stats"] = stats
        if not (15.0 <= stats["field_norm_mean_ut"] <= 80.0):
            failures.append(f"mag |B| {stats['field_norm_mean_ut']:.1f} uT outside 15..80")
        if stats["field_norm_stdev_ut"] > 5.0:
            failures.append(f"mag |B| stdev {stats['field_norm_stdev_ut']:.2f} uT > 5")
        if max(stats["axis_stdev_ut"]) > 5.0:
            failures.append(f"mag per-axis stdev {max(stats['axis_stdev_ut']):.2f} uT > 5")

    (out_dir / "sensor-validation.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2))
    if failures:
        print("FAIL:")
        for failure in failures:
            print(" -", failure)
        return 1
    print("PASS: static sensor plausibility checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
