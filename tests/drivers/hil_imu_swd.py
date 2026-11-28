"""SWD-based ADIS16505 plausibility validation (no runtime interference).

The M2 acquisition task consumes the driver's 4-slot sample ring, so a console
command cannot reliably peek at fresh IMU samples. This script instead reads the
ring straight out of AXI SRAM with OpenOCD/CMSIS-DAP and decodes it exactly like
``adis16505_decode_payload`` does.

Checks on a static board:
  |accel| ~ 9.8 m/s^2        (gravity, board at rest)
  |gyro|  near zero
  temperature plausible, sample sequence advancing
  capture timestamps spaced by 1000 us +/- a small jitter

Usage:
  python tests/drivers/hil_imu_swd.py --elf build/validation/.../Flight-bench.elf

Requires OpenOCD (STM32CubeCLT) and the GNU Arm nm/objdump. Not part of CI.
"""
import argparse
import json
import math
import re
import statistics
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

GYRO_LSB_PER_DPS = 2621440.0
ACCEL_LSB_PER_MPS2 = 26756268.0
TEMP_LSB_PER_C = 0.1
RING_SLOTS = 4
SAMPLE_BYTES = 72  # 4x u64 ticks + u32 seq + u16 len + 2x u8 + data[32]


def run(command):
    return subprocess.run(command, text=True, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, check=True).stdout


def find_symbol(elf, name, tool_dir):
    nm = Path(tool_dir) / "arm-none-eabi-nm.exe"
    output = run([str(nm), "-n", str(elf)])
    for line in output.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] == name:
            return int(parts[0], 16)
    raise SystemExit(f"symbol {name} not found in {elf}")


def decode_sample(blob):
    capture_tick, dma_start, dma_complete, eot, sequence, length, flags, reserved = \
        struct.unpack_from("<QQQQIHBB", blob, 0)
    data = blob[40:72]
    if length != 32 or (flags & 0x01) == 0:
        return None
    words = list(struct.unpack_from(">16H", data, 0))
    checksum = ((data[30] << 8) | data[31])
    if sum(data[:30]) & 0xFFFF != checksum:
        return None

    def signed32(low, high):
        value = (high << 16) | low
        return value - 0x100000000 if value & 0x80000000 else value

    # ADIS1650x burst sends each 32-bit sample as (low half, high half).
    gyro = [signed32(words[i], words[i + 1]) for i in (1, 3, 5)]
    accel = [signed32(words[i], words[i + 1]) for i in (7, 9, 11)]
    temp_raw = words[13] - 0x10000 if words[13] & 0x8000 else words[13]
    return {
        "capture_tick": capture_tick,
        "sequence": sequence,
        "gyro": [g / GYRO_LSB_PER_DPS for g in gyro],
        "accel": [a / ACCEL_LSB_PER_MPS2 for a in accel],
        "temp": temp_raw * TEMP_LSB_PER_C,
        "diagnostic_clear": words[0] == 0,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--elf", required=True)
    parser.add_argument("--samples", type=int, default=40)
    parser.add_argument("--interval-ms", type=int, default=25)
    parser.add_argument("--tick-hz", type=float, default=10000000.0,
                        help="TIM2 tick rate (10 MHz at 500 MHz bench, 11 MHz at 550 MHz product)")
    parser.add_argument("--out", default="build/validation/hil_imu_swd")
    parser.add_argument("--openocd", default="openocd")
    parser.add_argument("--scripts", default="D:/STM32CubeCLT/OpenOCD/share/openocd/scripts")
    parser.add_argument("--probe", choices=("stlink", "cmsis-dap"), default="stlink",
                        help="debug probe: ST-Link V3 (dapdirect) or DAPLink/CMSIS-DAP")
    parser.add_argument("--speed-khz", type=int, default=600,
                        help="SWD clock; 600 kHz is stable with ST-Link V3 on this target (1000 kHz is marginal, 4000 fails)")
    parser.add_argument("--tool-dir", default="D:/STM32CubeCLT/GNU-tools-for-STM32/bin")
    args = parser.parse_args()
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    ring_address = find_symbol(args.elf, "g_ring", args.tool_dir)
    head_address = find_symbol(args.elf, "g_sample_head", args.tool_dir)
    tail_address = find_symbol(args.elf, "g_sample_tail", args.tool_dir)

    with tempfile.TemporaryDirectory() as work:
        work_dir = Path(work)
        cfg = work_dir / "imu_dump.cfg"
        lines = ["init"]
        for index in range(args.samples):
            lines.append(f"dump_image {{{work_dir.as_posix()}/ring-{index:03d}.bin}} "
                         f"0x{ring_address:08x} {RING_SLOTS * SAMPLE_BYTES}")
            lines.append(f"mdw 0x{head_address:08x} 1")
            lines.append(f"mdw 0x{tail_address:08x} 1")
            lines.append(f"sleep {args.interval_ms}")
        lines.append("shutdown")
        cfg.write_text("\n".join(lines) + "\n", encoding="utf-8")
        if args.probe == "stlink":
            probe_args = ["-f", "interface/stlink-dap.cfg",
                          "-c", "transport select dapdirect_swd"]
        else:
            probe_args = ["-f", "interface/cmsis-dap.cfg", "-c", "transport select swd"]
        command = [args.openocd, "-s", args.scripts] + probe_args + [
                   "-f", "target/stm32h7x.cfg", "-c", f"adapter speed {args.speed_khz}",
                   "-c", "gdb port disabled", "-c", "tcl port disabled",
                   "-c", "telnet port disabled", "-f", str(cfg)]
        output = run(command)

        heads = [int(v, 16) for v in re.findall(rf"0x{head_address:08x}: ([0-9a-f]+)", output)]
        tails = [int(v, 16) for v in re.findall(rf"0x{tail_address:08x}: ([0-9a-f]+)", output)]
        snapshots = []
        for index in range(args.samples):
            blob = (work_dir / f"ring-{index:03d}.bin").read_bytes()
            if len(blob) != RING_SLOTS * SAMPLE_BYTES:
                continue
            decoded = [decode_sample(blob[slot * SAMPLE_BYTES:(slot + 1) * SAMPLE_BYTES])
                       for slot in range(RING_SLOTS)]
            decoded = sorted((row for row in decoded if row), key=lambda row: row["sequence"])
            if decoded:
                snapshots.append(decoded)
        samples = [row for snapshot in snapshots for row in snapshot]

    # DRDY spacing: consecutive samples in one snapshot are 1 ms apart at 1 kHz.
    # A ring snapshot can miss one slot (producer overwrite / checksum during the
    # dump); a single 2x interval is a snapshot artefact, not a driver drop, and is
    # counted separately instead of being reported as capture jitter.
    period_ticks = args.tick_hz / 1000.0
    consecutive = []
    skipped_pairs = 0
    unexpected_pairs = 0
    for snapshot in snapshots:
        for first, second in zip(snapshot, snapshot[1:]):
            delta = second["capture_tick"] - first["capture_tick"]
            ratio = delta / period_ticks
            multiple = round(ratio)
            if multiple >= 1 and abs(ratio - multiple) <= 0.1:
                # Adjacent DRDY edges, or a ring snapshot that missed k-1 slots
                # (slower SWD makes one dump span several 1 ms samples).
                if multiple == 1:
                    consecutive.append(delta)
                else:
                    skipped_pairs += int(multiple) - 1
            elif 0 < delta < 100000:
                unexpected_pairs += 1

    result = {"samples": len(samples), "ring_addresses": {
        "g_ring": f"0x{ring_address:08x}", "g_sample_head": f"0x{head_address:08x}",
        "g_sample_tail": f"0x{tail_address:08x}"}, "failures": []}
    failures = result["failures"]
    if len(samples) < args.samples // 2:
        failures.append(f"only {len(samples)} decodable samples")
    if samples:
        accel_norm = [math.sqrt(sum(a * a for a in row["accel"])) for row in samples]
        gyro_norm = [math.sqrt(sum(g * g for g in row["gyro"])) for row in samples]
        stats = {
            "accel_norm_mean": statistics.fmean(accel_norm),
            "accel_norm_stdev": statistics.pstdev(accel_norm) if len(accel_norm) > 1 else 0.0,
            "accel_axis_stdev": [statistics.pstdev([row["accel"][i] for row in samples])
                                 for i in range(3)],
            "gyro_norm_mean": statistics.fmean(gyro_norm),
            "gyro_axis_stdev": [statistics.pstdev([row["gyro"][i] for row in samples])
                                for i in range(3)],
            "temp_mean": statistics.fmean(row["temp"] for row in samples),
            "sequence_min": min(row["sequence"] for row in samples),
            "sequence_max": max(row["sequence"] for row in samples),
            "diagnostic_clear_ratio": sum(1 for row in samples if row["diagnostic_clear"]) / len(samples),
            "drdy_period_us_mean": (statistics.fmean(consecutive) / (args.tick_hz / 1.0e6)) if consecutive else 0.0,
            "drdy_period_us_min": (min(consecutive) / (args.tick_hz / 1.0e6)) if consecutive else 0.0,
            "drdy_period_us_max": (max(consecutive) / (args.tick_hz / 1.0e6)) if consecutive else 0.0,
            "drdy_jitter_us_max": (max(abs(d - args.tick_hz / 1000.0) for d in consecutive) /
                                   (args.tick_hz / 1.0e6)) if consecutive else 0.0,
            "tick_hz": args.tick_hz,
            "drdy_pairs": len(consecutive),
            "drdy_skipped_pairs": skipped_pairs,
            "drdy_unexpected_pairs": unexpected_pairs,
        }
        result["imu_stats"] = stats
        if not (9.55 <= stats["accel_norm_mean"] <= 10.05):
            failures.append(f"|accel| mean {stats['accel_norm_mean']:.4f} m/s^2 outside 9.55..10.05")
        if stats["accel_norm_stdev"] > 0.2:
            failures.append(f"|accel| stdev {stats['accel_norm_stdev']:.4f} > 0.2")
        if max(stats["accel_axis_stdev"]) > 0.2:
            failures.append(f"per-axis accel stdev {max(stats['accel_axis_stdev']):.4f} > 0.2")
        if stats["gyro_norm_mean"] > 2.0:
            failures.append(f"|gyro| mean {stats['gyro_norm_mean']:.4f} dps > 2.0")
        if max(stats["gyro_axis_stdev"]) > 0.5:
            failures.append(f"per-axis gyro stdev {max(stats['gyro_axis_stdev']):.4f} dps > 0.5")
        if not (10.0 <= stats["temp_mean"] <= 45.0):
            failures.append(f"temperature {stats['temp_mean']:.2f} C implausible")
        if stats["sequence_min"] == stats["sequence_max"]:
            failures.append("sample sequence did not advance")
        if stats["diagnostic_clear_ratio"] < 0.99:
            failures.append(f"DIAG_STAT not clear in {1 - stats['diagnostic_clear_ratio']:.1%} of samples")
        if stats["drdy_pairs"] < 6:
            failures.append(f"not enough consecutive DRDY pairs ({stats['drdy_pairs']})")
        if not (900.0 <= stats["drdy_period_us_mean"] <= 1100.0):
            failures.append(f"DRDY period mean {stats['drdy_period_us_mean']:.1f} us outside 900..1100")
        if stats["drdy_jitter_us_max"] > 50.0:
            failures.append(f"DRDY jitter {stats['drdy_jitter_us_max']:.1f} us > 50 us")
        if stats["drdy_unexpected_pairs"] > 0:
            failures.append(f"{stats['drdy_unexpected_pairs']} unexpected DRDY interval(s)")

    (out_dir / "imu-swd.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2))
    if failures:
        print("FAIL:")
        for failure in failures:
            print(" -", failure)
        return 1
    print("PASS: ADIS16505 static plausibility checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
