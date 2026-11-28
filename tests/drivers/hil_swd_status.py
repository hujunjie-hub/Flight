"""Console-free four-driver status over SWD (ST-Link V3 or DAPLink).

When the debug console UART is not wired to the probe's virtual COM port (e.g.
only SWD is connected), the diagnostic counters can still be read straight out
of AXI SRAM. Symbols come from the matching ELF, so the addresses always follow
the flashed image.

Checks / outputs:
  FLASH->OPTSR2_CUR        CPUFREQ_BOOST option bit
  SystemCoreClock          550 MHz / 500 MHz confirmation
  IMU / baro / mag stats   counters + driver-level error fields
  M2 slow-sensor snapshot  baro/mag counts, untrusted, submitted, values
  GNSS parser counters     valid/no-solution/malformed/overflow
  rates                    computed from two samples separated by --interval-ms

Usage:
  python tests/drivers/hil_swd_status.py --elf .../Flight-product-550MHz.elf
  python tests/drivers/hil_swd_status.py --elf ... --probe cmsis-dap --speed-khz 1000

Requires OpenOCD; this is target-board HIL evidence, not a Host test.
"""
import argparse
import json
import re
import struct
import subprocess
import sys
import tempfile
import time
from pathlib import Path

OPTSR2_CUR = 0x52002070
CPUFREQ_BOOST = 0x4
GNSS_PARSER_COUNTER_OFFSET = 0x304  # 4 counters after line[768]; +4 = no_solution


def run(command):
    return subprocess.run(command, text=True, stdout=subprocess.PIPE,
                          stderr=subprocess.STDOUT, check=True).stdout


def symbols_with_size(elf, tool_dir):
    nm = Path(tool_dir) / "arm-none-eabi-nm.exe"
    table = {}
    for line in run([str(nm), "-S", "-n", str(elf)]).splitlines():
        parts = line.split()
        if len(parts) == 4:
            table.setdefault(parts[3], []).append((int(parts[0], 16), int(parts[1], 16)))
    return table


def symbol(table, name, size=None):
    entries = table.get(name, [])
    if not entries:
        raise SystemExit(f"symbol {name} not found")
    if size is None:
        return entries[0][0]
    for address, entry_size in entries:
        if entry_size == size:
            return address
    raise SystemExit(f"symbol {name} with size 0x{size:x} not found (have {entries})")


def probe_args(args):
    if args.probe == "stlink":
        return ["-f", "interface/stlink-dap.cfg", "-c", "transport select dapdirect_swd"]
    return ["-f", "interface/cmsis-dap.cfg", "-c", "transport select swd"]


def read_words(args, requests):
    """Read (address, word_count) pairs through one OpenOCD session."""
    command = [args.openocd, "-s", args.scripts] + probe_args(args) + [
        "-f", "target/stm32h7x.cfg", "-c", f"adapter speed {args.speed_khz}",
        "-c", "gdb port disabled", "-c", "tcl port disabled",
        "-c", "telnet port disabled", "-c", "init"]
    for address, words in requests:
        command += ["-c", f"mdw 0x{address:08x} {words}"]
    command += ["-c", "shutdown"]
    output = run(command)
    # OpenOCD prints eight words per line and continues on following lines; collect
    # the continuation groups before slicing the requested word count.
    groups = [(int(a, 16), [int(v, 16) for v in w.split()])
              for a, w in re.findall(r"^0x([0-9a-f]{8}): ([0-9a-f ]+)$", output, re.M)]
    result = {}
    for address, words in requests:
        for index, (start, values) in enumerate(groups):
            if start != address:
                continue
            collected = list(values)
            cursor = index + 1
            while len(collected) < words and cursor < len(groups):
                collected.extend(groups[cursor][1])
                cursor += 1
            if len(collected) < words:
                raise SystemExit(f"SWD read short at 0x{address:08x}: {len(collected)}/{words}")
            result[address] = collected[:words]
            break
        else:
            raise SystemExit(f"SWD read failed at 0x{address:08x} ({words} words)\n{output[-800:]}")
    return result


def as_float(word):
    return struct.unpack("<f", struct.pack("<I", word & 0xFFFFFFFF))[0]


def sample(args, table):
    addresses = {
        "optsr2": OPTSR2_CUR,
        "clock": symbol(table, "SystemCoreClock"),
        "imu": symbol(table, "g_stats", 0x14),
        "baro": symbol(table, "g_baro_stats", 0x10),
        "mag": symbol(table, "g_mag_stats", 0x8),
        "slow": symbol(table, "slow", 0x2C),
        "gnss": symbol(table, "gnss_parser"),
    }
    requests = [
        (addresses["optsr2"], 1), (addresses["clock"], 1), (addresses["imu"], 5),
        (addresses["baro"], 4), (addresses["mag"], 2), (addresses["slow"], 11),
        (addresses["gnss"], 1),
    ]
    words = read_words(args, requests)
    snapshot = {"host_monotonic_s": time.monotonic()}
    snapshot["optsr2_cur"] = words[addresses["optsr2"]][0]
    snapshot["cpu_freq_boost"] = bool(snapshot["optsr2_cur"] & CPUFREQ_BOOST)
    snapshot["system_core_clock"] = words[addresses["clock"]][0]
    imu = words[addresses["imu"]]
    snapshot["imu"] = {"received": imu[0], "dropped": imu[1], "errors": imu[2],
                       "checksum_errors": imu[3], "raw_dropped": imu[4]}
    baro = words[addresses["baro"]]
    snapshot["baro"] = {"samples": baro[0], "errors": baro[1],
                        "drdy_captures": baro[2], "drdy_missed": baro[3]}
    mag = words[addresses["mag"]]
    snapshot["mag"] = {"samples": mag[0], "errors": mag[1]}
    slow = words[addresses["slow"]]
    snapshot["m2"] = {
        "baro": slow[0], "mag": slow[1],
        "rejected": slow[2] + slow[3], "untrusted_time": slow[4],
        "baro_submitted": slow[5],
        "pressure_pa": as_float(slow[6]), "altitude_m": as_float(slow[7]),
        "mag_ut": [as_float(slow[8 + i]) for i in range(3)],
    }
    gnss = words[addresses["gnss"]]
    # counters start GNSS_PARSER_COUNTER_OFFSET bytes into gnss_parser
    counter_address = addresses["gnss"] + GNSS_PARSER_COUNTER_OFFSET
    counters = read_words(args, [(counter_address, 8)])[counter_address]
    snapshot["gnss"] = {"valid": counters[0], "crc": counters[1], "malformed": counters[2],
                        "overflows": counters[3], "no_solution": counters[4]}
    return snapshot


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--elf", required=True)
    parser.add_argument("--openocd", default="openocd")
    parser.add_argument("--scripts", default="D:/STM32CubeCLT/OpenOCD/share/openocd/scripts")
    parser.add_argument("--tool-dir", default="D:/STM32CubeCLT/GNU-tools-for-STM32/bin")
    parser.add_argument("--probe", choices=("stlink", "cmsis-dap"), default="stlink")
    parser.add_argument("--speed-khz", type=int, default=600,
                        help="SWD clock; 600 kHz is stable with ST-Link V3 on this target (1000 kHz is marginal)")
    parser.add_argument("--interval-ms", type=int, default=2000)
    parser.add_argument("--out", default="build/validation/hil_swd_status")
    args = parser.parse_args()
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    table = symbols_with_size(args.elf, args.tool_dir)
    first = sample(args, table)
    time.sleep(args.interval_ms / 1000.0)
    second = sample(args, table)
    dt = max(second["host_monotonic_s"] - first["host_monotonic_s"], 1e-6)

    def delta(key_path):
        a = first
        b = second
        for key in key_path.split("."):
            a = a[key]
            b = b[key]
        return b - a

    result = {
        "probe": args.probe, "speed_khz": args.speed_khz, "interval_s": dt,
        "optsr2_cur": second["optsr2_cur"],
        "cpu_freq_boost": second["cpu_freq_boost"],
        "system_core_clock": second["system_core_clock"],
        "clock_ok": second["system_core_clock"] in (550000000, 500000000),
        "first": first, "second": second,
        "rates_hz": {
            "imu": delta("imu.received") / dt,
            "mag": delta("mag.samples") / dt,
            "baro": delta("baro.samples") / dt,
        },
        "deltas": {
            "imu_dropped": delta("imu.dropped"), "imu_errors": delta("imu.errors"),
            "imu_checksum": delta("imu.checksum_errors"), "imu_raw_dropped": delta("imu.raw_dropped"),
            "mag_errors": delta("mag.errors"), "baro_errors": delta("baro.errors"),
            "baro_untrusted": delta("m2.untrusted_time"),
            "baro_submitted": delta("m2.baro_submitted"),
            "gnss_malformed": delta("gnss.malformed"), "gnss_valid": delta("gnss.valid"),
        },
    }
    failures = result.setdefault("failures", [])
    if not result["cpu_freq_boost"]:
        failures.append("CPUFREQ_BOOST option bit is not set")
    if not result["clock_ok"]:
        failures.append(f"SystemCoreClock {result['system_core_clock']} not 500/550 MHz")
    if not (940.0 <= result["rates_hz"]["imu"] <= 1060.0):
        failures.append(f"IMU rate {result['rates_hz']['imu']:.1f} Hz")
    for name, rate in (("mag", result["rates_hz"]["mag"]), ("baro", result["rates_hz"]["baro"])):
        if not (85.0 <= rate <= 115.0):
            failures.append(f"{name} rate {rate:.1f} Hz")
    for key in ("imu_dropped", "imu_errors", "imu_raw_dropped", "mag_errors", "baro_errors",
                "gnss_malformed"):
        if result["deltas"][key] != 0:
            failures.append(f"{key} +{result['deltas'][key]} in interval")
    baro_delta = delta("baro.samples")
    if baro_delta > 0 and result["deltas"]["baro_submitted"] < 0.8 * baro_delta:
        failures.append(f"baro submitted delta {result['deltas']['baro_submitted']} < 80% of {baro_delta}")

    (out_dir / "swd-status.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2))
    if failures:
        print("FAIL:")
        for failure in failures:
            print(" -", failure)
        return 1
    print("PASS: SWD four-driver status checks passed")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
