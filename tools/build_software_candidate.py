#!/usr/bin/env python3
"""Build and package a Flight software candidate from a clean Git revision."""

import argparse
import hashlib
import importlib.metadata
import json
import os
import re
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import zipfile

ROOT = Path(__file__).resolve().parents[1]

PRODUCT_FILES = ("Flight.bin", "Flight.elf", "Flight.map")
PROFILE_FLAGS = {
    "native": (),
    "gcs-signing": ("FLIGHT_GCS_SIGNING",),
    "gcs-signing-m5": ("FLIGHT_GCS_SIGNING", "FLIGHT_M5_ADVANCED_PLANNER", "FLIGHT_M5_ONBOARD_OBSERVATIONS"),
}
BUILD_TESTS = (
    ("build-options", ("{python}", "-m", "unittest", "discover", "-s", "tests/build")),
    ("public-abi", ("{python}", "tests/abi/abi_report.py")),
    ("wire-layout", ("{python}", "tools/generate_fcu_mavlink_layout.py", "--check")),
    ("runtime", ("bash", "tests/runtime/run_task_manager_tests.sh")),
    ("control", ("bash", "tests/control/run_host_tests.sh")),
    ("sensors", ("bash", "tests/sensors/run_host_tests.sh")),
    ("actuation", ("bash", "tests/actuation/run_host_tests.sh")),
)


def run(args, cwd, environment=None, log=None):
    if log is None:
        return subprocess.check_output(args, cwd=cwd, env=environment, text=True).strip()
    with log.open("wb") as output:
        result = subprocess.run(args, cwd=cwd, env=environment, stdout=output, stderr=subprocess.STDOUT)
    if result.returncode:
        tail = "\n".join(log.read_text(encoding="utf-8", errors="replace").splitlines()[-30:])
        raise RuntimeError(f"{log.stem} failed ({result.returncode})\n{tail}")


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def write_json(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def prepare_dependencies(source, cache, package_lock, environment, evidence):
    if cache is not None:
        for package in package_lock["packages"]:
            relative = package["source_path"]
            checkout = source / relative
            cached = cache / relative
            if not (cached / ".git").exists():
                raise RuntimeError(f"Missing locked dependency checkout in cache: {cached}")
            checkout.mkdir(parents=True)
            run(["git", "init", "-q"], checkout, environment)
            run(["git", "remote", "add", "origin", package["repository"]], checkout, environment)
            run(["git", "fetch", "-q", "--depth", "1", str(cached), package["commit"]],
                checkout, environment)
            run(["git", "checkout", "-q", "--detach", package["commit"]], checkout, environment)
    run([sys.executable, "tools/bootstrap_rtt_packages.py"], source, environment, evidence)


def component(name, version, path, license_id=None, source_url=None):
    record = {
        "type": "library",
        "name": name,
        "version": version,
        "properties": [{"name": "flight:source-path", "value": path}],
    }
    if license_id:
        record["licenses"] = [{"license": {"id": license_id}}]
    if source_url:
        record["externalReferences"] = [{"type": "vcs", "url": source_url}]
    return record


def build_inventory(source, revision, package_lock, output, compiler_version, profile):
    navigation = json.loads((source / "middleware/model/ins/kf_gins/UPSTREAM_LOCK.json").read_text(encoding="utf-8"))
    stm32_licenses = {"CMSIS-Core": "Apache-2.0", "stm32h7_cmsis_driver": "Apache-2.0",
                      "stm32h7_hal_driver": "BSD-3-Clause"}
    entries = [component(pkg["package_name"], pkg["commit"], pkg["source_path"],
                         stm32_licenses.get(pkg["package_name"]), pkg["repository"])
               for pkg in package_lock["packages"]]
    entries += [
        component("RT-Thread kernel", package_lock["rt_thread_version"], "rt-thread", "Apache-2.0",
                  "https://github.com/RT-Thread/rt-thread"),
        component("KF-GINS derivative", navigation["commit"], "middleware/model/ins/kf_gins",
                  navigation["license"]["spdx"], navigation["repository"]),
        component("Bosch BMP585 SensorAPI derivative", revision, "sensor_device/barometer", "BSD-3-Clause"),
        component("Bosch BMM350 SensorAPI derivative", revision, "sensor_device/mag", "BSD-3-Clause"),
        component("FatFs", "R0.16", "rt-thread/components/dfs/dfs_v1/filesystems/elmfat"),
        component("GNU libgcc", compiler_version, "toolchain", source_url="https://gcc.gnu.org/git.html"),
        component("Newlib", "bundled with arm-none-eabi-gcc " + compiler_version, "toolchain",
                  source_url="https://sourceware.org/git/?p=newlib-cygwin.git"),
    ]
    if "FLIGHT_GCS_SIGNING" in PROFILE_FLAGS[profile]:
        entries.append(component("MAVLink SHA-256", "pymavlink-2.4.50", "middleware/protocol/mavlink/vendor",
                                 "BSD-3-Clause", "https://github.com/ArduPilot/pymavlink"))
    write_json(output / "sbom.cdx.json", {
        "bomFormat": "CycloneDX", "specVersion": "1.5", "version": 1,
        "metadata": {
            "component": {"type": "firmware", "name": "Flight H723", "version": revision},
            "properties": [{"name": "flight:inventory-review", "value": "See third-party-notices.zip and linked inputs"}],
        },
        "components": entries,
    })


def collect_notices(source, output, toolchain_notices):
    paths = {
        "Apache-2.0.txt": source / "packages/CMSIS-Core-latest/LICENSE.txt",
        "STM32-CMSIS.txt": source / "libraries/stm32h7_cmsis_driver-latest/LICENSE.md",
        "STM32-HAL.txt": source / "libraries/stm32h7_hal_driver-latest/LICENSE.md",
        "BMP585.txt": source / "sensor_device/barometer/LICENSE",
        "BMM350.txt": source / "sensor_device/mag/LICENSE",
        "GCC-Runtime-Exception.txt": source / "doc/release/licenses/GCC-COPYING.RUNTIME",
        "GCC-package-copyright.txt": toolchain_notices / "doc/gcc-arm-none-eabi/copyright",
        "Newlib-copyright.txt": toolchain_notices / "doc/libnewlib-arm-none-eabi/copyright",
        "GPL-3.txt": toolchain_notices / "common-licenses/GPL-3",
        "README.md": source / "doc/release/THIRD_PARTY_NOTICES.md",
    }
    missing = [name for name, path in paths.items() if not path.is_file()]
    if missing:
        raise RuntimeError("Missing distribution notices: " + ", ".join(missing))
    licenses = {
        "FatFs.txt": (source / "rt-thread/components/dfs/dfs_v1/filesystems/elmfat/ff.c")
            .read_text(encoding="utf-8").split("#include", 1)[0].strip(),
        "MAVLink-SHA-256.txt": (source / "middleware/protocol/mavlink/vendor/mavlink_sha256.h")
            .read_text(encoding="utf-8").split("#ifndef HAVE_MAVLINK_SHA256", 1)[0].strip(),
    }
    link_map = (source / "Flight.map").read_text(encoding="utf-8")
    licenses["linker-inputs.txt"] = "\n".join(re.findall(r"^LOAD (.+)$", link_map, re.MULTILINE))
    with zipfile.ZipFile(output / "third-party-notices.zip", "w", compression=zipfile.ZIP_DEFLATED) as bundle:
        for name, path in paths.items():
            bundle.write(path, name)
        for name, contents in licenses.items():
            bundle.writestr(name, contents + "\n")


def verify_native_config(source):
    config = (source / "rtconfig.h").read_text(encoding="utf-8")
    flags = set(re.findall(r"^\s*#\s*define[ \t]+([A-Z0-9_]+)", config, re.MULTILINE))
    required = {"SOC_STM32H723ZG", "BSP_USING_FLIGHT_DRIVERS", "FLIGHT_RUNTIME_ENABLE"}
    prohibited = {
        "FLIGHT_SIM_LINK", "FLIGHT_HOST_SIL", "FLIGHT_BENCH_CLOSED_LOOP",
        "FLIGHT_GCS_SIGNING", "FLIGHT_GCS_SIGNING_ENABLED",
        "FLIGHT_M5_ADVANCED_PLANNER", "FLIGHT_M5_ONBOARD_OBSERVATIONS",
        "FLIGHT_M5_HOST_PLANNER", "FLIGHT_M5_ONBOARD_SOURCE",
        "FLIGHT_RUNTIME_TARGET_VALIDATION", "FLIGHT_SKIP_ABI_LOCK",
    }
    conflicting = required - flags | prohibited & flags
    if conflicting:
        raise RuntimeError("Candidate configuration mismatch: " + ", ".join(sorted(conflicting)))


def build_candidate(output, cache, gcc_version, scons_version, jobs, profile, toolchain_notices):
    if output.exists():
        raise RuntimeError(f"Output already exists: {output}")
    if run(["git", "status", "--porcelain=v1", "--untracked-files=all"], ROOT):
        raise RuntimeError("Use a clean committed checkout to build a software candidate.")

    revision = run(["git", "rev-parse", "HEAD"], ROOT)
    epoch = run(["git", "show", "-s", "--format=%ct", revision], ROOT)
    gcc = shutil.which("arm-none-eabi-gcc")
    if not gcc or run([gcc, "-dumpfullversion"], ROOT) != gcc_version:
        raise RuntimeError(f"Expected arm-none-eabi-gcc version {gcc_version} on PATH.")
    if importlib.metadata.version("SCons") != scons_version:
        raise RuntimeError(f"Expected SCons {scons_version} in this Python environment.")

    environment = {
        k: v for k, v in os.environ.items()
        if not k.startswith(("FLIGHT_", "RTT_")) and k not in {"CC", "CXX", "EXTRA_CFLAGS"}
    }
    environment.update({
        "SOURCE_DATE_EPOCH": epoch, "RTT_BUILD": "release",
        "RTT_EXEC_PATH": str(Path(gcc).parent), "PYTHONDONTWRITEBYTECODE": "1",
    })
    scons = [sys.executable, "-m", "SCons", "-Q", "-j", str(jobs)]
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix="flight-release-") as workspace, \
         tempfile.TemporaryDirectory(prefix=".flight-package-", dir=output.parent) as staging:
        workspace = Path(workspace)
        staging = Path(staging)
        source_archive = staging / "source.zip"
        run(["git", "archive", "--format=zip", "-o", str(source_archive), revision], ROOT)
        package_lock = None
        firmware_hashes = []
        for iteration in (1, 2):
            print(f"Building H723-{profile} firmware ({iteration}/2)", flush=True)
            source = workspace / f"build-{iteration}"
            with zipfile.ZipFile(source_archive) as archive:
                archive.extractall(source)
            verify_native_config(source)
            if PROFILE_FLAGS[profile]:
                config = source / "rtconfig.h"
                with config.open("a", encoding="utf-8", newline="\n") as stream:
                    for flag in PROFILE_FLAGS[profile]:
                        stream.write(f"\n#define {flag}\n")
            if package_lock is None:
                package_lock = json.loads((source / "build_support/rtt_package_lock.json").read_text())
            prepare_dependencies(source, cache, package_lock, environment, staging / f"bootstrap-{iteration}.log")
            run([sys.executable, "tools/check_rtt_package_tree.py", "--root", "."], source, environment,
                staging / f"dependencies-{iteration}.log")
            run(scons, source, environment, staging / f"arm-build-{iteration}.log")
            firmware_hashes.append(sha256(source / "Flight.bin"))
            if iteration == 1:
                for filename in PRODUCT_FILES:
                    shutil.copy2(source / filename, staging / filename)
                for name, command in BUILD_TESTS:
                    print(f"Running {name}", flush=True)
                    run([part.format(python=sys.executable) for part in command], source, environment,
                        staging / f"{name}.log")
                run([sys.executable, "tools/report_arm_enum_abi.py", "--map", "Flight.map",
                     "--require-uniform", "small"],
                    source, environment, staging / "arm-abi.log")
                build_inventory(source, revision, package_lock, staging, gcc_version, profile)
                collect_notices(source, staging, toolchain_notices)

        if len(set(firmware_hashes)) != 1:
            raise RuntimeError(f"Independent builds differ: {firmware_hashes}")
        write_json(staging / "release.json", {
            "revision": revision, "profile": f"H723-{profile}", "scope": "software-candidate",
            "source_date_epoch": int(epoch), "output_policy": "BENCH_INHIBIT",
            "compiler": run([gcc, "--version"], ROOT).splitlines()[0],
            "scons": scons_version, "python": sys.version.split()[0],
            "configuration_sha256": sha256(source / "rtconfig.h"),
            "firmware_sha256": firmware_hashes[0], "independent_builds": 2,
            "software_checks": [name for name, _ in BUILD_TESTS] + ["arm-abi"],
            "third_party_notices": "third-party-notices.zip",
            "factory_provisioning": (
                "required" if "FLIGHT_GCS_SIGNING" in PROFILE_FLAGS[profile] else "not-applicable"),
        })
        members = sorted(staging.iterdir())
        (staging / "SHA256SUMS").write_text(
            "".join(f"{sha256(path)}  {path.name}\n" for path in members),
            encoding="ascii", newline="\n")
        temporary_zip = staging / "candidate.zip"
        with zipfile.ZipFile(temporary_zip, "w", compression=zipfile.ZIP_DEFLATED) as archive:
            for path in (*members, staging / "SHA256SUMS"):
                archive.write(path, path.name)
        os.link(temporary_zip, output)
    print(f"{output}: verified {revision[:12]}, firmware SHA-256 {firmware_hashes[0]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--dependency-cache", type=Path, help="Read locked Git objects from local package checkouts")
    parser.add_argument("--gcc-version", required=True)
    parser.add_argument("--scons-version", required=True)
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--profile", choices=PROFILE_FLAGS, default="native")
    parser.add_argument("--toolchain-notices", type=Path, default=Path("/usr/share"),
                        help="Root with doc/ and common-licenses/ entries for the ARM toolchain")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("--jobs must be positive")
    try:
        build_candidate(args.output.resolve(),
                        args.dependency_cache.resolve() if args.dependency_cache else None,
                        args.gcc_version, args.scons_version, args.jobs, args.profile,
                        args.toolchain_notices.resolve())
    except (OSError, RuntimeError, subprocess.CalledProcessError, importlib.metadata.PackageNotFoundError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
