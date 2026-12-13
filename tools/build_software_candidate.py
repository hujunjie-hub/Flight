#!/usr/bin/env python3
"""Build or verify a Flight software candidate."""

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
EVIDENCE_CHECKS = tuple(name for name, _ in BUILD_TESTS) + ("arm-abi",)
CONFIG_INPUTS = {
    "kconfig_seed_sha256": ".config",
    "dependency_lock_sha256": "build_support/rtt_package_lock.json",
    "controller_tuning_reference_sha256": "config/controller_tuning.yaml",
}
VEHICLE_MODEL = "config/vehicle_model.yaml"


def run(args, cwd, environment=None, log=None):
    if log is None:
        return subprocess.check_output(args, cwd=cwd, env=environment, text=True).strip()
    with log.open("wb") as output:
        result = subprocess.run(args, cwd=cwd, env=environment, stdout=output, stderr=subprocess.STDOUT)
    if result.returncode:
        tail = "\n".join(log.read_text(encoding="utf-8", errors="replace").splitlines()[-30:])
        raise RuntimeError(f"{log.stem} failed ({result.returncode})\n{tail}")


def stream_sha256(stream):
    digest = hashlib.sha256()
    for block in iter(lambda: stream.read(1024 * 1024), b""):
        digest.update(block)
    return digest.hexdigest()


def sha256(path):
    with path.open("rb") as stream:
        return stream_sha256(stream)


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


def verify_native_config_text(config):
    flags = set(re.findall(r"^\s*#\s*define[ \t]+([A-Z0-9_]+)", config, re.MULTILINE))
    required = {"SOC_STM32H723ZG", "BSP_USING_FLIGHT_DRIVERS", "FLIGHT_RUNTIME_ENABLE"}
    prohibited = {
        "FLIGHT_SIM_LINK", "FLIGHT_BENCH_CLOSED_LOOP",
        "FLIGHT_BENCH_DSHOT_REAL_ADAPTER", "FLIGHT_BENCH_DSHOT_STOP_WAVEFORM",
        "FLIGHT_BENCH_ACTUATOR_DRYRUN", "FLIGHT_MAG_AIDING_UNCALIBRATED", "FLIGHT_M3_BENCH_ALL_AIDING",
        "FLIGHT_GCS_SIGNING", "FLIGHT_GCS_SIGNING_ENABLED",
        "FLIGHT_M5_ADVANCED_PLANNER", "FLIGHT_M5_ONBOARD_OBSERVATIONS",
        "FLIGHT_M5_HOST_PLANNER", "FLIGHT_M5_ONBOARD_SOURCE",
        "FLIGHT_RUNTIME_TARGET_VALIDATION", "FLIGHT_SKIP_ABI_LOCK",
    }
    conflicting = required - flags | prohibited & flags
    if conflicting:
        raise RuntimeError("Candidate configuration mismatch: " + ", ".join(sorted(conflicting)))


def verify_native_config(source):
    verify_native_config_text((source / "rtconfig.h").read_text(encoding="utf-8"))


def candidate_configuration(source, profile):
    model = source / VEHICLE_MODEL
    model_reference = json.loads(model.read_text(encoding="utf-8"))
    return {
        "effective_rtconfig": {"file": "rtconfig.effective.h", "sha256": sha256(source / "rtconfig.h")},
        **{key: sha256(source / filename) for key, filename in CONFIG_INPUTS.items()},
        "profile_defines": list(PROFILE_FLAGS[profile]),
        "vehicle_model_reference": {
            "source_path": VEHICLE_MODEL,
            "sha256": sha256(model),
            "profile": model_reference["profile"],
            "status": model_reference["status"],
        },
    }


def candidate_members():
    logs = {f"{check}.log" for check in EVIDENCE_CHECKS}
    logs.update(f"{step}-{index}.log" for step in ("bootstrap", "dependencies", "arm-build") for index in (1, 2))
    return {*PRODUCT_FILES, *logs, "release.json", "source.zip", "sbom.cdx.json",
            "third-party-notices.zip", "rtconfig.effective.h"}


def read_metadata(archive, name):
    if archive.getinfo(name).file_size > 1024 * 1024:
        raise RuntimeError(f"Candidate metadata exceeds 1 MiB: {name}")
    return archive.read(name)


def verify_candidate_source(archive, manifest, revision, profile):
    with tempfile.SpooledTemporaryFile(max_size=8 * 1024 * 1024) as source_copy:
        with archive.open("source.zip") as source_stream:
            shutil.copyfileobj(source_stream, source_copy)
        source_copy.seek(0)
        with zipfile.ZipFile(source_copy) as source:
            names = source.namelist()
            if len(set(names)) != len(names) or source.comment != revision.encode("ascii"):
                raise RuntimeError("Source archive revision or member list mismatch")
            native_config = read_metadata(source, "rtconfig.h")
            verify_native_config_text(native_config.decode("utf-8"))
            overlay = "".join(f"\n#define {flag}\n" for flag in PROFILE_FLAGS[profile]).encode("ascii")
            model = read_metadata(source, VEHICLE_MODEL)
            model_reference = json.loads(model)
            config = {
                "effective_rtconfig": {"file": "rtconfig.effective.h", "sha256": manifest["rtconfig.effective.h"]},
                **{key: hashlib.sha256(read_metadata(source, name)).hexdigest()
                   for key, name in CONFIG_INPUTS.items()},
                "profile_defines": list(PROFILE_FLAGS[profile]),
                "vehicle_model_reference": {
                    "source_path": VEHICLE_MODEL, "sha256": hashlib.sha256(model).hexdigest(),
                    "profile": model_reference["profile"], "status": model_reference["status"],
                },
            }
            if hashlib.sha256(native_config + overlay).hexdigest() != manifest["rtconfig.effective.h"]:
                raise RuntimeError("Effective rtconfig does not match the archived source and profile")
            return config


def verify_candidate(path, expected_sha256=None):
    """Validate file contents and cross-references without extracting the package."""
    if expected_sha256 is not None:
        if not re.fullmatch(r"[0-9a-fA-F]{64}", expected_sha256):
            raise RuntimeError("Expected package SHA-256 must contain exactly 64 hex digits")
        if sha256(path) != expected_sha256.lower():
            raise RuntimeError("Candidate package SHA-256 mismatch")

    try:
        with zipfile.ZipFile(path) as archive:
            members = candidate_members()
            names = archive.namelist()
            if len(names) != len(set(names)) or set(names) != members | {"SHA256SUMS"}:
                raise RuntimeError("Candidate contains missing, extra or duplicate members")
            if any(entry.file_size == 0 or entry.file_size > 256 * 1024 * 1024 for entry in archive.infolist()):
                raise RuntimeError("Candidate member is empty or exceeds 256 MiB")
            manifest = {}
            for line in read_metadata(archive, "SHA256SUMS").decode("ascii").splitlines():
                match = re.fullmatch(r"([0-9a-f]{64})  ([A-Za-z0-9_.-]+)", line)
                if not match or match[2] in manifest:
                    raise RuntimeError("Malformed or duplicate SHA256SUMS entry")
                manifest[match[2]] = match[1]
            if set(manifest) != members:
                raise RuntimeError("SHA256SUMS must cover every candidate member")
            for name, digest in manifest.items():
                with archive.open(name) as stream:
                    if stream_sha256(stream) != digest:
                        raise RuntimeError(f"Candidate member SHA-256 mismatch: {name}")

            release = json.loads(read_metadata(archive, "release.json"))
            revision = release["revision"]
            if not re.fullmatch(r"(?:[0-9a-f]{40}|[0-9a-f]{64})", revision):
                raise RuntimeError("Malformed candidate revision")
            profile = release["profile"].removeprefix("H723-")
            if profile not in PROFILE_FLAGS or release["profile"] != f"H723-{profile}":
                raise RuntimeError("Unknown candidate profile")
            checks = {name: {"file": f"{name}.log", "sha256": manifest[f"{name}.log"]}
                      for name in EVIDENCE_CHECKS}
            if (release["scope"] != "software-candidate" or release["output_policy"] != "BENCH_INHIBIT" or
                    release["independent_builds"] != 2 or release["firmware_sha256"] != manifest["Flight.bin"] or
                    release["software_checks"] != list(EVIDENCE_CHECKS) or release["software_evidence"] != checks or
                    release["third_party_notices"] != "third-party-notices.zip"):
                raise RuntimeError("Candidate firmware, software evidence or output policy mismatch")
            config = verify_candidate_source(archive, manifest, revision, profile)
            if (release["configuration_sha256"] != manifest["rtconfig.effective.h"] or
                    release["configuration"] != config):
                raise RuntimeError("Candidate configuration references do not match archived inputs")
            inventory = json.loads(read_metadata(archive, "sbom.cdx.json"))
            if (inventory["bomFormat"] != "CycloneDX" or
                    inventory["metadata"]["component"]["version"] != revision):
                raise RuntimeError("Candidate component inventory revision mismatch")
            return release
    except (KeyError, TypeError, AttributeError, ValueError, zipfile.BadZipFile) as error:
        raise RuntimeError(f"Invalid candidate archive or metadata: {error}") from error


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
        configuration = None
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
            current_configuration = candidate_configuration(source, profile)
            if iteration == 1:
                configuration = current_configuration
                shutil.copy2(source / "rtconfig.h", staging / "rtconfig.effective.h")
            elif configuration != current_configuration:
                raise RuntimeError("Independent builds used different configuration inputs.")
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
            "configuration_sha256": configuration["effective_rtconfig"]["sha256"],
            "configuration": configuration,
            "firmware_sha256": firmware_hashes[0], "independent_builds": 2,
            "software_checks": EVIDENCE_CHECKS,
            "software_evidence": {
                name: {"file": f"{name}.log", "sha256": sha256(staging / f"{name}.log")}
                for name in EVIDENCE_CHECKS
            },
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
        verify_candidate(temporary_zip)
        os.link(temporary_zip, output)
    print(f"{output}: verified {revision[:12]}, firmware SHA-256 {firmware_hashes[0]}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--output", type=Path)
    mode.add_argument("--verify", type=Path, metavar="ZIP", help="Verify an existing software candidate")
    parser.add_argument("--sha256", help="Expected SHA-256 of the candidate ZIP when verifying")
    parser.add_argument("--dependency-cache", type=Path, help="Read locked Git objects from local package checkouts")
    parser.add_argument("--gcc-version")
    parser.add_argument("--scons-version")
    parser.add_argument("--jobs", type=int, default=4)
    parser.add_argument("--profile", choices=PROFILE_FLAGS, default="native")
    parser.add_argument("--toolchain-notices", type=Path, default=Path("/usr/share"),
                        help="Root with doc/ and common-licenses/ entries for the ARM toolchain")
    args = parser.parse_args()
    try:
        if args.verify:
            release = verify_candidate(args.verify, args.sha256)
            print(f"{args.verify}: verified {release['revision']}, {release['profile']}, "
                  f"firmware SHA-256 {release['firmware_sha256']}")
            return
        if args.sha256 is not None:
            parser.error("--sha256 requires --verify")
        if not args.gcc_version or not args.scons_version:
            parser.error("--output requires --gcc-version and --scons-version")
        if args.jobs < 1:
            parser.error("--jobs must be positive")
        build_candidate(args.output.resolve(),
                        args.dependency_cache.resolve() if args.dependency_cache else None,
                        args.gcc_version, args.scons_version, args.jobs, args.profile,
                        args.toolchain_notices.resolve())
    except (OSError, RuntimeError, subprocess.CalledProcessError, importlib.metadata.PackageNotFoundError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
