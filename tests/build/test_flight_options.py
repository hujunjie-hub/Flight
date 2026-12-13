import hashlib
import io
import json
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest
import zipfile

from build_support.flight_options import navigation_compile_flags
from tools.build_software_candidate import (EVIDENCE_CHECKS, PROFILE_FLAGS, candidate_configuration,
                                            candidate_members, sha256, verify_candidate,
                                            verify_native_config)


class NavigationOptionsTest(unittest.TestCase):
    def flags(self, config=(), **environment):
        selected = set(config)

        def enabled(name):
            if isinstance(name, list):
                return all(entry in selected for entry in name)
            return name in selected

        return navigation_compile_flags(enabled, environment)

    def test_native_and_hil_choose_the_same_profile_in_both_layers(self):
        native = ("FLIGHT_M3_NATIVE_FULL_RATE",)
        for config, expected in ((native, True), (native + ("FLIGHT_SIM_LINK",), False)):
            flags = self.flags(config)
            for group in ("application", "estimator"):
                self.assertEqual(" -DFLIGHT_M3_FULL_RATE_AIDING" in flags[group], expected)

    def test_bench_override_reaches_all_three_layers(self):
        board = ("SOC_STM32H723ZG", "BSP_USING_FLIGHT_DRIVERS", "FLIGHT_M3_NATIVE_FULL_RATE")
        flags = self.flags(board, FLIGHT_M3_BENCH_ALL_AIDING="1")
        for group in ("application", "acquisition", "estimator"):
            self.assertIn(" -DFLIGHT_M3_BENCH_ALL_AIDING", flags[group])
            self.assertNotIn(" -DFLIGHT_M3_FULL_RATE_AIDING", flags[group])

    def test_invalid_mixed_profiles_are_rejected(self):
        for config, environment in (
            ((), {"FLIGHT_MAG_AIDING_UNCALIBRATED": "1"}),
            (("FLIGHT_SIM_LINK",), {"FLIGHT_M3_BENCH_ALL_AIDING": "1"}),
            ((), {"FLIGHT_M3_BENCH_ALL_AIDING": "1", "FLIGHT_M3_FULL_RATE_AIDING": "1"}),
        ):
            with self.assertRaises(RuntimeError):
                self.flags(config, **environment)


ROOT = Path(__file__).resolve().parents[2]
CONTROLLER = Path("middleware/model/control/inner_loop/quad_x4/simulation_config")
ESTIMATOR = Path("middleware/model/ins/kf_gins/navigation_estimator")
VEHICLE = Path("config/vehicle_model.yaml")
TUNING = Path("config/controller_tuning.yaml")


class CandidateConfigurationTests(unittest.TestCase):
    def setUp(self):
        workspace = TemporaryDirectory()
        self.addCleanup(workspace.cleanup)
        self.source = Path(workspace.name)
        for name in (
            ".config", "SConstruct", "build_support/rtt_package_lock.json",
            VEHICLE, TUNING,
            CONTROLLER / "generate_sim_config.py",
            CONTROLLER / "quad_x4_controller_sim_config.c",
            ESTIMATOR / "simulation_config/generate_sim_config.py",
            ESTIMATOR / "quad_x4_estimator_geometry.h",
        ):
            target = self.source / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / name, target)
        # This workspace represents the source before any candidate profile overlay.
        (self.source / "rtconfig.h").write_bytes(
            b"#define SOC_STM32H723ZG\n#define BSP_USING_FLIGHT_DRIVERS\n#define FLIGHT_RUNTIME_ENABLE\n"
        )

    def run_generator(self, directory, *args):
        return subprocess.run(
            [sys.executable, str(self.source / directory / "generate_sim_config.py"), *args],
            capture_output=True, text=True, check=False,
        )

    def test_model_changes_require_regeneration_but_reformatting_keeps_tuning_id(self):
        path = self.source / VEHICLE
        model = json.loads(path.read_text(encoding="utf-8"))
        path.write_text(json.dumps(model), encoding="utf-8")
        generators = (CONTROLLER, ESTIMATOR / "simulation_config")
        for directory in generators:
            checked = self.run_generator(directory, "--check")
            self.assertEqual(checked.returncode, 0, checked.stderr)
        self.assertIn("0x1ba590ca", self.run_generator(CONTROLLER, "--check").stdout)

        model["mass_kg"] *= 1.05
        model["imu_position_frd_m"][0] += 0.01
        path.write_text(json.dumps(model), encoding="utf-8")
        for directory in generators:
            checked = self.run_generator(directory, "--check")
            self.assertEqual(checked.returncode, 1, checked.stderr)
            self.assertIn("is stale", checked.stderr)
            generated = self.run_generator(directory)
            self.assertEqual(generated.returncode, 0, generated.stderr)
            self.assertNotIn("0x1ba590ca", generated.stdout)
            checked = self.run_generator(directory, "--check")
            self.assertEqual(checked.returncode, 0, checked.stderr)

    def test_manifest_binds_effective_inputs_and_blocks_bench_overrides(self):
        verify_native_config(self.source)
        before = candidate_configuration(self.source, "native")
        config = self.source / "rtconfig.h"
        with config.open("a", encoding="utf-8") as stream:
            stream.write("\n#define FLIGHT_BENCH_DSHOT_REAL_ADAPTER\n")
        with self.assertRaisesRegex(RuntimeError, "FLIGHT_BENCH_DSHOT_REAL_ADAPTER"):
            verify_native_config(self.source)
        after = candidate_configuration(self.source, "native")
        self.assertNotEqual(before["effective_rtconfig"], after["effective_rtconfig"])
        self.assertEqual(before["vehicle_model_reference"], after["vehicle_model_reference"])
        self.assertEqual(after["vehicle_model_reference"]["status"], "SIM_ONLY")

    def candidate_fixture(self, profile="native"):
        revision = "01abcdef" * 5
        source_zip = io.BytesIO()
        with zipfile.ZipFile(source_zip, "w") as archive:
            archive.comment = revision.encode("ascii")
            for name in ("rtconfig.h", ".config", "build_support/rtt_package_lock.json", VEHICLE, TUNING):
                archive.write(self.source / name, Path(name).as_posix())

        files = {name: name.encode("ascii") for name in candidate_members()}
        config = self.source / "rtconfig.h"
        native = config.read_bytes()
        overlay = "".join(f"\n#define {flag}\n" for flag in PROFILE_FLAGS[profile]).encode("ascii")
        files["rtconfig.effective.h"] = native + overlay
        config.write_bytes(files["rtconfig.effective.h"])
        configuration = candidate_configuration(self.source, profile)
        config.write_bytes(native)
        files["source.zip"] = source_zip.getvalue()
        files["sbom.cdx.json"] = json.dumps({
            "bomFormat": "CycloneDX", "metadata": {"component": {"version": revision}},
        }).encode()
        release = {
            "revision": revision, "profile": f"H723-{profile}", "scope": "software-candidate",
            "independent_builds": 2, "output_policy": "BENCH_INHIBIT",
            "firmware_sha256": hashlib.sha256(files["Flight.bin"]).hexdigest(),
            "configuration_sha256": hashlib.sha256(files["rtconfig.effective.h"]).hexdigest(),
            "configuration": configuration,
            "software_checks": list(EVIDENCE_CHECKS),
            "software_evidence": {
                check: {"file": f"{check}.log", "sha256": hashlib.sha256(files[f"{check}.log"]).hexdigest()}
                for check in EVIDENCE_CHECKS
            },
            "third_party_notices": "third-party-notices.zip",
        }
        files["release.json"] = json.dumps(release).encode()
        return files, release

    def write_candidate(self, files, checksum_inputs=None):
        if checksum_inputs is None:
            checksum_inputs = files
        path = self.source / "flight.zip"
        with zipfile.ZipFile(path, "w") as archive:
            for name, contents in files.items():
                archive.writestr(name, contents)
            archive.writestr("SHA256SUMS", "".join(
                f"{hashlib.sha256(contents).hexdigest()}  {name}\n"
                for name, contents in checksum_inputs.items()
            ))
        return path

    def test_candidate_verifies_profile_overlay_and_pinned_package_digest(self):
        for profile in PROFILE_FLAGS:
            with self.subTest(profile=profile):
                files, release = self.candidate_fixture(profile)
                path = self.write_candidate(files)
                self.assertEqual(verify_candidate(path, sha256(path).upper()), release)
                with self.assertRaisesRegex(RuntimeError, "package SHA-256 mismatch"):
                    verify_candidate(path, "0" * 64)

    def test_candidate_rejects_missing_duplicate_and_modified_members(self):
        files, _ = self.candidate_fixture()
        firmware = {**files, "Flight.bin": b"changed"}
        with self.assertRaisesRegex(RuntimeError, "member SHA-256 mismatch: Flight.bin"):
            verify_candidate(self.write_candidate(firmware, files))
        with self.assertRaisesRegex(RuntimeError, "firmware, software evidence or output policy mismatch"):
            verify_candidate(self.write_candidate(firmware))
        with self.assertRaisesRegex(RuntimeError, "cover every candidate member"):
            verify_candidate(self.write_candidate(files, {k: v for k, v in files.items() if k != "Flight.map"}))
        path = self.write_candidate(files)
        with zipfile.ZipFile(path, "a") as archive, self.assertWarns(UserWarning):
            archive.writestr("Flight.bin", files["Flight.bin"])
        with self.assertRaisesRegex(RuntimeError, "missing, extra or duplicate members"):
            verify_candidate(path)

    def test_candidate_rejects_inconsistent_evidence_and_configuration_with_valid_checksums(self):
        files, release = self.candidate_fixture()
        with self.assertRaisesRegex(RuntimeError, "firmware, software evidence or output policy mismatch"):
            verify_candidate(self.write_candidate({**files, "runtime.log": b"other run"}))
        with self.assertRaisesRegex(RuntimeError, "Effective rtconfig does not match"):
            verify_candidate(self.write_candidate({**files, "rtconfig.effective.h": b"different"}))
        release["configuration"]["dependency_lock_sha256"] = "0" * 64
        with self.assertRaisesRegex(RuntimeError, "configuration references do not match archived inputs"):
            verify_candidate(self.write_candidate({**files, "release.json": json.dumps(release).encode()}))
