#!/usr/bin/env python3
"""Unit tests for the locked RT-Thread package-tree guard."""

import json
import tempfile
import unittest
from pathlib import Path

from build_support.check_rtt_package_tree import (
    LOCK_FILE,
    _expected_package_manifest,
    missing_generated_metadata,
)


class PackageTreeLockTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.lock = json.loads(LOCK_FILE.read_text(encoding="utf-8"))
        (self.root / "rt-thread" / "include").mkdir(parents=True)
        (self.root / "rt-thread" / "include" / "rtdef.h").write_text(
            "#define RT_VERSION_MAJOR 5\n"
            "#define RT_VERSION_MINOR 3\n"
            "#define RT_VERSION_PATCH 0\n",
            encoding="utf-8",
        )
        packages = self.root / "packages"
        packages.mkdir()
        (packages / "SConscript").write_text("# generated\n", encoding="utf-8")
        (packages / "pkgs.json").write_text(
            json.dumps(_expected_package_manifest(self.lock)),
            encoding="utf-8",
        )
        self.identities = {}
        for package in self.lock["packages"]:
            source = self.root / package["source_path"]
            source.mkdir(parents=True)
            (source / ".git").mkdir()
            (source / "SConscript").write_text("# package\n", encoding="utf-8")
            dirty_paths = []
            for patch in package.get("patches", []):
                patched = source / patch["path"]
                patched.parent.mkdir(parents=True, exist_ok=True)
                patched.write_text(patch["marker"] + "\\n", encoding="utf-8")
                dirty_paths.append(patch["path"])
            self.identities[str(source)] = (
                package["commit"], package["repository"], sorted(dirty_paths)
            )
            bridge_path = package.get("bridge_path")
            if bridge_path:
                bridge = self.root / bridge_path
                bridge.parent.mkdir(parents=True, exist_ok=True)
                bridge.write_text("# bridge\n", encoding="utf-8")

    def tearDown(self):
        self.temporary.cleanup()

    def reader(self, path):
        return self.identities.get(str(path))

    def test_exact_locked_tree_passes(self):
        self.assertEqual(
            [],
            missing_generated_metadata(
                self.root, LOCK_FILE, git_identity_reader=self.reader
            ),
        )

    def test_missing_package_source_is_reported(self):
        package = self.lock["packages"][1]
        source = self.root / package["source_path"]
        for child in source.iterdir():
            if child.is_dir():
                child.rmdir()
            else:
                child.unlink()
        source.rmdir()
        missing = missing_generated_metadata(
            self.root, LOCK_FILE, git_identity_reader=self.reader
        )
        self.assertIn(package["source_path"], missing)

    def test_wrong_revision_is_reported(self):
        package = self.lock["packages"][0]
        source = self.root / package["source_path"]
        self.identities[str(source)] = (
            "0" * 40, package["repository"],
            sorted(patch["path"] for patch in package.get("patches", [])),
        )
        missing = missing_generated_metadata(
            self.root, LOCK_FILE, git_identity_reader=self.reader
        )
        self.assertTrue(any("revision mismatch" in item for item in missing))

    def test_missing_required_assembly_attribute_is_reported(self):
        package = self.lock["packages"][2]
        patch = package["patches"][0]
        source = self.root / package["source_path"] / patch["path"]
        source.write_text("  .syntax unified\\n", encoding="utf-8")
        missing = missing_generated_metadata(
            self.root, LOCK_FILE, git_identity_reader=self.reader
        )
        self.assertTrue(any("missing required local ABI patch" in item for item in missing))

    def test_manifest_drift_is_reported(self):
        manifest = self.root / "packages" / "pkgs.json"
        manifest.write_text("[]\n", encoding="utf-8")
        missing = missing_generated_metadata(
            self.root, LOCK_FILE, git_identity_reader=self.reader
        )
        self.assertIn(
            "packages/pkgs.json does not match the locked .config package set",
            missing,
        )


if __name__ == "__main__":
    unittest.main()
