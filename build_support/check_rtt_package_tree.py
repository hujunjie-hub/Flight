#!/usr/bin/env python3
"""Validate the generated RT-Thread package tree against the committed lock."""

import json
import re
import subprocess
from pathlib import Path

LOCK_FILE = Path(__file__).with_name("rtt_package_lock.json")
REQUIRED_GENERATED_FILES = (
    Path("packages/SConscript"),
    Path("packages/pkgs.json"),
)
OPTIONAL_GENERATED_FILES = (
    Path("packages/pkgs_error.json"),
)


def installed_package_dirs(root: Path) -> list[Path]:
    packages = Path(root) / "packages"
    if not packages.is_dir():
        return []
    return sorted(
        path for path in packages.iterdir()
        if path.is_dir() and (path / "SConscript").is_file()
    )


def _git_identity(path: Path):
    """Return (HEAD, origin URL, dirty paths), or None when not a Git checkout."""
    try:
        head = subprocess.run(
            ["git", "-C", str(path), "rev-parse", "HEAD"],
            check=True, capture_output=True, text=True,
        ).stdout.strip()
        remote = subprocess.run(
            ["git", "-C", str(path), "remote", "get-url", "origin"],
            check=True, capture_output=True, text=True,
        ).stdout.strip()
        status = subprocess.run(
            ["git", "-C", str(path), "status", "--porcelain", "--untracked-files=all"],
            check=True, capture_output=True, text=True,
        ).stdout.splitlines()
        dirty_paths = sorted(line[3:].strip() for line in status)
        return head, remote, dirty_paths
    except (OSError, subprocess.CalledProcessError):
        return None


def _rt_thread_version(root: Path):
    header = root / "rt-thread" / "include" / "rtdef.h"
    if not header.is_file():
        return None
    content = header.read_text(encoding="utf-8", errors="replace")
    values = []
    for name in ("MAJOR", "MINOR", "PATCH"):
        match = re.search(
            r"^#\s*define\s+RT_VERSION_" + name + r"\s+(\d+)",
            content, re.MULTILINE,
        )
        if not match:
            return None
        values.append(match.group(1))
    return ".".join(values)


def _expected_package_manifest(lock):
    return sorted(
        (
            {
                "name": package["kconfig_name"],
                "path": package["index_path"],
                "ver": package["version"],
            }
            for package in lock["packages"]
        ),
        key=lambda item: item["name"],
    )


def missing_generated_metadata(root: Path, lock_path: Path = LOCK_FILE,
                               git_identity_reader=_git_identity) -> list[str]:
    root = Path(root)
    lock_path = Path(lock_path)
    missing = [
        relative.as_posix()
        for relative in REQUIRED_GENERATED_FILES
        if not (root / relative).is_file()
    ]
    if not lock_path.is_file():
        missing.append(str(lock_path))
        return missing

    try:
        lock = json.loads(lock_path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        missing.append("invalid package lock: " + str(error))
        return missing

    if lock.get("schema_version") != 1 or not lock.get("packages"):
        missing.append("unsupported or empty RT-Thread package lock")
        return missing

    actual_rt_version = _rt_thread_version(root)
    expected_rt_version = lock.get("rt_thread_version")
    if actual_rt_version != expected_rt_version:
        missing.append(
            "RT-Thread version: expected %s, found %s"
            % (expected_rt_version, actual_rt_version or "unknown")
        )

    manifest_path = root / "packages" / "pkgs.json"
    if manifest_path.is_file():
        try:
            actual_manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
            if not isinstance(actual_manifest, list):
                raise ValueError("package manifest must be a JSON array")
            actual_manifest = sorted(actual_manifest, key=lambda item: item.get("name", ""))
            if actual_manifest != _expected_package_manifest(lock):
                missing.append("packages/pkgs.json does not match the locked .config package set")
        except (OSError, json.JSONDecodeError, ValueError, AttributeError) as error:
            missing.append("invalid packages/pkgs.json: " + str(error))

    for package in lock["packages"]:
        source_path = root / package["source_path"]
        if not source_path.is_dir():
            missing.append(package["source_path"])
            continue
        if not (source_path / ".git").exists():
            missing.append(package["source_path"] + "/.git")
            continue
        if not (source_path / "SConscript").is_file():
            missing.append(package["source_path"] + "/SConscript")

        identity = git_identity_reader(source_path)
        if identity is None:
            missing.append(package["source_path"] + " (Git identity unavailable)")
        else:
            actual_sha, actual_remote, dirty_paths = identity
            if actual_sha.lower() != package["commit"].lower():
                missing.append(
                    "%s revision mismatch: expected %s, found %s"
                    % (package["source_path"], package["commit"], actual_sha)
                )
            if actual_remote.rstrip("/") != package["repository"].rstrip("/"):
                missing.append(
                    "%s origin mismatch: expected %s, found %s"
                    % (package["source_path"], package["repository"], actual_remote)
                )
            expected_dirty = sorted(patch["path"] for patch in package.get("patches", []))
            if dirty_paths != expected_dirty:
                missing.append(
                    "%s worktree drift: expected only %s, found %s"
                    % (package["source_path"], expected_dirty, dirty_paths)
                )

        for patch in package.get("patches", []):
            patched_file = source_path / patch["path"]
            if not patched_file.is_file() or patch["marker"] not in patched_file.read_text(
                encoding="utf-8", errors="replace"
            ):
                missing.append(
                    "%s missing required local ABI patch: %s"
                    % (package["source_path"], patch["path"])
                )

        bridge_path = package.get("bridge_path")
        if bridge_path and not (root / bridge_path).is_file():
            missing.append(bridge_path)

    if not installed_package_dirs(root):
        missing.append("packages/<package>/SConscript")

    return missing


def package_tree_ready(root: Path) -> bool:
    return not missing_generated_metadata(root)


def main() -> int:
    import argparse

    parser = argparse.ArgumentParser()
    parser.add_argument("--root", default=".")
    args = parser.parse_args()
    root = Path(args.root)
    lock = json.loads(LOCK_FILE.read_text(encoding="utf-8"))
    missing = missing_generated_metadata(root)
    report = {
        "status": "PASS" if not missing else "BLOCKED",
        "rt_thread_version": lock["rt_thread_version"],
        "package_index_commit": lock["package_index"]["commit"],
        "locked_packages": [
            {
                "name": item["package_name"],
                "commit": item["commit"],
                "source_path": item["source_path"],
            }
            for item in lock["packages"]
        ],
        "installed_packages": [path.name for path in installed_package_dirs(root)],
        "missing": missing,
        "note": (
            "This verifies exact package Git revisions and generated SCons "
            "entrypoints. It does not prove compilation, linking, or H723 "
            "hardware behavior."
        ),
    }
    print(json.dumps(report, indent=2))
    return 0 if not missing else 2


if __name__ == "__main__":
    raise SystemExit(main())
