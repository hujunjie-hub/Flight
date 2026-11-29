#!/usr/bin/env python3
"""Install the exact RT-Thread package revisions recorded in build_support."""

import argparse
import json
import shutil
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LOCK_FILE = ROOT / "build_support" / "rtt_package_lock.json"

PACKAGE_ROOT_SCONSCRIPT = """import os
from building import *

objs = []
cwd = GetCurrentDir()
for item in sorted(os.listdir(cwd)):
    sconscript = os.path.join(cwd, item, 'SConscript')
    if os.path.isfile(sconscript):
        result = SConscript(os.path.join(item, 'SConscript'))
        if isinstance(result, list):
            objs.extend(result)
        elif result:
            objs.append(result)

Return('objs')
"""

HAL_SDK_BRIDGE_SCONSCRIPT = """import os
from building import *

cwd = GetCurrentDir()
package_name = os.path.basename(cwd)
bsp_root = os.path.abspath(os.path.join(cwd, '..', '..'))
source_path = os.path.join(bsp_root, 'libraries', package_name)
sconscript = os.path.join(source_path, 'SConscript')

if not os.path.isfile(sconscript):
    raise RuntimeError('Locked HAL SDK package source is missing: ' + source_path)

# Keep generated objects outside both the locked source checkout and
# the bridge SConscript directory; using packages/<name> here aliases the
# bridge itself and recursively re-enters this file under SCons variant mode.
variant_dir = os.path.join(bsp_root, 'build', 'packages', package_name)
result = SConscript(sconscript, variant_dir=variant_dir, duplicate=0)
objs = []
if isinstance(result, list):
    objs.extend(result)
elif result:
    objs.append(result)

Return('objs')
"""


def run(command, cwd=None):
    return subprocess.run(
        command, cwd=str(cwd) if cwd else None,
        check=True, text=True, capture_output=True,
    )


def apply_package_patches(destination, package):
    for patch in package.get("patches", []):
        relative = patch["path"]
        source = destination / relative
        base = run(["git", "show", "HEAD:" + relative], cwd=destination).stdout
        anchor = patch["anchor"]
        if anchor not in base:
            raise RuntimeError(
                "%s does not contain the expected patch anchor %s"
                % (relative, repr(anchor))
            )
        expected = base.replace(anchor, patch["replacement"], 1)
        current = source.read_text(encoding="utf-8")
        if current == expected:
            continue
        if current != base:
            raise RuntimeError(
                "%s has local changes outside the locked patch"
                % source
            )
        source.write_text(expected, encoding="utf-8")


def ensure_locked_checkout(root, package):
    destination = root / package["source_path"]
    destination.parent.mkdir(parents=True, exist_ok=True)

    if destination.exists():
        if not (destination / ".git").exists():
            raise RuntimeError(
                "%s exists but is not a Git checkout; move it aside before bootstrapping"
                % destination
            )
        remote = run(["git", "-C", str(destination), "remote", "get-url", "origin"]).stdout.strip()
        if remote.rstrip("/") != package["repository"].rstrip("/"):
            raise RuntimeError(
                "%s has unexpected origin %s (expected %s)"
                % (destination, remote, package["repository"])
            )
        current = run(["git", "-C", str(destination), "rev-parse", "HEAD"]).stdout.strip()
        status = run([
            "git", "-C", str(destination), "status", "--porcelain", "--untracked-files=all"
        ]).stdout.splitlines()
        dirty_paths = sorted(line[3:].strip() for line in status)
        expected_patch_paths = sorted(patch["path"] for patch in package.get("patches", []))
        if current.lower() == package["commit"].lower():
            if dirty_paths and dirty_paths != expected_patch_paths:
                raise RuntimeError(
                    "%s has local modifications outside the locked patch: %s"
                    % (destination, dirty_paths)
                )
            if dirty_paths:
                apply_package_patches(destination, package)
        else:
            if dirty_paths:
                raise RuntimeError(
                    "%s has local modifications and is not at the locked revision"
                    % destination
                )
            run(["git", "-C", str(destination), "fetch", "--depth", "1",
                 "origin", package["commit"]], cwd=destination)
            run(["git", "-C", str(destination), "checkout", "--detach",
                 package["commit"]], cwd=destination)
    else:
        with tempfile.TemporaryDirectory(
            prefix="flight-rtt-package-", dir=str(destination.parent)
        ) as temporary:
            checkout = Path(temporary) / "checkout"
            run(["git", "clone", "--no-checkout",
                 package["repository"], str(checkout)])
            run(["git", "fetch", "--depth", "1", "origin",
                 package["commit"]], cwd=checkout)
            run(["git", "checkout", "--detach", package["commit"]], cwd=checkout)
            shutil.move(str(checkout), str(destination))

    actual = run(["git", "-C", str(destination), "rev-parse", "HEAD"]).stdout.strip()
    if actual.lower() != package["commit"].lower():
        raise RuntimeError(
            "%s resolved to %s, expected %s"
            % (destination, actual, package["commit"])
        )
    apply_package_patches(destination, package)
    print("%s -> %s" % (package["package_name"], actual))


def write_text(path, content):
    path.parent.mkdir(parents=True, exist_ok=True)
    if not path.is_file() or path.read_text(encoding="utf-8") != content:
        path.write_text(content, encoding="utf-8")


def generate_package_metadata(root, lock):
    packages = root / "packages"
    packages.mkdir(parents=True, exist_ok=True)

    manifest = [
        {
            "name": package["kconfig_name"],
            "path": package["index_path"],
            "ver": package["version"],
        }
        for package in lock["packages"]
    ]
    write_text(packages / "pkgs.json", json.dumps(manifest, indent=1) + "\n")
    write_text(packages / "pkgs_error.json", "[]\n")
    write_text(packages / "SConscript", PACKAGE_ROOT_SCONSCRIPT)

    for package in lock["packages"]:
        bridge_path = package.get("bridge_path")
        if bridge_path:
            write_text(root / bridge_path, HAL_SDK_BRIDGE_SCONSCRIPT)


def main():
    global ROOT
    parser = argparse.ArgumentParser(
        description="Install locked RT-Thread package revisions for the Flight H723 BSP."
    )
    parser.add_argument("--root", default=str(ROOT))
    args = parser.parse_args()
    ROOT = Path(args.root).resolve()

    lock = json.loads(LOCK_FILE.read_text(encoding="utf-8"))
    if lock.get("schema_version") != 1:
        raise RuntimeError("Unsupported RT-Thread package lock schema")

    for package in lock["packages"]:
        ensure_locked_checkout(ROOT, package)

    generate_package_metadata(ROOT, lock)
    print("RT-Thread package tree generated from the committed lock.")


if __name__ == "__main__":
    main()
