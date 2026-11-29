#!/usr/bin/env python3
"""Backward-compatible entry point for the RT-Thread package-tree checker.

The implementation lives in build_support so SCons and direct tool invocations
share one source of truth.
"""
from pathlib import Path
import sys

REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
if str(REPOSITORY_ROOT) not in sys.path:
    sys.path.insert(0, str(REPOSITORY_ROOT))

from build_support.check_rtt_package_tree import (  # noqa: E402
    OPTIONAL_GENERATED_FILES,
    REQUIRED_GENERATED_FILES,
    installed_package_dirs,
    main,
    missing_generated_metadata,
    package_tree_ready,
)

if __name__ == "__main__":
    raise SystemExit(main())
