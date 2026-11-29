#!/usr/bin/env python3
"""Guard C and C++ compiler flags for the GNU Arm target."""

import importlib.util
import os
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]


class ToolchainFlagTests(unittest.TestCase):
    def test_c_only_precision_flag_is_not_passed_to_gxx(self):
        source = ROOT / "rtconfig.py"
        spec = importlib.util.spec_from_file_location("flight_rtconfig_flags", source)
        module = importlib.util.module_from_spec(spec)
        with patch.dict(os.environ, {"RTT_CC": "gcc", "RTT_BUILD": "release"}):
            spec.loader.exec_module(module)

        self.assertIn("-fexcess-precision=standard", module.CFLAGS)
        self.assertIn("-std=c99", module.CFLAGS)
        self.assertNotIn("-fexcess-precision=standard", module.CXXFLAGS)
        self.assertIn("-ffp-contract=off", module.CXXFLAGS)
        self.assertIn("-frounding-math", module.CXXFLAGS)
        self.assertIn("-std=c++14", module.CXXFLAGS)


if __name__ == "__main__":
    unittest.main()
