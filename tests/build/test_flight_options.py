import unittest

from build_support.flight_options import navigation_compile_flags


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
