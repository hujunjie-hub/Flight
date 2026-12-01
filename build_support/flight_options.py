"""Shared selection of the acquisition, dispatch and estimator build profiles."""


def navigation_compile_flags(get_depend, environment):
    simulation = bool(get_depend("FLIGHT_SIM_LINK"))
    bench_all = environment.get("FLIGHT_M3_BENCH_ALL_AIDING") == "1"
    uncalibrated_mag = bool(environment.get("FLIGHT_MAG_AIDING_UNCALIBRATED"))
    full_rate = environment.get("FLIGHT_M3_FULL_RATE_AIDING") == "1" or (
        get_depend("FLIGHT_M3_NATIVE_FULL_RATE") and not simulation and not bench_all
    )
    if full_rate and (bench_all or uncalibrated_mag):
        raise RuntimeError("Strict full-rate aiding cannot be combined with bench measurement overrides")
    if (bench_all or uncalibrated_mag) and (
        simulation or not get_depend(["SOC_STM32H723ZG", "BSP_USING_FLIGHT_DRIVERS"])
    ):
        raise RuntimeError("Uncalibrated magnetic aiding requires the physical H723 bench")

    probe = " -DFLIGHT_M3_COST_PROBE" if environment.get("FLIGHT_M3_COST_PROBE") else ""
    bench = " -DFLIGHT_M3_BENCH_ALL_AIDING" if bench_all else ""
    cadence = bench or (" -DFLIGHT_M3_FULL_RATE_AIDING" if full_rate else "")
    mag = " -DFLIGHT_MAG_AIDING_UNCALIBRATED" if bench_all or uncalibrated_mag else ""
    budget = environment.get("FLIGHT_M3_REPLAY_BUDGET_US")
    budget_flag = f" -DFLIGHT_M3_REPLAY_BUDGET_US={budget}u" if budget else ""
    return {
        "application": probe + budget_flag + mag + cadence,
        "acquisition": probe + mag + bench,
        "integrity": probe,
        "estimator": cadence + probe,
    }
