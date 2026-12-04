"""BM02 Rack-and-pinion sluice gate: fixed test procedure; physics stepping, recording and judgment are all handed to the common executor."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

# Parameters without default values must first be filled in and frozen by the protocol, and the adapter must not lower thresholds according to results.
PARAMETERS = (
    Parameter(
        "guide_measurement",
        "Measurement form of the original source guide retention",
        "1",
        choices=("overlap", "capture_drift"),
        default="overlap",
    ),
    Parameter("max_guide_drift_m", "Maximum lateral drift at the two ends of the source guide", "m", minimum=0.0),
    Parameter("phase_s", "Duration of a one-way lifting operation", "s", minimum=0.0),
    Parameter("handle_speed_rad_s", "Magnitude of the normal handle angular velocity", "rad/s", minimum=0.0),
    Parameter("handle_torque_nm", "Finite operating torque of the handle", "N m", minimum=0.0),
    Parameter("speed_gain", "Handle speed control gain", "N m s/rad", minimum=0.0),
    Parameter("travel_per_rev_m", "Gate travel that should result from each handle revolution", "m/rev", minimum=0.0),
    Parameter("min_turns", "Minimum number of handle turns completed in each segment", "rev", minimum=0.0),
    Parameter("travel_tolerance_m", "Allowed error in the relation between actual displacement and travel per revolution", "m", minimum=0.0),
    Parameter("resistance_n", "Prescribed resistance opposing the motion in the loaded test", "N", minimum=0.0),
    Parameter("guide_margin_m", "Minimum engagement margin for gate guide retention", "m", minimum=0.0),
    Parameter("lower_limit_m", "Lowest absolute guide coordinate allowed for the gate", "m"),
    Parameter("upper_limit_m", "Highest guide coordinate allowed for the gate", "m", minimum=0.0),
)


def build(p):
    # The same test lifts and lowers continuously, and the normal and resisted conditions each start from a fresh instance of the complete model.
    import math

    t = p["phase_s"]
    if t <= 0 or p["min_turns"] <= 0:
        raise ValueError("Duration and required number of turns must be positive")
    trials = []
    for loaded in (False, True):
        acts = [
            Action(
                "handle",
                0,
                t,
                "speed",
                p["handle_speed_rad_s"],
                p["handle_torque_nm"],
                gain=p["speed_gain"],
            ),
            Action(
                "handle",
                t,
                2 * t,
                "speed",
                -p["handle_speed_rad_s"],
                p["handle_torque_nm"],
                gain=p["speed_gain"],
            ),
        ]
        if loaded:
            acts += [
                Action("gate_resistance", 0, t, "effort", p["resistance_n"], p["resistance_n"]),
                Action(
                    "gate_resistance", t, 2 * t, "effort", -p["resistance_n"], p["resistance_n"]
                ),
            ]
        checks = []
        for a, b, sign, task in [(0, t, 1, "BM02-F01"), (t, 2 * t, -1, "BM02-F02")]:
            tasks = ("BM02-F04",) if loaded else (task,)
            angle = f"(last(window(signal('handle.angle_rad'),{a},{b}))-first(window(signal('handle.angle_rad'),{a},{b})))"
            travel = f"(last(window(signal('gate.position_m'),{a},{b}))-first(window(signal('gate.position_m'),{a},{b})))"
            checks += [
                Check(
                    f"hand_turns_{a}",
                    tasks,
                    f"{sign}*{angle} >= {2*math.pi*p['min_turns']}",
                    "The handle actually completes the prescribed number of turns; a stall must not be misjudged by a zero ratio",
                ),
                Check(
                    f"travel_ratio_{a}",
                    tasks,
                    f"abs({travel}-{angle}*{p['travel_per_rev_m']/(2*math.pi)}) <= {p['travel_tolerance_m']}",
                    "Uses the actual handle angular displacement and gate displacement to check the lifting distance per revolution",
                ),
            ]
        guide_check = (
            Check(
                "guided",
                ("BM02-F05",),
                f"min(signal('guide.min_overlap_m')) >= {p['guide_margin_m']}",
                "Actual guide engagement length retained throughout the whole process",
            )
            if p["guide_measurement"] == "overlap"
            else Check(
                "guided",
                ("BM02-F05",),
                f"max(signal('guide.transverse_drift_m')) <= {p['max_guide_drift_m']}",
                "Lateral drift at the two ends of the source guide is bounded, and together with the up/down travel checks it rules out derailment",
            )
        )
        checks += [
            guide_check,
            Check(
                "lower_limit",
                ("BM02-F05",),
                f"min(signal('gate.position_m')) >= {p['lower_limit_m']}",
                "Lower limit not exceeded",
            ),
            Check(
                "upper_limit",
                ("BM02-F05",),
                f"max(signal('gate.position_m')) <= {p['upper_limit_m']}",
                "Upper limit not exceeded",
            ),
        ]
        trials.append(
            Trial(
                "loaded" if loaded else "normal",
                2 * t,
                tuple(acts),
                tuple(checks),
                sample_times=(t, 2 * t),
            )
        )
    return Template(
        "BM02",
        ("BM02-F01", "BM02-F02", "BM02-F04", "BM02-F05"),
        (
            "handle.angle_rad",
            "gate.position_m",
            (
                "guide.min_overlap_m"
                if p["guide_measurement"] == "overlap"
                else "guide.transverse_drift_m"
            ),
        ),
        tuple(trials),
        description="Rack-and-pinion sluice gate: travel per revolution in both directions and lifting/lowering with resistance",
        variant=p["guide_measurement"],
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
