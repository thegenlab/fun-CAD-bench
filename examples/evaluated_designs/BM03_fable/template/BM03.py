"""BM03 Four-bar wiper: fixed test procedure; physics stepping, recording and judgment are all handed to the common executor."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

# Parameters without default values must first be filled in and frozen by the protocol, and the adapter must not lower thresholds according to results.
PARAMETERS = (
    Parameter("period_s", "Protocol period of one input revolution and one complete round trip of the wiper", "s", minimum=0.0),
    Parameter("repeats", "Number of consecutive complete round trips", "1", minimum=2.0),
    Parameter("input_speed_rad_s", "Target speed of the continuous input shaft", "rad/s", minimum=0.0),
    Parameter("input_torque_nm", "Finite drive torque", "N m", minimum=0.0),
    Parameter("gain", "Input speed control gain", "N m s/rad", minimum=0.0),
    Parameter("sweep_rad", "Round-trip angular travel required of the wiper", "rad", minimum=0.0),
    Parameter("return_tolerance_rad", "Allowed error of returning to the initial wiper angle each revolution", "rad", minimum=0.0),
    Parameter("min_input_turn_rad", "Rotation angle the input shaft must actually advance per cycle", "rad", minimum=0.0),
    Parameter("max_joint_separation_m", "Maximum spacing of all linkage paired connections", "m", minimum=0.0),
)


def build(p):
    t, n = p["period_s"], int(p["repeats"])
    if t <= 0 or n != p["repeats"] or n < 2:
        raise ValueError("The number of repeats must be an integer of at least 2")
    checks = [
        Check(
            "complete_sweeps",
            ("BM03-F01", "BM03-F04"),
            f"cycles(signal('wiper.angle_rad'),{p['sweep_rad']},{p['return_tolerance_rad']}) >= {n}",
            "Count of complete round-trip cycles; a single swing cannot pose as continuous round trips",
        ),
        Check(
            "links_attached",
            ("BM03-F05",),
            f"max(signal('link.max_separation_m')) <= {p['max_joint_separation_m']}",
            "The original linkage connections stay undetached throughout the whole process",
        ),
    ]
    # Different designs have different startup acceleration and load, and a full actual input revolution is the observation moment for the output returning to position.
    checks += [
        Check(
            "actual_input_cycles",
            ("BM03-F03", "BM03-F04", "BM03-F05"),
            f"last(signal('input.completed_turns')) >= {n}",
            "The actual input completes the required number of revolutions, and unfinished revolutions cannot be counted as complete just because time has passed",
        ),
        Check(
            "same_phase_return",
            ("BM03-F03", "BM03-F04"),
            f"max(signal('wiper.max_cycle_return_error_rad')) <= {p['return_tolerance_rad']}",
            "Each time the actual input turns back to the same phase, the wiper returns to its original angle",
        ),
        Check(
            "total_input_progress",
            ("BM03-F05",),
            f"last(signal('input.angle_rad'))-first(signal('input.angle_rad')) >= {n}*{p['min_input_turn_rad']}",
            "The input keeps making actual progress under finite drive",
        ),
    ]
    return Template(
        "BM03",
        ("BM03-F01", "BM03-F03", "BM03-F04", "BM03-F05"),
        (
            "input.angle_rad",
            "wiper.angle_rad",
            "link.max_separation_m",
            "input.completed_turns",
            "wiper.max_cycle_return_error_rad",
        ),
        (
            Trial(
                "continuous_wiping",
                n * t,
                (
                    Action(
                        "input",
                        0,
                        n * t,
                        "speed",
                        p["input_speed_rad_s"],
                        p["input_torque_nm"],
                        gain=p["gain"],
                    ),
                ),
                tuple(checks),
                sample_times=tuple(i * t for i in range(n + 1)),
            ),
        ),
        description="Continuous input drives the wiper through several round trips, verifying the return to position revolution by revolution",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
