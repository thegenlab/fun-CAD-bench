"""BM04 Hand-crank egg beater: fixed test procedure; physics stepping, recording and judgment are all handed to the common executor."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

# Parameters without default values must first be filled in and frozen by the protocol, and the adapter must not lower thresholds according to results.
PARAMETERS = (
    Parameter("phase_s", "Length of the phases for establishing rotation and for running against resistance", "s", minimum=0.0),
    Parameter("settle_s", "End time of the unloaded startup transient", "s", minimum=0.0),
    Parameter("handle_speed_rad_s", "Normal handle speed", "rad/s", minimum=0.0),
    Parameter("handle_torque_nm", "Upper limit of input torque", "N m", minimum=0.0),
    Parameter("gain", "Speed control gain", "N m s/rad", minimum=0.0),
    Parameter("left_ratio", "Absolute value of the speed ratio of the left beater to the handle", "1", minimum=0.0),
    Parameter("right_ratio", "Absolute value of the speed ratio of the right beater to the handle", "1", minimum=0.0),
    Parameter("ratio_tolerance", "Measured speed ratio error", "1", minimum=0.0),
    Parameter("min_handle_speed_rad_s", "Minimum positive handle speed during the ratio judgment", "rad/s", minimum=1e-12),
    Parameter("min_head_speed_rad_s", "Minimum effective rotation speed of each head under resistance", "rad/s", minimum=0.0),
    Parameter("left_resistance_nm", "Prescribed resistance torque of the left beater", "N m", minimum=0.0),
    Parameter("right_resistance_nm", "Prescribed resistance torque of the right beater", "N m", minimum=0.0),
    Parameter("max_separation_m", "Maximum separation of the transmission connections", "m", minimum=0.0),
)


def build(p):
    t, s = p["phase_s"], p["settle_s"]
    if not 0 < s < t:
        raise ValueError("The startup observation boundary must lie within the first phase")
    checks = [
        Check(
            "handle_moves",
            ("BM04-F01",),
            f"min(window(signal('handle.speed_rad_s'),{s},{3*t})) >= {p['min_handle_speed_rad_s']}",
            "The denominator is the actual nonzero handle speed",
        ),
        Check(
            "opposite",
            ("BM04-F03",),
            f"max(window(signal('left.speed_rad_s'),{s},{3*t})*window(signal('right.speed_rad_s'),{s},{3*t})) < 0",
            "The two beaters rotate in opposite directions at the same time",
        ),
        Check(
            "connected",
            ("BM04-F06",),
            f"max(signal('drive.max_separation_m')) <= {p['max_separation_m']}",
            "No transmission disengagement during loaded rotation",
        ),
    ]
    for side in ("left", "right"):
        # Cross multiplication is equivalent to the ratio criterion with nonzero input; when jammed, it does not first trigger a division-by-zero error.
        # The handle_moves check of the same function still requires the actual input to rotate, so standing still cannot pass because of this.
        checks += [
            Check(
                side + "_ratio",
                ("BM04-F01",),
                f"max(abs(abs(window(signal('{side}.speed_rad_s'),{s},{t}))-{p[side+'_ratio']}*abs(window(signal('handle.speed_rad_s'),{s},{t})))-{p['ratio_tolerance']}*abs(window(signal('handle.speed_rad_s'),{s},{t}))) <= 0",
                "The actual speed ratio is checked separately for each beater",
            ),
            Check(
                side + "_loaded",
                ("BM04-F06",),
                f"min(abs(window(signal('{side}.speed_rad_s'),{2*t},{3*t}))) >= {p['min_head_speed_rad_s']}",
                "Each head keeps rotating while bearing the prescribed resistance",
            ),
        ]
    return Template(
        "BM04",
        ("BM04-F01", "BM04-F03", "BM04-F06"),
        ("handle.speed_rad_s", "left.speed_rad_s", "right.speed_rad_s", "drive.max_separation_m"),
        (
            Trial(
                "mix_then_resist",
                3 * t,
                (
                    Action(
                        "handle",
                        0,
                        3 * t,
                        "speed",
                        p["handle_speed_rad_s"],
                        p["handle_torque_nm"],
                        gain=p["gain"],
                    ),
                    Action(
                        "left_load",
                        t,
                        3 * t,
                        "effort",
                        p["left_resistance_nm"],
                        p["left_resistance_nm"],
                    ),
                    Action(
                        "right_load",
                        t,
                        3 * t,
                        "effort",
                        p["right_resistance_nm"],
                        p["right_resistance_nm"],
                    ),
                ),
                tuple(checks),
                sample_times=(s, t, 2 * t, 3 * t),
            ),
        ),
        description="In the same hand cranking, first observe the speed ratio, then load the two beaters at the same time",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
