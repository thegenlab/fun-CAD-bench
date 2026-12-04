"""BM06 Folding clothes drying rack: fixed test procedure; physical stepping, recording and judging are all handled by the common executor."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

# Parameters without default values must first be filled in and frozen by the protocol, and the adapter must not lower thresholds according to results.
PARAMETERS = (
    Parameter(
        "first_solved_sample_s", "Excludes only t0 where the reaction force is not yet solved; must be consistent with the actual first integration step", "s", minimum=0.0
    ),
    Parameter("phase_s", "Durations of the deploy, release-and-observe-stability, and fold phases", "s", minimum=0.0),
    Parameter("input_deploy_m", "Target coordinates of the original deploy operation point", "m", minimum=0.0),
    Parameter("input_fold_m", "Target coordinates of the original fold operation point", "m"),
    Parameter("input_force_n", "Finite force for normal deploy and fold", "N", minimum=0.0),
    Parameter("input_gain", "Position control gain of the operation point", "N/m", minimum=0.0),
    Parameter("deployed_angle_rad", "Required deployed angle of the left and right frames", "rad", minimum=0.0),
    Parameter("folded_angle_rad", "Required folded angle of the left and right frames", "rad"),
    Parameter("angle_tolerance_rad", "Frame angle error", "rad", minimum=0.0),
    Parameter("bar_rise_m", "Required rise of the drying bar", "m", minimum=0.0),
    Parameter("height_tolerance_m", "Allowed error of the drying bar retracted height relative to its original position", "m", minimum=0.0),
    Parameter("max_tilt_rad", "Maximum tilt of the rack at release", "rad", minimum=0.0),
    Parameter("min_support_margin_m", "Minimum margin of the center-of-mass projection inside the support region at release", "m", minimum=0.0),
    Parameter("min_support_force_n", "Lower limit of the basic ground support force during the whole operation", "N", minimum=0.0),
    Parameter("max_joint_separation_m", "Maximum separation of the original frame force-transmitting connections", "m", minimum=0.0),
)


def build(p):
    t = p["phase_s"]
    if t <= 0 or not 0 < p["first_solved_sample_s"] < t:
        raise ValueError("The phases and the first solved sampling time must be valid")
    checks = []
    for side in ("left", "right"):
        checks += [
            Check(
                side + "_open",
                ("BM06-F01",),
                f"abs(first(window(signal('{side}.angle_rad'),{t},{t}))-{p['deployed_angle_rad']}) <= {p['angle_tolerance_rad']}",
                "Left and right frames each reach the deployed angle",
            ),
            Check(
                side + "_folded",
                ("BM06-F04",),
                f"abs(last(signal('{side}.angle_rad'))-{p['folded_angle_rad']}) <= {p['angle_tolerance_rad']}",
                "Left and right frames return to the required folded state",
            ),
        ]
    checks += [
        Check(
            "bar_raised",
            ("BM06-F01",),
            f"first(window(signal('bar.height_m'),{t},{t}))-first(signal('bar.height_m')) >= {p['bar_rise_m']}",
            "Drying bar rises with the rack",
        ),
        Check(
            "released_stability",
            ("BM06-F03",),
            f"max(abs(window(signal('frame.tilt_rad'),{t},{2*t}))) <= {p['max_tilt_rad']}",
            "Does not tip over after release",
        ),
        Check(
            "support_polygon",
            ("BM06-F03",),
            f"min(window(signal('support.margin_m'),{t},{2*t})) >= {p['min_support_margin_m']}",
            "Stability margin is retained inside the actual support region",
        ),
        Check(
            "bar_lowered",
            ("BM06-F04",),
            f"abs(last(signal('bar.height_m'))-first(signal('bar.height_m'))) <= {p['height_tolerance_m']}",
            "Drying bar lowers back to its original height when folding",
        ),
        Check(
            "basic_support",
            ("BM06-F04",),
            f"min(window(signal('support.force_n'),{p['first_solved_sample_s']},{3*t})) >= {p['min_support_force_n']}",
            "Basic ground support is retained throughout the operation",
        ),
        Check(
            "connected",
            ("BM06-F04",),
            f"max(signal('joint.max_separation_m')) <= {p['max_joint_separation_m']}",
            "Does not fall apart at any time",
        ),
    ]
    return Template(
        "BM06",
        ("BM06-F01", "BM06-F03", "BM06-F04"),
        (
            "left.angle_rad",
            "right.angle_rad",
            "bar.height_m",
            "frame.tilt_rad",
            "support.margin_m",
            "support.force_n",
            "joint.max_separation_m",
        ),
        (
            Trial(
                "deploy_release_fold",
                3 * t,
                (
                    Action(
                        "folding_handle",
                        0,
                        t,
                        "position",
                        p["input_deploy_m"],
                        p["input_force_n"],
                        gain=p["input_gain"],
                    ),
                    Action(
                        "folding_handle",
                        2 * t,
                        3 * t,
                        "position",
                        p["input_fold_m"],
                        p["input_force_n"],
                        gain=p["input_gain"],
                    ),
                ),
                tuple(checks),
                sample_times=(t, 2 * t, 3 * t),
            ),
        ),
        description="Deploy, observe without anyone holding it, fold continuously, keeping the original ground contact",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
