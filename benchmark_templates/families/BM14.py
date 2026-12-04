"""BM14 Linear-drive scissor lift table: fixed test procedure; physical stepping, recording and judging are all handled by the common executor."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

# Parameters without default values must first be filled in and frozen by the protocol, and the adapter must not lower thresholds according to results.
PARAMETERS = (
    Parameter(
        "guide_measurement",
        "Select material engagement or actual finite support state observation according to the original source",
        "1",
        choices=("overlap", "source_support_active"),
        default="overlap",
    ),
    Parameter(
        "first_solved_sample_s", "Excludes only t0 where the reaction force is not yet solved; must be the actual first step", "s", minimum=0.0
    ),
    Parameter("phase_s", "Durations of the lift, release-and-hold-load, and lower phases", "s", minimum=0.0),
    Parameter("raise_force_n", "Finite force in the lift direction of the original operating lever, not exceeding the upper limit set by the task", "N", minimum=0.0),
    Parameter("lower_force_n", "Finite force in the lowering direction of the original operating lever", "N", minimum=0.0),
    Parameter("input_limit_n", "Maximum manual operating force allowed by the original task", "N", minimum=0.0),
    Parameter("load_n", "Specified downward load on the platform", "N", minimum=0.0),
    Parameter("target_rise_m", "Required platform rise relative to its original position", "m", minimum=0.0),
    Parameter("height_tolerance_m", "Allowed error of the reached height and of the lowered original position", "m", minimum=0.0),
    Parameter("max_hold_drop_m", "Allowed height drop in the release-under-load phase", "m", minimum=0.0),
    Parameter("max_tilt_rad", "Maximum tilt of the platform relative to the specified horizontal plane", "rad", minimum=0.0),
    Parameter("min_guide_overlap_m", "Minimum physical engagement margin of the necessary guides", "m", minimum=0.0),
    Parameter("min_support_force_n", "Minimum actual support force of the original support contacts", "N", minimum=0.0),
)


def build(p):
    t = p["phase_s"]
    if t <= 0 or max(p["raise_force_n"], p["lower_force_n"]) > p["input_limit_n"]:
        raise ValueError("invalid duration or manual input exceeds the task force upper limit")
    acts = (
        Action("lever", 0, t, "effort", p["raise_force_n"], p["input_limit_n"]),
        Action("lever", 2 * t, 3 * t, "effort", -p["lower_force_n"], p["input_limit_n"]),
        Action("platform_load", 0, 3 * t, "effort", p["load_n"], p["load_n"]),
    )
    guide_check = (
        Check(
            "guided",
            ("BM14-F01",),
            f"min(signal('guide.min_overlap_m')) >= {p['min_guide_overlap_m']}",
            "Necessary guides retain material engagement",
        )
        if p["guide_measurement"] == "overlap"
        else Check(
            "guided",
            ("BM14-F01",),
            "min(signal('support.active_min')) >= 1",
            "Every native finite support is still actually enabled; capture loss cannot be hidden",
        )
    )
    checks = (
        Check(
            "reach_height",
            ("BM14-F01",),
            f"abs(first(window(signal('platform.height_m'),{t},{t}))-first(signal('platform.height_m'))-{p['target_rise_m']}) <= {p['height_tolerance_m']}",
            "Lifts to the required height with finite normal input",
        ),
        Check(
            "lower_to_start",
            ("BM14-F01",),
            f"abs(last(signal('platform.height_m'))-first(signal('platform.height_m'))) <= {p['height_tolerance_m']}",
            "The same platform lowers back to its original position",
        ),
        Check(
            "level",
            ("BM14-F01",),
            f"max(abs(signal('platform.tilt_rad'))) <= {p['max_tilt_rad']}",
            "No excessive tilt during the whole process",
        ),
        guide_check,
        Check(
            "supported",
            ("BM14-F01",),
            f"min(window(signal('support.force_n'),{p['first_solved_sample_s']},{3*t})) >= {p['min_support_force_n']}",
            "The original supports keep bearing load",
        ),
        Check(
            "loaded_hold",
            ("BM14-F03",),
            f"first(window(signal('platform.height_m'),{t},{t}))-min(window(signal('platform.height_m'),{t},{2*t})) <= {p['max_hold_drop_m']}",
            "After the operating lever force is removed, the specified load is still present and the platform does not slide down",
        ),
    )
    return Template(
        "BM14",
        ("BM14-F01", "BM14-F03"),
        (
            "platform.height_m",
            "platform.tilt_rad",
            "guide.min_overlap_m" if p["guide_measurement"] == "overlap" else "support.active_min",
            "support.force_n",
        ),
        (Trial("raise_load_hold_lower", 3 * t, acts, checks, sample_times=(t, 2 * t, 3 * t)),),
        description="Lift, hold per the source stopping method, and lower back, under the force upper limit and the specified load",
        variant=p["guide_measurement"],
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
