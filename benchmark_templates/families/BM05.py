"""BM05 Auto-locking utility knife: fixed test procedure; physical stepping, recording and judging are all handled by the common executor."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

# Parameters without default values must first be filled in and frozen by the protocol, and the adapter must not lower thresholds according to results.
PARAMETERS = (
    Parameter(
        "release_method",
        "Normal unlocking method of the original knife",
        "1",
        choices=("button_only", "separate_release", "press_to_slide"),
    ),
    Parameter("phase_s", "Length of each phase of movement and release observation", "s", minimum=0.0),
    Parameter("button_first_m", "Normal target position of the button at the first notch", "m", minimum=0.0),
    Parameter("button_second_m", "Normal target position of the button at the second notch", "m", minimum=0.0),
    Parameter("button_retracted_m", "Fully retracted button position", "m"),
    Parameter("button_force_n", "Upper limit of slider operating force", "N", minimum=0.0),
    Parameter("button_gain", "Slider position control gain", "N/m", minimum=0.0),
    Parameter("release_force_n", "Force of the independent unlocking part, used only by that variant", "N", minimum=0.0),
    Parameter("extension_first_m", "Required blade exposed length at the first notch", "m", minimum=0.0),
    Parameter("extension_second_m", "Required blade exposed length at the second notch", "m", minimum=0.0),
    Parameter("extension_tolerance_m", "Allowed deviation of the exposed length at a notch", "m", minimum=0.0),
    Parameter("max_backslide_m", "Allowed blade back-slide after release", "m", minimum=0.0),
    Parameter("tip_clearance_m", "Minimum distance by which the blade tip must lie inside the shell after retraction", "m", minimum=0.0),
)


def build(p):
    t = p["phase_s"]
    if t <= 0 or p["extension_second_m"] <= p["extension_first_m"]:
        raise ValueError("The two-position requirements must be ordered and the phase durations must be positive")
    acts = [
        Action(
            "button",
            0,
            t,
            "position",
            p["button_first_m"],
            p["button_force_n"],
            gain=p["button_gain"],
        ),
        Action(
            "button",
            2 * t,
            3 * t,
            "position",
            p["button_second_m"],
            p["button_force_n"],
            gain=p["button_gain"],
        ),
        Action(
            "button",
            4 * t,
            5 * t,
            "position",
            p["button_retracted_m"],
            p["button_force_n"],
            gain=p["button_gain"],
        ),
    ]
    if p["release_method"] in ("separate_release", "press_to_slide"):
        acts.append(
            Action("release", 4 * t, 5 * t, "effort", p["release_force_n"], p["release_force_n"])
        )
    if p["release_method"] == "press_to_slide":
        # Before moving to each position, the original knife presses the source elastic latch tongue; during the hold phase both manual inputs are withdrawn.
        acts += [
            Action("release", 0, t, "effort", p["release_force_n"], p["release_force_n"]),
            Action("release", 2 * t, 3 * t, "effort", p["release_force_n"], p["release_force_n"]),
        ]
    checks = []
    for name, a, b, target in [
        ("first", t, 2 * t, p["extension_first_m"]),
        ("second", 3 * t, 4 * t, p["extension_second_m"]),
    ]:
        checks += [
            Check(
                name + "_length",
                ("BM05-F01",),
                f"abs(first(window(signal('blade.extension_m'),{a},{a}))-{target}) <= {p['extension_tolerance_m']}",
                "Reaching the required length of each notch",
            ),
            Check(
                name + "_retention",
                ("BM05-F03",),
                f"max(abs(window(signal('blade.extension_m'),{a},{b})-first(window(signal('blade.extension_m'),{a},{a})))) <= {p['max_backslide_m']}",
                "Real retention after the notch is fully released, without using a sustained motor to hold the blade",
            ),
        ]
    checks.append(
        Check(
            "tip_hidden",
            ("BM05-F05",),
            f"last(signal('tip.outside_m')) <= {-p['tip_clearance_m']}",
            "Unlock and retract in the original way, and the blade tip actually enters the shell",
        )
    )
    return Template(
        "BM05",
        ("BM05-F01", "BM05-F03", "BM05-F05"),
        ("blade.extension_m", "tip.outside_m"),
        (
            Trial(
                "two_detents_retract",
                5 * t,
                tuple(acts),
                tuple(checks),
                sample_times=tuple(i * t for i in range(6)),
            ),
        ),
        description="Two positions in turn, release at each, normal unlock and blade retraction",
        variant=p["release_method"],
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
