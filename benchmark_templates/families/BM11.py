"""BM11 Click ballpoint pen: fixed test procedure; physical stepping, recording and judging are all handled by the common executor."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

# Parameters without default values must first be filled in and frozen by the protocol, and the adapter must not lower thresholds according to results.
PARAMETERS = (
    Parameter("press_s", "Duration of one press", "s", minimum=0.0),
    Parameter("release_s", "Length of the hold observation after each release", "s", minimum=0.0),
    Parameter("settle_s", "Short rebound time after release", "s", minimum=0.0),
    Parameter("button_force_n", "Normal button press force", "N", minimum=0.0),
    Parameter("min_extended_m", "Required tip exposed length in the extended state", "m", minimum=0.0),
    Parameter("max_retracted_m", "Outermost tip coordinate allowed in the retracted state; inside the shell it should be no greater than zero", "m"),
)


def build(p):
    a, b, s = p["press_s"], p["release_s"], p["settle_s"]
    if a <= 0 or not 0 < s < b:
        raise ValueError("The press and release durations must retain an actual release window")
    acts, checks, bounds = [], [], []
    # The original task specifies two extend-retract rounds, fixed at four complete presses; the binding is not allowed to delete one.
    for i in range(4):
        start = i * (a + b)
        off = start + a
        end = off + b
        acts.append(
            Action("button", start, off, "effort", p["button_force_n"], p["button_force_n"])
        )
        bounds += [off, off + s, end]
        expression = (
            f"min(window(signal('tip.outside_m'),{off+s},{end})) >= {p['min_extended_m']}"
            if i % 2 == 0
            else f"max(window(signal('tip.outside_m'),{off+s},{end})) <= {p['max_retracted_m']}"
        )
        checks += [Check(f"state_{i}", ("BM11-F01",), expression, "After release it stays extended or retracted in the fixed order")]
    return Template(
        "BM11",
        ("BM11-F01",),
        ("tip.outside_m", "button.position_m"),
        (
            Trial(
                "two_complete_toggle_rounds",
                4 * (a + b),
                tuple(acts),
                tuple(checks),
                sample_times=tuple(bounds),
            ),
        ),
        description="The same pen is pressed and released four times in a row, verifying the two-round state switching",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
