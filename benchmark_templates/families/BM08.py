"""BM08 Foot-pedal trash can: fixed test procedure; physical stepping, recording and judging are all handled by the common executor."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

# Parameters without default values must first be filled in and frozen by the protocol, and the adapter must not lower thresholds according to results.
PARAMETERS = (
    Parameter("press_s", "Duration of each pedal press", "s", minimum=0.0),
    Parameter("release_s", "Duration of observing the natural return after each foot release", "s", minimum=0.0),
    Parameter("settle_s", "Time for the opening to be established after pressing", "s", minimum=0.0),
    Parameter("repeats", "Number of consecutive press-release cycles", "1", minimum=2.0),
    Parameter("pedal_force_n", "Finite force for normal pedaling", "N", minimum=0.0),
    Parameter("min_open_rad", "Minimum usable lid opening angle required while pressed", "rad", minimum=0.0),
    Parameter("close_tolerance_rad", "Lid closing error at the end of foot release", "rad", minimum=0.0),
    Parameter("pedal_return_tolerance_m", "Return error of the pedal relative to its initial position", "m", minimum=0.0),
)


def build(p):
    a, b, s, n = p["press_s"], p["release_s"], p["settle_s"], int(p["repeats"])
    if not 0 < s < a or b <= 0 or n != p["repeats"] or n < 2:
        raise ValueError("invalid duration and repeat count")
    acts, checks, bounds = [], [], []
    for i in range(n):
        start = i * (a + b)
        released = start + a
        end = released + b
        acts.append(
            Action("pedal", start, released, "effort", p["pedal_force_n"], p["pedal_force_n"])
        )
        bounds += [start + s, released, end]
        checks += [
            Check(
                f"held_open_{i}",
                ("BM08-F01",),
                f"min(window(signal('lid.angle_rad'),{start+s},{released})) >= {p['min_open_rad']}",
                "Opens sufficiently throughout the press, not just passing through momentarily",
            ),
            Check(
                f"closed_{i}",
                ("BM08-F04",),
                f"abs(first(window(signal('lid.angle_rad'),{end},{end}))) <= {p['close_tolerance_rad']}",
                "Closes by itself after all foot inputs are removed",
            ),
            Check(
                f"pedal_return_{i}",
                ("BM08-F04",),
                f"abs(first(window(signal('pedal.position_m'),{end},{end}))-first(signal('pedal.position_m'))) <= {p['pedal_return_tolerance_m']}",
                "The pedal returns by itself to the same original position every time",
            ),
        ]
    return Template(
        "BM08",
        ("BM08-F01", "BM08-F04"),
        ("lid.angle_rad", "pedal.position_m"),
        (
            Trial(
                "repeated_press_release",
                n * (a + b),
                tuple(acts),
                tuple(checks),
                sample_times=tuple(bounds),
            ),
        ),
        description="The same mechanism is pressed and released repeatedly; releasing does not clear source elasticity, gravity or contact",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
