"""BM12 Nail clipper: fixed test procedure; physical stepping, recording and judging are all handled by the common executor."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

# Parameters without default values must first be filled in and frozen by the protocol, and the adapter must not lower thresholds according to results.
PARAMETERS = (
    Parameter("press_s", "Duration of the normal lever press", "s", minimum=0.0),
    Parameter("release_s", "Time for natural opening after each release", "s", minimum=0.0),
    Parameter("repeats", "Number of consecutive press-release cycles", "1", minimum=2.0),
    Parameter("press_force_n", "Maximum press force on the normal lever", "N", minimum=0.0),
    Parameter("closed_gap_m", "Required maximum blade edge spacing after closing", "m", minimum=0.0),
    Parameter("open_gap_m", "Minimum blade edge spacing required to recover after release", "m", minimum=0.0),
)


def build(p):
    a, b, n = p["press_s"], p["release_s"], int(p["repeats"])
    if min(a, b) <= 0 or n != p["repeats"] or n < 2:
        raise ValueError("Must press multiple times in a row and retain the release duration")
    if p["open_gap_m"] <= p["closed_gap_m"]:
        raise ValueError("the opening clearance must be greater than the closing clearance")
    acts, checks, bounds = [], [], []
    for i in range(n):
        start = i * (a + b)
        off = start + a
        end = off + b
        acts.append(Action("lever", start, off, "effort", p["press_force_n"], p["press_force_n"]))
        bounds += [off, end]
        checks += [
            Check(
                f"close_{i}",
                ("BM12-F01",),
                f"first(window(signal('blade.gap_m'),{off},{off})) <= {p['closed_gap_m']}",
                "The blade edges close to the required spacing under each finite press force",
            ),
            Check(
                f"reopen_{i}",
                ("BM12-F01",),
                f"first(window(signal('blade.gap_m'),{end},{end})) >= {p['open_gap_m']}",
                "After the human hand input is removed, it opens by itself through the original elasticity",
            ),
        ]
    return Template(
        "BM12",
        ("BM12-F01",),
        ("blade.gap_m",),
        (
            Trial(
                "repeated_press_release",
                n * (a + b),
                tuple(acts),
                tuple(checks),
                sample_times=tuple(bounds),
            ),
        ),
        description="Check blade edge closing and the rebound after release; cutting material is not within this simulation template",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
