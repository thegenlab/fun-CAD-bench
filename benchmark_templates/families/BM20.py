# Fix the original problem operation and criteria; the common runner advances and records the real physics, and the binding cannot choose to delete tasks.
from math import pi
from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter(
        "cycle_mode",
        "Normal operation is to release first and then reinstall, or extend to load balls and then return to release",
        "1",
        choices=("release_then_refill", "fill_then_return_release"),
        default="release_then_refill",
    ),
    Parameter("phase_s", "Fixed action/pause duration", "s", minimum=0.001),
    Parameter(
        "release_m", "Source travel of the slider to the working position: the release position for the release type, the ball-loading position for the reciprocating type", "m", minimum=1e-06
    ),
    Parameter("force_n", "Upper limit of operating force", "N", minimum=0.001),
    Parameter("gain", "Slider position gain", "N/m", minimum=0.001),
    Parameter("damping", "Slider input damping", "N s/m", minimum=0.0),
    Parameter("return_tol_m", "Tolerance for returning to the ball-loading position", "m", minimum=0.0),
    Parameter("initial_balls", "Source initial number of loaded balls, at least nine", "count", minimum=9),
    Parameter(
        "penetration_limit_m",
        "Reported balls–Upper limit of the local numerical depth of real wall contact; does not alone prove a full wall-penetration review",
        "m",
        minimum=0.0,
    ),
    Parameter("normal_g", "Reference gravity magnitude", "m/s2", minimum=0.001),
    Parameter("low_g", "Low gravity magnitude", "m/s2", minimum=0.001),
)


def build(p):
    if not 0 < p["low_g"] < p["normal_g"]:
        raise ValueError("Low gravity must be smaller than the baseline gravity of the same run")
    if int(p["initial_balls"]) != p["initial_balls"]:
        raise ValueError("The ball count must be an integer")
    cycle_mode = p.get("cycle_mode", "release_then_refill")
    if cycle_mode not in ("release_then_refill", "fill_then_return_release"):
        raise ValueError("Unknown ball dispensing action mode")
    fill_first = cycle_mode == "fill_then_return_release"
    t = p["phase_s"]
    tasks = ("BM20-F01", "BM20-F02", "BM20-E01")
    trials = []
    for environment, g in [("normal", p["normal_g"]), ("low", p["low_g"])]:
        ids = ("BM20-F01", "BM20-F02") if environment == "normal" else ("BM20-E01",)
        actions = []
        checks = [
            Check(
                "initial_no_leak",
                ids,
                f"max(window(signal('balls.received_count'), 0, {t})) == 0",
                "No ball leaks while at rest after loading the balls",
            ),
            Check(
                "count_conservation",
                ids,
                f"max(abs(signal('balls.total_count')-{p['initial_balls']})) == 0",
                "Counted by unique ball identity, total count constant",
            ),
            Check(
                "no_lost_ball",
                ids,
                "max(signal('balls.outside_count')) == 0",
                "Measured: no ball leaves the source total envelope; full container/channel ownership is verified separately from physical evidence",
            ),
            Check(
                "no_wall_crossing",
                ids,
                f"max(signal('balls.wall_penetration_m')) <= {p['penetration_limit_m']}",
                "Measured reported balls–Local depth of wall contact; a full real wall-crossing review cannot be replaced by this",
            ),
        ]
        for i in range(3):
            a = (1 + 4 * i) * t
            chamber_at = a + 2 * t if fill_first else a
            receive_at = a + 3 * t if fill_first else a + t
            receive_end = a + 4 * t if fill_first else a + 2 * t
            # Reuse the existing receiving completion deadline; do not extend any action or the total duration because a trial run failed.
            hold_at = receive_end
            # In the next loading phase of the reciprocating release source there should still be no extra balls; the stable window lasts until the next real start of release.
            # The last deadline already equals the total duration, so only the deadline reading can be verified, and an extra hold period must not be falsely claimed.
            hold_end = min(13 * t, a + 6 * t) if fill_first else a + 4 * t
            actions += [
                Action(
                    "slider",
                    a,
                    a + t,
                    "position",
                    p["release_m"],
                    p["force_n"],
                    gain=p["gain"],
                    damping=p["damping"],
                ),
                Action(
                    "slider",
                    a + 2 * t,
                    a + 3 * t,
                    "position",
                    0,
                    p["force_n"],
                    gain=p["gain"],
                    damping=p["damping"],
                ),
            ]
            checks += [
                Check(
                    f"load_three_{i}",
                    ids,
                    f"first(window(signal('balls.chamber_count'), {chamber_at}, {chamber_at})) == 3",
                    "Exactly three balls in the loading chamber before release",
                ),
                Check(
                    f"receive_{i}",
                    ids,
                    f"last(window(signal('balls.received_count'), {receive_at}, {receive_end})) == {3*(i+1)}",
                    "The receiving area accumulates to 3/6/9",
                ),
                Check(
                    f"release_no_extra_{i}",
                    ids,
                    f"max(window(signal('balls.received_count'), {a}, {receive_end})) <= {3*(i+1)}",
                    "During the action and the saving period the accumulated dose must not be exceeded; it must not leak more first and then be masked by the final reading",
                ),
                Check(
                    f"pause_no_leak_{i}",
                    ids,
                    f"max(abs(window(signal('balls.received_count'), {hold_at}, {hold_end})-{3*(i+1)})) == 0",
                    "No further ball leakage from the end of receiving until the next release; the last round is checked at the original total duration deadline",
                ),
                Check(
                    f"returned_{i}",
                    ids,
                    f"abs(last(window(signal('slider.position_m'), {a+3*t}, {a+4*t}))) <= {p['return_tol_m']}",
                    "Returns to the loading position each time",
                ),
            ]
        trials.append(
            Trial(
                environment,
                13 * t,
                tuple(actions),
                tuple(checks),
                "Keep the same frame and support conditions; balls, friction, mass and operation do not change with gravity",
                gravity=g,
            )
        )
    return Template(
        "BM20",
        tasks,
        (
            "balls.received_count",
            "balls.total_count",
            "balls.outside_count",
            "balls.wall_penetration_m",
            "balls.chamber_count",
            "slider.position_m",
        ),
        tuple(trials),
        description="Quantitative three balls, three times in a row; low-gravity independent result, does not change the original problem score",
        variant=cycle_mode,
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
