"""BM13 One-way screwdriver: fixed test procedure; physical stepping, recording and judging are all handled by the common executor."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

# Parameters without default values must first be filled in and frozen by the protocol, and the adapter must not lower thresholds according to results.
PARAMETERS = (
    Parameter("phase_s", "Duration of each forward or reverse turn of the handle", "s", minimum=0.0),
    Parameter("repeats", "Number of consecutive reciprocations of the same mechanism", "1", minimum=2.0),
    Parameter("handle_speed_rad_s", "Handle reciprocating speed magnitude", "rad/s", minimum=0.0),
    Parameter("handle_torque_nm", "Upper limit of the manual handle torque", "N m", minimum=0.0),
    Parameter("gain", "Handle speed control gain", "N m s/rad", minimum=0.0),
    Parameter("resistance_nm", "Specified resisting torque on the bit in the reverse direction", "N m", minimum=0.0),
    Parameter("min_advance_rad", "Required net forward angle of the bit in each forward turn segment", "rad", minimum=0.0),
    Parameter("max_backslide_rad", "Allowed backward clearance of the bit during the handle return segment", "rad", minimum=0.0),
)


def build(p):
    t, n = p["phase_s"], int(p["repeats"])
    if t <= 0 or n != p["repeats"] or n < 2:
        raise ValueError("the reciprocation must be at least two consecutive rounds")
    trials = []
    for loaded in (False, True):
        acts, checks = [], []
        task = "BM13-F04" if loaded else "BM13-F01"
        for i in range(n):
            a = 2 * i * t
            b = a + t
            c = a + 2 * t
            acts += [
                Action(
                    "handle",
                    a,
                    b,
                    "speed",
                    p["handle_speed_rad_s"],
                    p["handle_torque_nm"],
                    gain=p["gain"],
                ),
                Action(
                    "handle",
                    b,
                    c,
                    "speed",
                    -p["handle_speed_rad_s"],
                    p["handle_torque_nm"],
                    gain=p["gain"],
                ),
            ]
            checks += [
                Check(
                    f"advance_{i}",
                    (task,),
                    f"first(window(signal('bit.angle_rad'),{b},{b}))-first(window(signal('bit.angle_rad'),{a},{a})) >= {p['min_advance_rad']}",
                    "The bit actually advances in every forward turn",
                ),
                Check(
                    f"no_return_drive_{i}",
                    (task,),
                    f"first(window(signal('bit.angle_rad'),{b},{b}))-min(window(signal('bit.angle_rad'),{b},{c})) <= {p['max_backslide_rad']}",
                    "The bit is not carried back while the handle is turned in reverse; observe the worst-case backward motion over the whole window",
                ),
                Check(
                    f"handle_reversed_{i}",
                    (task,),
                    f"first(window(signal('handle.angle_rad'),{b},{b}))-first(window(signal('handle.angle_rad'),{c},{c})) > 0",
                    "The handle is actually returned in reverse; not returning the handle cannot pass as a ratchet",
                ),
            ]
        if loaded:
            acts.append(
                Action("bit_load", 0, 2 * n * t, "effort", p["resistance_nm"], p["resistance_nm"])
            )
        trials.append(
            Trial(
                "loaded_ratchet" if loaded else "normal_ratchet",
                2 * n * t,
                tuple(acts),
                tuple(checks),
                sample_times=tuple(i * t for i in range(2 * n + 1)),
            )
        )
    return Template(
        "BM13",
        ("BM13-F01", "BM13-F04"),
        ("bit.angle_rad", "handle.angle_rad"),
        tuple(trials),
        description="Round by round verification, under normal and specified resistance, that the bit advances and is not carried back on handle return",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
