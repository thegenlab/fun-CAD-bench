"""BM01 Toolbox: fixed test procedure; physics stepping, recording and judgment are all handed to the common executor."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

# Parameters without default values must first be filled in and frozen by the protocol, and the adapter must not lower thresholds according to results.
PARAMETERS = (
    Parameter("phase_s", "Durations of the lid opening, pressing against the limit and lid closing phases", "s", minimum=0.0),
    Parameter("observe_s", "Duration is recorded after closing completes, and holding closed is not required by default", "s", minimum=0.0),
    Parameter("open_force_n", "Finite lid-opening force applied at the handle or the lid edge", "N", minimum=0.0),
    Parameter("close_force_n", "Operating force of the reverse lid closing", "N", minimum=0.0),
    Parameter("target_open_rad", "Required lid opening angle, relative to the initial closed angle", "rad", minimum=0.0),
    Parameter("angle_tolerance_rad", "Allowed deviation of the opening", "rad", minimum=0.0),
    Parameter("max_open_rad", "Maximum opening angle allowed by the limit", "rad", minimum=0.0),
    Parameter("close_tolerance_rad", "Error relative to the original position when closing completes", "rad", minimum=0.0),
    Parameter("min_stop_force_n", "Specified contact pressure required in the loaded limit phase", "N", minimum=0.0),
    Parameter("min_pin_overlap_m", "Minimum remaining axial engagement length of all hinge shafts", "m", minimum=0.0),
    Parameter("max_hinge_separation_m", "Maximum lateral separation of all hinge paired axes", "m", minimum=0.0),
    Parameter(
        "hold_after_release",
        "Closed-holding requirement only when explicitly added and reviewed",
        "1",
        choices=("disabled", "approved"),
        default="disabled",
    ),
)


def build(p):
    # The same opening and closing process checks both the limit and the retention against detachment, and an ideal fixed hinge cannot replace evidence of detachment prevention.
    t, end = p["phase_s"], 3 * p["phase_s"] + p["observe_s"]
    if t <= 0 or p["observe_s"] <= 0:
        raise ValueError("Phase durations must be positive")
    checks = [
        Check(
            "opening",
            ("BM01-F01",),
            f"max(abs(window(signal('lid.angle_rad'), {t}, {2*t})-first(signal('lid.angle_rad'))-{p['target_open_rad']})) <= {p['angle_tolerance_rad']}",
            "Required opening angle is reached when pressing against the limit",
        ),
        Check(
            "overtravel",
            ("BM01-F01",),
            f"max(signal('lid.angle_rad')-first(signal('lid.angle_rad'))) <= {p['max_open_rad']}",
            "The allowed opening angle is not exceeded during the whole process",
        ),
        Check(
            "stop_contact",
            ("BM01-F01",),
            f"min(window(signal('stop.force_n'), {t}, {2*t})) >= {p['min_stop_force_n']}",
            "Under the sustained normal lid-opening force, carried by the specified limit contact",
        ),
        Check(
            "closed_at_boundary",
            ("BM01-F03",),
            f"abs(first(window(signal('lid.angle_rad'), {3*t}, {3*t}))-first(signal('lid.angle_rad'))) <= {p['close_tolerance_rad']}",
            "Closing back is judged only at the boundary where the closing operation completes, without secretly adding release holding",
        ),
        Check(
            "pin_retention",
            ("BM01-F04",),
            f"min(signal('hinge.min_overlap_m')) >= {p['min_pin_overlap_m']}",
            "All shafts keep physical engagement throughout the whole process",
        ),
        Check(
            "lid_attachment",
            ("BM01-F04",),
            f"max(signal('hinge.max_separation_m')) <= {p['max_hinge_separation_m']}",
            "All hinges stay unseparated throughout the whole process",
        ),
    ]
    if p["hold_after_release"] == "approved":
        checks.append(
            Check(
                "optional_closed_hold",
                ("BM01-F03",),
                f"max(abs(window(signal('lid.angle_rad'), {3*t}, {end})-first(signal('lid.angle_rad')))) <= {p['close_tolerance_rad']}",
                "Requires release holding closed only after the protocol is explicitly added and reviewed",
            )
        )
    return Template(
        "BM01",
        ("BM01-F01", "BM01-F03", "BM01-F04"),
        ("lid.angle_rad", "stop.force_n", "hinge.min_overlap_m", "hinge.max_separation_m"),
        (
            Trial(
                "open_stop_close",
                end,
                (
                    Action("lid_handle", 0, 2 * t, "effort", p["open_force_n"], p["open_force_n"]),
                    Action(
                        "lid_handle",
                        2 * t,
                        3 * t,
                        "effort",
                        -p["close_force_n"],
                        p["close_force_n"],
                    ),
                ),
                tuple(checks),
                description="Open at the original operating point, press against the limit, and close back; observe retention against detachment throughout the whole process",
                sample_times=(t, 2 * t, 3 * t, end),
            ),
        ),
        description="Complete opening and closing of the toolbox; holding closed is not a requirement of the original task by default",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
