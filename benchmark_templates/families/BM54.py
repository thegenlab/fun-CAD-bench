"""Reversible double-pawl ratchet wrench: repeated reciprocation in both directions, unloaded and with resistance. All values are frozen by the instance protocol; diagnostic examples do not represent family thresholds."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter(
        "selector_motion", "Actual coordinate type of the normal reverser operation", "1", choices=("rotation", "translation")
    ),
    Parameter("selector_forward_m", "Linear coordinate of the reverser for the first direction", "m"),
    Parameter("selector_reverse_m", "Linear coordinate of the reverser for the second direction", "m"),
    Parameter("selector_force_limit_n", "Upper limit of the normal reverser operation force", "N", minimum=0.000001),
    Parameter("selector_gain_n_m", "Reverser position gain", "N/m", minimum=0.000001),
    Parameter("selector_damping_n_s_m", "Reverser velocity damping", "N s/m", minimum=0),
    Parameter(
        "load_tolerance_nm", "Allowed deviation of the measured value of the specified load; frozen by the load and measurement protocol", "N m", minimum=0
    ),
    Parameter("phase_s", "Duration of one operation/observation phase; frozen per normal operation before the run", "s", minimum=0.01),
    Parameter("handle_stroke_rad", "Handle swing travel per stroke", "rad", minimum=0.001),
    Parameter("selector_forward_rad", "Reverser position for the first direction", "rad"),
    Parameter("selector_reverse_rad", "Reverser position for the second direction", "rad"),
    Parameter("resistance_nm", "Specified resistance torque applied to the wrench head", "N m", minimum=1e-06),
    Parameter("head_advance_rad", "Minimum head advance per working stroke", "rad", minimum=1e-06),
    Parameter("backlash_rad", "Allowed head back-off angle on the return stroke", "rad", minimum=0),
    Parameter("cycles", "Repeats per direction per load, integer, at least 2", "1", minimum=2),
    Parameter("handle_effort_limit", "Normal operation upper limit: wrench handle", "N m", minimum=1e-06),
    Parameter("handle_gain", "Position control gain: wrench handle", "N m/rad", minimum=1e-06),
    Parameter("handle_damping", "Velocity damping: wrench handle", "N m s/rad", minimum=0),
    Parameter("selector_effort_limit", "Normal operation upper limit: normal reverser", "N m", minimum=1e-06),
    Parameter("selector_gain", "Position control gain: normal reverser", "N m/rad", minimum=1e-06),
    Parameter("selector_damping", "Velocity damping: normal reverser", "N m s/rad", minimum=0),
)


def build(values):
    # A missing parameter raises an error immediately; the judge only binds objects and source observations and does not decide the pass threshold.
    mode = values.get("selector_motion")
    excluded = (
        {
            "selector_forward_rad",
            "selector_reverse_rad",
            "selector_effort_limit",
            "selector_gain",
            "selector_damping",
        }
        if mode == "translation"
        else {
            "selector_forward_m",
            "selector_reverse_m",
            "selector_force_limit_n",
            "selector_gain_n_m",
            "selector_damping_n_s_m",
        }
    )
    p = {item.name: item.resolve(values) for item in PARAMETERS if item.name not in excluded}
    linear = p["selector_motion"] == "translation"
    forward = p["selector_forward_m"] if linear else p["selector_forward_rad"]
    reverse = p["selector_reverse_m"] if linear else p["selector_reverse_rad"]
    t = p["phase_s"]
    if forward == reverse or p["backlash_rad"] >= p["head_advance_rad"]:
        raise ValueError("The reversing positions must differ, and the back-off tolerance must be smaller than the working advance")
    if p["load_tolerance_nm"] >= p["resistance_nm"]:
        raise ValueError("The load tolerance must be smaller than the specified positive load")

    def drive(port, start, end, target):
        # Finite-force position operation of the real input end; no desired trajectory is set for the output part.
        if port == "selector" and linear:
            return Action(
                port,
                start,
                end,
                "position",
                target,
                p["selector_force_limit_n"],
                gain=p["selector_gain_n_m"],
                damping=p["selector_damping_n_s_m"],
            )
        return Action(
            port,
            start,
            end,
            "position",
            target,
            p[port + "_effort_limit"],
            gain=p[port + "_gain"],
            damping=p[port + "_damping"],
        )

    def w(name, start, end):
        # Fixed numeric times are expanded into the DSL, and the common runner saves the actual samples at the boundaries.
        return f"window(signal('{name}'), {start}, {end})"

    if int(p["cycles"]) != p["cycles"]:
        raise ValueError("cycles must be an integer")
    ids = ("BM54-F01", "BM54-F03", "BM54-F06")
    actions, checks, a = [], [], 0.0
    for loaded in (False, True):
        for direction in (1, -1):
            task = ("BM54-F06",) if loaded else ("BM54-F01",) if direction == 1 else ("BM54-F03",)
            selector = forward if direction == 1 else reverse
            actions.append(drive("selector", a, a + t, selector))
            a += t
            for i in range(int(p["cycles"])):
                tag = f"{int(loaded)}_{direction}_{i}"
                actions += [
                    drive("handle", a, a + t, direction * p["handle_stroke_rad"]),
                    drive("handle", a + t, a + 2 * t, 0),
                ]
                if loaded:
                    actions.append(
                        Action(
                            "head_resistance",
                            a,
                            a + 2 * t,
                            "resistance",
                            p["resistance_nm"],
                            p["resistance_nm"],
                        )
                    )
                    checks.append(
                        Check(
                            "load_" + tag,
                            task,
                            f"mean({w('head.resistance_nm',a,a+t)}) >= {p['resistance_nm']-p['load_tolerance_nm']}",
                            "Confirm the load is actually applied; a binding declaration does not replace the load",
                        )
                    )
                checks += [
                    Check(
                        "advance_" + tag,
                        task,
                        f"{direction}*(last({w('head.angle_rad',a,a+t)})-first({w('head.angle_rad',a,a+t)})) >= {p['head_advance_rad']}",
                        "The working stroke actually drives the wrench head",
                    ),
                    Check(
                        "return_" + tag,
                        task,
                        f"max({direction}*(first({w('head.angle_rad',a+t,a+2*t)})-{w('head.angle_rad',a+t,a+2*t)})) <= {p['backlash_rad']}",
                        "The return stroke does not carry the wrench head back",
                    ),
                ]
                a += 2 * t
    return Template(
        "BM54",
        ids,
        ("handle.angle_rad",),
        (Trial("both_directions_unloaded_loaded", a, tuple(actions), tuple(checks)),),
        description=__doc__,
        variant=p["selector_motion"],
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
