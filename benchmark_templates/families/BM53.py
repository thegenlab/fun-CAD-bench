"""Spring latch-bolt door handle lock: repeated door opening, release, bevel-assisted closing and re-latching. All values are frozen by the instance protocol; diagnostic examples do not represent family thresholds."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter(
        "door_motion", "Actual coordinate type of the normal door closing motion", "1", choices=("rotation", "translation")
    ),
    Parameter("door_open_m", "Open position of the linear door carrier, source joint zero", "m"),
    Parameter("door_closed_m", "Closed position of the linear door carrier, source joint zero", "m"),
    Parameter("door_tol_m", "In-position tolerance of the linear door", "m", minimum=0),
    Parameter("door_force_limit_n", "Upper limit of the normal linear door pushing force", "N", minimum=0.000001),
    Parameter("door_gain_n_m", "Normal linear door pushing position gain", "N/m", minimum=0.000001),
    Parameter("door_damping_n_s_m", "Normal linear door pushing velocity damping", "N s/m", minimum=0),
    Parameter("phase_s", "Duration of one operation/observation phase; frozen per normal operation before the run", "s", minimum=0.01),
    Parameter("handle_open_rad", "Handle unlocking angle", "rad"),
    Parameter("door_open_rad", "Door opening target angle", "rad", minimum=0.001),
    Parameter("latch_retract_m", "Upper bound of latch bolt retraction; measured relative to the door body, extension positive", "m"),
    Parameter("latch_extend_m", "Lower bound of natural latch bolt extension", "m", minimum=1e-06),
    Parameter("door_tol_rad", "Allowed error of the door open/closed position", "rad", minimum=0),
    Parameter("cycles", "Number of repeated full open/close cycles, integer, at least 2", "1", minimum=2),
    Parameter("handle_effort_limit", "Normal operation upper limit: door handle", "N m", minimum=1e-06),
    Parameter("handle_gain", "Position control gain: door handle", "N m/rad", minimum=1e-06),
    Parameter("handle_damping", "Velocity damping: door handle", "N m s/rad", minimum=0),
    Parameter("door_effort_limit", "Normal operation upper limit: normal sliding door operation", "N m", minimum=1e-06),
    Parameter("door_gain", "Position control gain: normal sliding door operation", "N m/rad", minimum=1e-06),
    Parameter("door_damping", "Velocity damping: normal sliding door operation", "N m s/rad", minimum=0),
)


def build(values):
    # A missing parameter raises an error immediately; the judge only binds objects and source observations and does not decide the pass threshold.
    mode = values.get("door_motion")
    excluded = (
        {"door_open_rad", "door_tol_rad", "door_effort_limit", "door_gain", "door_damping"}
        if mode == "translation"
        else {
            "door_open_m",
            "door_closed_m",
            "door_tol_m",
            "door_force_limit_n",
            "door_gain_n_m",
            "door_damping_n_s_m",
        }
    )
    p = {item.name: item.resolve(values) for item in PARAMETERS if item.name not in excluded}
    linear = p["door_motion"] == "translation"
    door_open = p["door_open_m"] if linear else p["door_open_rad"]
    door_closed = p["door_closed_m"] if linear else 0.0
    door_tol = p["door_tol_m"] if linear else p["door_tol_rad"]
    door_signal = "door.position_m" if linear else "door.angle_rad"
    t = p["phase_s"]
    if p["latch_extend_m"] <= p["latch_retract_m"] or door_tol >= abs(door_open - door_closed):
        raise ValueError("The bolt extension and retraction thresholds must be separate, and the door-opening tolerance must not cover the full opening angle")

    def drive(port, start, end, target):
        # Finite-force position operation of the real input end; no desired trajectory is set for the output part.
        if port == "door" and linear:
            return Action(
                port,
                start,
                end,
                "position",
                target,
                p["door_force_limit_n"],
                gain=p["door_gain_n_m"],
                damping=p["door_damping_n_s_m"],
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
    ids = ("BM53-F01",)
    actions, checks = [drive("door", 0, t, door_closed)], [
        Check(
            "initial_close",
            ids,
            f"abs(last({w(door_signal,0,t)})-{door_closed}) <= {door_tol}",
            "First close the original door carrier in normal operation, then start the full open/close cycles",
        )
    ]
    for i in range(int(p["cycles"])):
        a = t + 5 * i * t
        # Open the door after unlocking, remove the handle operation so the spring extends the bolt, then close the door and remove the manual input on the door.
        actions += [
            drive("handle", a, a + 2 * t, p["handle_open_rad"]),
            drive("door", a + t, a + 3 * t, door_open),
            drive("door", a + 3 * t, a + 4 * t, door_closed),
        ]
        checks += [
            Check(
                f"retract_{i}",
                ids,
                f"last({w('latch.position_m',a,a+t)}) <= {p['latch_retract_m']}",
                "Turning the handle first retracts the latch bolt",
            ),
            Check(
                f"open_{i}",
                ids,
                f"abs(last({w(door_signal,a+t,a+2*t)})-{door_open}) <= {door_tol}",
                "Door actually opens after the latch bolt retracts",
            ),
            Check(
                f"spring_extend_{i}",
                ids,
                f"last({w('latch.position_m',a+2*t,a+3*t)}) >= {p['latch_extend_m']}",
                "Extends naturally after the handle input is removed",
            ),
            Check(
                f"strike_contact_{i}",
                ids,
                f"max({w('strike.contact_force_n',a+3*t,a+4*t)}) > 0",
                "Door closing bevel contacts the real strike plate",
            ),
            Check(
                f"close_retract_{i}",
                ids,
                f"min({w('latch.position_m',a+3*t,a+4*t)}) <= {p['latch_retract_m']}",
                "Bevel contact presses the latch bolt back",
            ),
            Check(
                f"closed_{i}",
                ids,
                f"abs(last({w(door_signal,a+4*t,a+5*t)})-{door_closed}) <= {door_tol}",
                "Door reaches the closed position",
            ),
            Check(
                f"relocked_{i}",
                ids,
                f"last({w('strike.engagement_m',a+4*t,a+5*t)}) > 0",
                "After release the latch bolt springs into the strike plate and locks again",
            ),
        ]
    return Template(
        "BM53",
        ids,
        (),
        (Trial("repeated_open_close", (1 + 5 * p["cycles"]) * t, tuple(actions), tuple(checks)),),
        description=__doc__,
        variant=p["door_motion"],
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
