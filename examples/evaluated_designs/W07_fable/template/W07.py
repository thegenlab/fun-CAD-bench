"""Reverse-lockable releasable reduction winch: loaded winding, release and reverse torque, controlled rope payout and re-engagement. All values are frozen by the instance protocol; diagnostic examples do not represent family thresholds."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter(
        "load_mode",
        "Real mass gravity or another specified external force load; applying gravity twice is forbidden",
        "1",
        default="external_force",
        choices=("gravity_mass", "external_force"),
    ),
    Parameter("load_tolerance_n", "Allowed deviation of the measured value of the specified load; frozen by the load and measurement protocol", "N", minimum=0),
    Parameter("phase_s", "Duration of one operation/observation phase; frozen per normal operation before the run", "s", minimum=0.01),
    Parameter("handle_turn_rad", "Target rotation angle of the normal rope-winding handle", "rad", minimum=1e-06),
    Parameter("release_open_rad", "Normal angle of the part that releases the reverse lock", "rad"),
    Parameter("release_closed_rad", "Re-engagement angle of the reverse lock", "rad"),
    Parameter("load_n", "Load gravity or an equivalent downward force", "N", minimum=1e-06),
    Parameter("reverse_nm", "Reverse torque applied to the drum when cranking stops", "N m", minimum=1e-06),
    Parameter("lift_min_m", "Minimum lift for the first and the re-winding", "m", minimum=1e-06),
    Parameter("hold_tol_m", "Allowed load slip/rope payout while the reverse lock holds", "m", minimum=0),
    Parameter("payout_min_m", "Minimum descent in the controlled rope payout", "m", minimum=1e-06),
    Parameter("payout_speed_max_m_s", "Upper bound of the rope payout speed", "m/s", minimum=1e-06),
    Parameter("ratio", "Design reduction ratio of input rotation angle to drum rotation angle", "1", minimum=1e-06),
    Parameter("ratio_tol_rad", "Tolerance of the difference between the input angle and the reduction ratio times the drum angle", "rad", minimum=0),
    Parameter("speed_ratio_tol_rad_s", "Tolerance of the difference between the input speed and the reduction ratio times the drum speed", "rad/s", minimum=0),
    Parameter("torque_gain_min", "Lowest relation of loaded steady-state drum torque to handle torque", "1", minimum=1e-06),
    Parameter("torque_gain_max", "Highest relation of loaded steady-state drum torque to handle torque", "1", minimum=1e-06),
    Parameter("handle_effort_limit", "Normal operation upper limit: real crank", "N m", minimum=1e-06),
    Parameter("handle_gain", "Position control gain: real crank", "N m/rad", minimum=1e-06),
    Parameter("handle_damping", "Velocity damping: real crank", "N m s/rad", minimum=0),
    Parameter("release_effort_limit", "Normal operation upper limit: normal reverse-lock release operation", "N m", minimum=1e-06),
    Parameter("release_gain", "Position control gain: normal reverse-lock release operation", "N m/rad", minimum=1e-06),
    Parameter("release_damping", "Velocity damping: normal reverse-lock release operation", "N m s/rad", minimum=0),
)


def build(values):
    # A missing parameter raises an error immediately; the judge only binds objects and source observations and does not decide the pass threshold.
    p = {item.name: item.resolve(values) for item in PARAMETERS}
    t = p["phase_s"]
    if p["torque_gain_max"] < p["torque_gain_min"] or p["hold_tol_m"] >= min(
        p["lift_min_m"], p["payout_min_m"]
    ):
        raise ValueError("The upper and lower bounds of the torque relation and the holding tolerance must be valid")
    if p["load_tolerance_n"] >= p["load_n"]:
        raise ValueError("The load tolerance must be smaller than the specified positive load")

    def drive(port, start, end, target):
        # Finite-force position operation of the real input end; no desired trajectory is set for the output part.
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

    ids = ("W07-F01", "W07-F04", "W07-F06")
    actions = (
        (Action("load", 0, 7 * t, "effort", -p["load_n"], p["load_n"]),)
        if p["load_mode"] == "external_force"
        else ()
    ) + (
        drive("handle", 0, t, p["handle_turn_rad"]),
        Action("drum_reverse", t, 2 * t, "effort", -p["reverse_nm"], p["reverse_nm"]),
        drive("release", 2 * t, 4 * t, p["release_open_rad"]),
        drive("handle", 2 * t, 4 * t, 0),
        drive("release", 4 * t, 5 * t, p["release_closed_rad"]),
        Action("drum_reverse", 4 * t, 5 * t, "effort", -p["reverse_nm"], p["reverse_nm"]),
        drive("handle", 5 * t, 6 * t, p["handle_turn_rad"]),
        Action("drum_reverse", 6 * t, 7 * t, "effort", -p["reverse_nm"], p["reverse_nm"]),
    )
    checks = [
        Check(
            "load",
            ("W07-F01",),
            f"mean({w('load.force_n',0,t)}) >= {p['load_n']-p['load_tolerance_n']}",
            "Real loaded lifting",
        ),
        Check(
            "angle_ratio",
            ("W07-F01",),
            f"abs((last({w('handle.angle_rad',0,t)})-first({w('handle.angle_rad',0,t)}))-{p['ratio']}*(last({w('drum.angle_rad',0,t)})-first({w('drum.angle_rad',0,t)}))) <= {p['ratio_tol_rad']}",
            "Real reduction relation between the input and the drum",
        ),
        Check(
            "speed_ratio",
            ("W07-F01",),
            f"rms({w('handle.speed_rad_s',0,t)}-{p['ratio']}*{w('drum.speed_rad_s',0,t)}) <= {p['speed_ratio_tol_rad_s']}",
            "Actual speed relation",
        ),
        Check(
            "torque_lower",
            ("W07-F01",),
            f"mean(abs({w('drum.torque_nm',0.25*t,0.75*t)})) >= {p['torque_gain_min']}*mean(abs({w('handle.torque_nm',0.25*t,0.75*t)}))",
            "Actual output torque meets the lower bound of reduction torque amplification",
        ),
        Check(
            "torque_upper",
            ("W07-F01",),
            f"mean(abs({w('drum.torque_nm',0.25*t,0.75*t)})) <= {p['torque_gain_max']}*mean(abs({w('handle.torque_nm',0.25*t,0.75*t)}))",
            "Actual output torque meets the protocol upper bound",
        ),
        Check(
            "released",
            ("W07-F06",),
            f"last({w('pawl.engaged',2*t,3*t)}) <= 0",
            "The reverse lock is actually released by normal operation",
        ),
        Check(
            "payout",
            ("W07-F06",),
            f"first({w('load.position_m',2*t,4*t)})-last({w('load.position_m',2*t,4*t)}) >= {p['payout_min_m']}",
            "The load descends in a controlled manner after release",
        ),
        Check(
            "payout_speed",
            ("W07-F06",),
            f"max(abs({w('load.speed_m_s',2*t,4*t)})) <= {p['payout_speed_max_m_s']}",
            "The rope payout speed is controlled",
        ),
    ]
    for i, (a, b) in enumerate(((0, t), (5 * t, 6 * t))):
        checks.append(
            Check(
                f"lift_{i}",
                ("W07-F01",) if i == 0 else ("W07-F06",),
                f"last({w('load.position_m',a,b)})-first({w('load.position_m',a,b)}) >= {p['lift_min_m']}",
                "Winds in again after the first lift or after re-engagement",
            )
        )
    for i, (a, b) in enumerate(((t, 2 * t), (4.25 * t, 5 * t), (6 * t, 7 * t))):
        task = ("W07-F04",) if i == 0 else ("W07-F06",)
        checks += [
            Check(
                f"hold_{i}",
                task,
                f"max(first({w('load.position_m',a,b)})-{w('load.position_m',a,b)}) <= {p['hold_tol_m']}",
                "With no crank input the load does not slip down under the reverse force",
            ),
            Check(
                f"rope_{i}",
                task,
                f"max({w('rope.payout_m',a,b)}-first({w('rope.payout_m',a,b)})) <= {p['hold_tol_m']}",
                "The rope does not pay out by itself",
            ),
            Check(f"pawl_{i}", task, f"min({w('pawl.engaged',a,b)}) >= 1", "The reverse lock engages through the source mechanism"),
        ]
    return Template(
        "W07",
        ids,
        (),
        (Trial("wind_hold_release_reengage", 7 * t, actions, tuple(checks)),),
        description=__doc__,
        variant=p["load_mode"],
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
