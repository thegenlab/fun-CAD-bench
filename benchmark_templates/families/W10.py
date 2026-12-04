"""Lifting and tilting workbench: full lift range, tilt angle range, locking under load, and recheck after unlock and readjustment. All values are frozen by the instance protocol; diagnostic examples do not represent family thresholds."""

from benchmark_templates.runtime import (
    Parameter,
    Action,
    Check,
    Trial,
    Template,
    run_cli,
)

PARAMETERS = (
    Parameter(
        "lift_motion",
        "Real lift operation input type",
        "1",
        choices=("linear", "rotation"),
        default="linear",
    ),
    Parameter(
        "lock_layout",
        "One master lock or two independent locks",
        "1",
        choices=("single", "split"),
        default="single",
    ),
    Parameter(
        "adjustment_order",
        "Adjust both at the same time according to the source operation description, or first hold the tabletop level and then lift and adjust the angle",
        "1",
        choices=("simultaneous", "level_lift_tilt"),
        default="simultaneous",
    ),
    Parameter("lift_low_input_rad", "Real handwheel angle for lowering to the low position", "rad"),
    Parameter("lift_high_input_rad", "Real handwheel angle for raising to the high position", "rad"),
    Parameter("lift_torque_limit_nm", "Normal torque upper limit of the lift handwheel", "N m", minimum=1e-6),
    Parameter("lift_gain_nm_rad", "Position gain of the lift handwheel", "N m/rad", minimum=1e-6),
    Parameter("lift_damping_nm_s_rad", "Velocity damping of the lift handwheel", "N m s/rad", minimum=0),
    Parameter("tilt_level_input_rad", "Normal tilt operation angle for holding the tabletop level", "rad"),
    Parameter("tilt_level_rad", "Specified level tilt angle reading when measuring the lift height", "rad"),
    Parameter("lift_lock_on_rad", "Locked angle of the lift lock", "rad"),
    Parameter("lift_lock_off_rad", "Unlocked angle of the lift lock", "rad"),
    Parameter("lift_lock_effort_limit", "Normal operation torque upper limit of the lift lock", "N m", minimum=1e-06),
    Parameter("lift_lock_gain", "Position control gain of the lift lock", "N m/rad", minimum=1e-06),
    Parameter("lift_lock_damping", "Velocity damping of the lift lock", "N m s/rad", minimum=0),
    Parameter("tilt_lock_on_rad", "Locked angle of the tilt lock", "rad"),
    Parameter("tilt_lock_off_rad", "Unlocked angle of the tilt lock", "rad"),
    Parameter("tilt_lock_effort_limit", "Normal operation torque upper limit of the tilt lock", "N m", minimum=1e-06),
    Parameter("tilt_lock_gain", "Position control gain of the tilt lock", "N m/rad", minimum=1e-06),
    Parameter("tilt_lock_damping", "Velocity damping of the tilt lock", "N m s/rad", minimum=0),
    Parameter(
        "load_tolerance_n",
        "Allowed deviation of the measured value of the specified load; frozen by the load and measurement protocol",
        "N",
        minimum=0,
    ),
    Parameter("tilt_low_input_rad", "Target angle of the normally operated part when adjusting to the minimum tilt angle", "rad"),
    Parameter("tilt_high_input_rad", "Target angle of the normally operated part when adjusting to the maximum tilt angle", "rad"),
    Parameter("lift_low_input_m", "Target displacement of the normally operated part when lowering to the lowest position", "m"),
    Parameter(
        "lift_high_input_m", "Target displacement of the normally operated part when raising to the highest position; it must not be bound to the tabletop", "m"
    ),
    Parameter(
        "phase_s", "Duration of one operation/observation phase; frozen per normal operation before the run", "s", minimum=0.01
    ),
    Parameter("height_low_m", "Lowest target lift height, frame reference", "m"),
    Parameter("height_high_m", "Highest target lift height", "m"),
    Parameter("tilt_low_rad", "Lower limit of the tilt angle range", "rad"),
    Parameter("tilt_high_rad", "Upper limit of the tilt angle range", "rad"),
    Parameter("height_tol_m", "Tolerance for height in-position and lock drift", "m", minimum=0),
    Parameter("tilt_tol_rad", "Tolerance for tilt angle in-position and lock drift", "rad", minimum=0),
    Parameter("lock_on_rad", "Real coordinate of the locking operation part", "rad"),
    Parameter("lock_off_rad", "Real coordinate of the unlocking operation", "rad"),
    Parameter("payload_n", "Specified downward load applied after locking", "N", minimum=1e-06),
    Parameter(
        "lift_effort_limit",
        "Normal operation upper limit: normal lift operation; the coordinate should be the actual source input displacement",
        "N",
        minimum=1e-06,
    ),
    Parameter(
        "lift_gain",
        "Position control gain: normal lift operation; the coordinate should be the actual source input displacement",
        "N/m",
        minimum=1e-06,
    ),
    Parameter(
        "lift_damping",
        "Velocity damping: normal lift operation; the coordinate should be the actual source input displacement",
        "N s/m",
        minimum=0,
    ),
    Parameter("tilt_effort_limit", "Normal operation upper limit: normal tilt operation", "N m", minimum=1e-06),
    Parameter("tilt_gain", "Position control gain: normal tilt operation", "N m/rad", minimum=1e-06),
    Parameter("tilt_damping", "Velocity damping: normal tilt operation", "N m s/rad", minimum=0),
    Parameter("lock_effort_limit", "Normal operation upper limit: real locking part", "N m", minimum=1e-06),
    Parameter("lock_gain", "Position control gain: real locking part", "N m/rad", minimum=1e-06),
    Parameter("lock_damping", "Velocity damping: real locking part", "N m s/rad", minimum=0),
)


def build(values):
    # A missing parameter raises an error immediately; the judge only binds objects and source observations and does not decide the pass threshold.
    modes = {item.name: item.resolve(values) for item in PARAMETERS[:3]}
    linear = {
        "lift_low_input_m",
        "lift_high_input_m",
        "lift_effort_limit",
        "lift_gain",
        "lift_damping",
    }
    rotary = {
        "lift_low_input_rad",
        "lift_high_input_rad",
        "lift_torque_limit_nm",
        "lift_gain_nm_rad",
        "lift_damping_nm_s_rad",
    }
    single = {
        "lock_on_rad",
        "lock_off_rad",
        "lock_effort_limit",
        "lock_gain",
        "lock_damping",
    }
    split = {
        f"{name}_{field}"
        for name in ("lift_lock", "tilt_lock")
        for field in ("on_rad", "off_rad", "effort_limit", "gain", "damping")
    }
    unused = (linear if modes["lift_motion"] == "rotation" else rotary) | (
        single if modes["lock_layout"] == "split" else split
    )
    if modes["adjustment_order"] == "simultaneous":
        unused |= {"tilt_level_input_rad", "tilt_level_rad"}
    p = {
        item.name: item.resolve(values)
        for item in PARAMETERS
        if item.name not in unused
    }
    t = p["phase_s"]
    if (
        2 * p["height_tol_m"] >= p["height_high_m"] - p["height_low_m"]
        or 2 * p["tilt_tol_rad"] >= p["tilt_high_rad"] - p["tilt_low_rad"]
    ):
        raise ValueError("The in-position tolerance must not cover the entire height or angle range")
    if p["load_tolerance_n"] >= p["payload_n"]:
        raise ValueError("The load tolerance must be smaller than the specified positive load")

    def drive(port, start, end, target):
        # Finite-force position operation of the real input end; no desired trajectory is set for the output part.
        if port == "lift" and p["lift_motion"] == "rotation":
            return Action(
                port,
                start,
                end,
                "position",
                target,
                p["lift_torque_limit_nm"],
                gain=p["lift_gain_nm_rad"],
                damping=p["lift_damping_nm_s_rad"],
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

    if (
        p["height_high_m"] <= p["height_low_m"]
        or p["tilt_high_rad"] <= p["tilt_low_rad"]
    ):
        raise ValueError("The height and tilt angle ranges must have positive width")
    ids = ("W10-F01", "W10-F04", "W10-F06")
    actions, checks = [], []
    sequential = p["adjustment_order"] == "level_lift_tilt"
    period = 6 * t if sequential else 4 * t
    locks = ("lift_lock", "tilt_lock") if p["lock_layout"] == "split" else ("lock",)
    for port in locks:
        if p[port + "_on_rad"] == p[port + "_off_rad"]:
            raise ValueError("The lock and unlock operation coordinates must be different")
    for i, (height, angle) in enumerate(
        (
            (p["height_high_m"], p["tilt_high_rad"]),
            (p["height_low_m"], p["tilt_low_rad"]),
        )
    ):
        a = i * period
        height_start, height_end = (a + t, a + 2 * t) if sequential else (a, a + t)
        tilt_start, tilt_end = (a + 2 * t, a + 3 * t) if sequential else (a, a + t)
        lock_start = tilt_end
        load_start, load_end = lock_start + t, lock_start + 2 * t
        unlock_end = load_end + t
        input_unit = "rad" if p["lift_motion"] == "rotation" else "m"
        lift_target = p[f"lift_{'high' if i == 0 else 'low'}_input_{input_unit}"]
        # Some workbenches require holding the tabletop level before measuring height. Holding it level still operates only the original handle and does not force the tabletop pose.
        if sequential:
            actions.append(drive("tilt", a, height_end, p["tilt_level_input_rad"]))
            checks.append(
                Check(
                    f"level_for_height_{i}",
                    ("W10-F01",),
                    f"abs(last({w('table.tilt_rad',height_start,height_end)})-{p['tilt_level_rad']}) <= {p['tilt_tol_rad']}",
                    "Measure the lift height in the level state as specified by this source",
                )
            )
        actions.extend(
            (
                drive("lift", height_start, height_end, lift_target),
                drive(
                    "tilt",
                    tilt_start,
                    tilt_end,
                    p["tilt_high_input_rad"] if i == 0 else p["tilt_low_input_rad"],
                ),
            )
        )
        for port in locks:
            actions.append(drive(port, lock_start, load_start, p[port + "_on_rad"]))
        actions.append(
            Action(
                "table_payload",
                load_start,
                load_end,
                "effort",
                -p["payload_n"],
                p["payload_n"],
            )
        )
        for port in locks:
            actions.append(drive(port, load_end, unlock_end, p[port + "_off_rad"]))
        checks += [
            Check(
                f"height_{i}",
                ("W10-F01",),
                f"abs(last({w('table.height_m',height_start,height_end)})-{height}) <= {p['height_tol_m']}",
                "Raise/lower to the protocol height",
            ),
            Check(
                f"tilt_{i}",
                ("W10-F04",),
                f"abs(last({w('table.tilt_rad',tilt_start,tilt_end)})-{angle}) <= {p['tilt_tol_rad']}",
                "Reach the specified angle boundary",
            ),
            Check(
                f"locked_{i}",
                ("W10-F06",),
                f"min({w('lock.engaged',load_start,load_end)}) >= 1",
                "Actually locked during the load phase, operating end released",
            ),
            Check(
                f"payload_{i}",
                ("W10-F06",),
                f"mean({w('table.load_n',load_start+.25*t,load_start+.75*t)}) >= {p['payload_n']-p['load_tolerance_n']}",
                "After locking, truly bears the specified load",
            ),
            Check(
                f"height_hold_{i}",
                ("W10-F06",),
                f"max(abs({w('table.height_m',load_start,load_end)}-first({w('table.height_m',load_start,load_end)}))) <= {p['height_tol_m']}",
                "Height does not drift when locked under load",
            ),
            Check(
                f"tilt_hold_{i}",
                ("W10-F06",),
                f"max(abs({w('table.tilt_rad',load_start,load_end)}-first({w('table.tilt_rad',load_start,load_end)}))) <= {p['tilt_tol_rad']}",
                "Angle does not drift when locked under load",
            ),
            Check(
                f"unlock_{i}",
                ("W10-F06",),
                f"last({w('lock.engaged',load_end,unlock_end)}) <= 0",
                "Can be unlocked normally, ready for readjustment",
            ),
        ]
    checks += [
        Check(
            "height_range",
            ("W10-F01",),
            f"span(signal('table.height_m')) >= {p['height_high_m']-p['height_low_m']-2*p['height_tol_m']}",
            "Height indeed covers the full range",
        ),
        Check(
            "tilt_range",
            ("W10-F04",),
            f"span(signal('table.tilt_rad')) >= {p['tilt_high_rad']-p['tilt_low_rad']-2*p['tilt_tol_rad']}",
            "Tilt angle indeed covers the full range",
        ),
    ]
    return Template(
        "W10",
        ids,
        (),
        (
            Trial(
                "adjust_lock_load_readjust", 2 * period, tuple(actions), tuple(checks)
            ),
        ),
        description=__doc__,
        variant="/".join(
            p[k] for k in ("lift_motion", "lock_layout", "adjustment_order")
        ),
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
