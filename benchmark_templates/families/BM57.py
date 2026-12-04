"""Geneva indexing table with overload clutch: loaded indexing, dwell disturbance, stall and recovery after the obstacle is removed. All values are frozen by the instance protocol; diagnostic examples do not represent family thresholds."""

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
        "preparation_s",
        "Preparation time of the normal continuous source input; the station must not be completed early during preparation",
        "s",
        minimum=0.0,
        default=0.0,
    ),
    Parameter(
        "load_kind",
        "Specified tabletop load type, frozen according to the source test",
        "1",
        choices=("axial_force", "torque"),
    ),
    Parameter("load_nm", "Specified resistance torque of the tabletop", "N m", minimum=0.000001),
    Parameter("load_tolerance_nm", "Allowed deviation of the measured resistance torque of the tabletop", "N m", minimum=0),
    Parameter(
        "load_tolerance_n",
        "Allowed deviation of the measured value of the specified load; frozen by the load and measurement protocol",
        "N",
        minimum=0,
    ),
    Parameter(
        "phase_s", "Duration of one operation/observation phase; frozen per normal operation before the run", "s", minimum=0.01
    ),
    Parameter(
        "input_speed_rad_s",
        "Normal continuous input speed; the initial phase should make each 2-phase cycle index in the first half and dwell in the second half",
        "rad/s",
        minimum=1e-06,
    ),
    Parameter("load_n", "Specified axial load of the tabletop", "N", minimum=1e-06),
    Parameter("disturbance_nm", "Disturbance torque during dwell", "N m", minimum=1e-06),
    Parameter("block_nm", "Reverse torque in the blocking phase", "N m", minimum=1e-06),
    Parameter("torque_limit_nm", "Upper limit of the torque the clutch is allowed to transmit", "N m", minimum=1e-06),
    Parameter("angle_tol_rad", "Allowed angle error of the station and dwell", "rad", minimum=0),
    Parameter("slip_min_rad", "Minimum relative slip between the two sides of the clutch under overload", "rad", minimum=1e-06),
    Parameter("speed_tol_rad_s", "Upper bound of the speed for a steady stop at the station", "rad/s", minimum=0),
    Parameter(
        "input_effort_limit", "Normal operation upper limit: continuously rotating input shaft", "N m", minimum=1e-06
    ),
    Parameter("input_gain", "Velocity control gain: continuously rotating input shaft", "N m s/rad", minimum=1e-06),
    Parameter("input_damping", "Velocity damping: continuously rotating input shaft", "N m s/rad", minimum=0),
)


def build(values):
    # A missing parameter raises an error immediately; the judge only binds objects and source observations and does not decide the pass threshold.
    mode = values.get("load_kind")
    excluded = (
        {"load_n", "load_tolerance_n"}
        if mode == "torque"
        else {"load_nm", "load_tolerance_nm"}
    )
    p = {
        item.name: item.resolve(values)
        for item in PARAMETERS
        if item.name not in excluded
    }
    load = p["load_nm"] if mode == "torque" else p["load_n"]
    load_tol = p["load_tolerance_nm"] if mode == "torque" else p["load_tolerance_n"]
    load_signal = "table.load_nm" if mode == "torque" else "table.load_n"
    t = p["phase_s"]
    preparation = p["preparation_s"]
    if load_tol >= load:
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
        if preparation:
            start += preparation
            end += preparation
        return f"window(signal('{name}'), {start}, {end})"

    from math import pi

    ids = ("BM57-F01", "BM57-F04", "BM57-F06")
    actions = [
        Action(
            "input",
            0,
            preparation + 8 * t,
            "speed",
            p["input_speed_rad_s"],
            p["input_effort_limit"],
            gain=p["input_gain"],
            damping=p["input_damping"],
        ),
        Action("table_payload", 0, preparation + 8 * t, "effort", -load, load),
        Action(
            "table_disturbance",
            preparation + 1.25 * t,
            preparation + 1.75 * t,
            "effort",
            p["disturbance_nm"],
            p["disturbance_nm"],
        ),
        Action(
            "table_obstacle",
            preparation + 4 * t,
            preparation + 5 * t,
            "effort",
            -p["block_nm"],
            p["block_nm"],
        ),
    ]
    checks = []
    for i in range(2):
        a = 2 * i * t
        checks += [
            Check(
                f"quarter_{i}",
                ("BM57-F01",),
                f"abs(last({w('table.angle_rad',a,a+t)})-{(i+1)*pi/2}) <= {p['angle_tol_rad']}",
                "Each actual index is 90 degrees",
            ),
            Check(
                f"pin_contact_{i}",
                ("BM57-F01",),
                f"max({w('pin.contact_force_n',a,a+t)}) > 0",
                "The actual drive pin contact drives the Geneva wheel",
            ),
            Check(
                f"dwell_{i}",
                ("BM57-F01",),
                f"span({w('table.angle_rad',a+1.25*t,a+1.75*t)}) <= {p['angle_tol_rad']}",
                "Dwells after indexing",
            ),
            Check(
                f"stopped_{i}",
                ("BM57-F01",),
                f"max(abs({w('table.speed_rad_s',a+1.25*t,a+1.75*t)})) <= {p['speed_tol_rad_s']}",
                "The station actually stops steadily",
            ),
        ]
    checks += [
        Check(
            "payload",
            ("BM57-F01",),
            f"mean({w(load_signal,0,4*t)}) >= {load-load_tol}",
            "The tabletop bears the specified load",
        ),
        Check(
            "disturbed_station",
            ("BM57-F04",),
            f"max(abs({w('station.error_rad',1.25*t,1.75*t)})) <= {p['angle_tol_rad']}",
            "Does not leave the correct station during the external disturbance",
        ),
        Check(
            "blocked",
            ("BM57-F06",),
            f"span({w('table.angle_rad',4.25*t,4.75*t)}) <= {p['angle_tol_rad']}",
            "Confirm the tabletop is really blocked",
        ),
        Check(
            "slip",
            ("BM57-F06",),
            f"span({w('clutch.input_rad',4*t,5*t)}-{w('clutch.output_rad',4*t,5*t)}) >= {p['slip_min_rad']}",
            "Actual slip between the two sides of the clutch under overload",
        ),
        Check(
            "torque_limited",
            ("BM57-F06",),
            f"max(abs({w('clutch.torque_nm',4*t,5*t)})) <= {p['torque_limit_nm']}",
            "Slipping limits the hard-push torque",
        ),
        Check(
            "resume_motion",
            ("BM57-F06",),
            f"span({w('table.angle_rad',6*t,7*t)}) >= {pi/2-p['angle_tol_rad']}",
            "Indexes again after the resistance is removed",
        ),
        Check(
            "resume_station",
            ("BM57-F06",),
            f"max(abs({w('station.error_rad',7.25*t,7.75*t)})) <= {p['angle_tol_rad']}",
            "Stops at the correct station after recovery",
        ),
        Check(
            "resume_stop",
            ("BM57-F06",),
            f"max(abs({w('table.speed_rad_s',7.25*t,7.75*t)})) <= {p['speed_tol_rad_s']}",
            "The station actually stops steadily after recovery",
        ),
    ]
    if preparation:
        checks.append(
            Check(
                "preparation_no_index",
                ids,
                f"span(window(signal('table.angle_rad'), 0, {preparation})) <= {p['angle_tol_rad']}",
                "During normal preparation only the input idle travel is run; the indexing station must not be completed early",
            )
        )
    return Template(
        "BM57",
        ids,
        (),
        (
            Trial(
                "continuous_index_overload_recovery",
                preparation + 8 * t,
                tuple(actions),
                tuple(checks),
            ),
        ),
        description=__doc__,
        variant=p["load_kind"],
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
