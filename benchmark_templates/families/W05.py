"""Synchronous parallel gripper: repeated gripping and releasing, loaded holding and optional real-contact peg-in-hole insertion. All values are frozen by the instance protocol; diagnostic examples do not represent family thresholds."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter(
        "grip_motion",
        "Whether the original normal gripping input is translation or rotation",
        "1",
        choices=("linear", "rotary"),
        default="linear",
    ),
    Parameter("grip_closed_rad", "Knob clamping target angle", "rad"),
    Parameter("grip_open_rad", "Knob opening target angle", "rad"),
    Parameter("grip_torque_limit_nm", "Upper limit of the normal manual torque of the knob", "N m", minimum=1e-06),
    Parameter("grip_rotary_gain", "Finite position control gain of the knob", "N m/rad", minimum=1e-06),
    Parameter("grip_rotary_damping", "Manual damping of the knob", "N m s/rad", minimum=0),
    Parameter("load_tolerance_n", "Allowed deviation of the measured value of the specified load; frozen by the load and measurement protocol", "N", minimum=0),
    Parameter("phase_s", "Duration of one operation/observation phase; frozen per normal operation before the run", "s", minimum=0.01),
    Parameter("insert_mode", "Whether to run the insertion extension that is to be verified; preselected by the protocol", "1", choices=(False, True)),
    Parameter("grip_closed_m", "Clamping target coordinate of the operation end", "m"),
    Parameter("grip_open_m", "Opening target coordinate of the operation end", "m"),
    Parameter("opening_min_m", "Required maximum opening", "m", minimum=1e-06),
    Parameter("jaw_travel_min_m", "Minimum travel of each jaw", "m", minimum=1e-06),
    Parameter("sync_tol_m", "Synchronization error of the two jaws after normalizing inward as positive", "m", minimum=0),
    Parameter("parallel_tol_rad", "Upper bound of the parallelism angle error of the clamping faces", "rad", minimum=0),
    Parameter("guide_tol_m", "Upper bound of the lateral deviation of the two jaw guides", "m", minimum=0),
    Parameter("payload_n", "Specified tangential load of the specimen", "N", minimum=1e-06),
    Parameter("grip_force_min_n", "Minimum actual clamping force of the specimen", "N", minimum=1e-06),
    Parameter("slip_tol_m", "Allowed slip of the specimen relative to the jaws", "m", minimum=0),
    Parameter("insert_depth_m", "Required insertion depth", "m", minimum=1e-06),
    Parameter("insert_depth_tol_m", "Position error for holding and withdrawal", "m", minimum=0),
    Parameter("insert_offset_m", "Initial offset of the lateral offset operating condition", "m", minimum=1e-06),
    Parameter("insert_tilt_rad", "Initial angle of the tilt operating condition", "rad", minimum=1e-06),
    Parameter("insert_pose_tol_m", "Allowed error of the initial lateral setting", "m", minimum=0),
    Parameter("insert_pose_tol_rad", "Allowed error of the initial tilt angle setting", "rad", minimum=0),
    Parameter("insert_pin_diameter_m", "Actual pin diameter; an independent binding must check the original geometry", "m", minimum=1e-06),
    Parameter("insert_hole_diameter_m", "Actual hole diameter; must be larger than the pin diameter", "m", minimum=1e-06),
    Parameter("insert_chamfer_m", "Actual chamfer length at the hole entrance", "m", minimum=0),
    Parameter("insert_friction", "Pin-hole contact friction coefficient", "1", minimum=0),
    Parameter("grip_effort_limit", "Normal operation upper limit: single normal gripping operation end", "N", minimum=1e-06),
    Parameter("grip_gain", "Position control gain: single normal gripping operation end", "N/m", minimum=1e-06),
    Parameter("grip_damping", "Velocity damping: single normal gripping operation end", "N s/m", minimum=0),
    Parameter(
        "insert_stage_effort_limit", "Normal operation upper limit: insertion stage that moves the whole gripper", "N", minimum=1e-06
    ),
    Parameter("insert_stage_gain", "Position control gain: insertion stage that moves the whole gripper", "N/m", minimum=1e-06),
    Parameter("insert_stage_damping", "Velocity damping: insertion stage that moves the whole gripper", "N s/m", minimum=0),
    Parameter(
        "insert_lateral_effort_limit",
        "Normal operation upper limit: moving stage that sets the lateral deviation before insertion",
        "N",
        minimum=1e-06,
    ),
    Parameter(
        "insert_lateral_gain", "Position control gain: moving stage that sets the lateral deviation before insertion", "N/m", minimum=1e-06
    ),
    Parameter("insert_lateral_damping", "Velocity damping: moving stage that sets the lateral deviation before insertion", "N s/m", minimum=0),
    Parameter(
        "insert_tilt_effort_limit", "Normal operation upper limit: moving stage that sets the tilt angle before insertion", "N m", minimum=1e-06
    ),
    Parameter("insert_tilt_gain", "Position control gain: moving stage that sets the tilt angle before insertion", "N m/rad", minimum=1e-06),
    Parameter("insert_tilt_damping", "Velocity damping: moving stage that sets the tilt angle before insertion", "N m s/rad", minimum=0),
)


def build(values):
    # A missing parameter raises an error immediately; the judge only binds objects and source observations and does not decide the pass threshold.
    motion = values.get("grip_motion", "linear")
    rotary_fields = {
        "grip_closed_rad",
        "grip_open_rad",
        "grip_torque_limit_nm",
        "grip_rotary_gain",
        "grip_rotary_damping",
    }
    linear_fields = {
        "grip_closed_m",
        "grip_open_m",
        "grip_effort_limit",
        "grip_gain",
        "grip_damping",
    }
    unused = linear_fields if motion == "rotary" else rotary_fields
    p = {
        item.name: item.resolve(values)
        for item in PARAMETERS
        if item.name not in unused
        and (
            values.get("insert_mode")
            or not item.name.startswith("insert_")
            or item.name == "insert_mode"
        )
    }
    closed_target = p["grip_closed_rad"] if motion == "rotary" else p["grip_closed_m"]
    open_target = p["grip_open_rad"] if motion == "rotary" else p["grip_open_m"]
    t = p["phase_s"]
    if p["sync_tol_m"] >= p["jaw_travel_min_m"] or p["slip_tol_m"] >= p["jaw_travel_min_m"]:
        raise ValueError("The synchronization and holding tolerances must not swallow the whole jaw travel")
    if p["load_tolerance_n"] >= p["payload_n"]:
        raise ValueError("The load tolerance must be smaller than the specified positive load")

    def drive(port, start, end, target):
        # Finite-force position operation of the real input end; no desired trajectory is set for the output part.
        if port == "grip" and motion == "rotary":
            return Action(
                port,
                start,
                end,
                "position",
                target,
                p["grip_torque_limit_nm"],
                gain=p["grip_rotary_gain"],
                damping=p["grip_rotary_damping"],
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

    def slip(start, end):
        # In the gripping reference frame, with the window start as the baseline, the 3D displacement does not miss sideslip or dropping.
        terms = [
            f"(window(signal('payload.grip_relative_{axis}_m'),{start},{end})-first(window(signal('payload.grip_relative_{axis}_m'),{start},{start})))**2"
            for axis in ("x", "y", "z")
        ]
        return "max((" + "+".join(terms) + ")**0.5)"

    def w(name, start, end):
        # Fixed numeric times are expanded into the DSL, and the common runner saves the actual samples at the boundaries.
        return f"window(signal('{name}'), {start}, {end})"

    ids = ("W05-F01", "W05-F05") + (("W05-E01",) if p["insert_mode"] else ())
    actions, checks = [], []
    for i in range(2):
        a = 4 * i * t
        actions += [
            drive("grip", a, a + 3 * t, closed_target),
            drive("grip", a + 3 * t, a + 4 * t, open_target),
            Action("payload_load", a + t, a + 3 * t, "effort", p["payload_n"], p["payload_n"]),
        ]
        checks += [
            Check(
                f"travel_a_{i}",
                ("W05-F01",),
                f"span({w('jaw_a.inward_m',a,a+4*t)}) >= {p['jaw_travel_min_m']}",
                "Jaw A repeatedly clamps and opens",
            ),
            Check(
                f"travel_b_{i}",
                ("W05-F01",),
                f"span({w('jaw_b.inward_m',a,a+4*t)}) >= {p['jaw_travel_min_m']}",
                "Jaw B repeatedly clamps and opens",
            ),
            Check(
                f"sync_{i}",
                ("W05-F01",),
                f"max(abs(({w('jaw_a.inward_m',a,a+4*t)}-first({w('jaw_a.inward_m',a,a+4*t)}))-({w('jaw_b.inward_m',a,a+4*t)}-first({w('jaw_b.inward_m',a,a+4*t)})))) <= {p['sync_tol_m']}",
                "Both jaws move symmetrically at the same time",
            ),
            Check(
                f"opening_{i}",
                ("W05-F01",),
                f"last({w('jaws.opening_m',a+3*t,a+4*t)}) >= {p['opening_min_m']}",
                "Opening reaches the specified opening",
            ),
            Check(
                f"grip_{i}",
                ("W05-F01", "W05-F05"),
                f"min({w('grip.force_n',a+1.25*t,a+2.75*t)}) >= {p['grip_force_min_n']}",
                "The specimen is actually gripped",
            ),
            Check(
                f"load_{i}",
                ("W05-F05",),
                f"mean({w('payload.load_n',a+1.25*t,a+2.75*t)}) >= {p['payload_n']-p['load_tolerance_n']}",
                "Confirm the specimen bears the specified load",
            ),
            Check(
                f"slip_{i}",
                ("W05-F05",),
                f"{slip(a+t,a+3*t)} <= {p['slip_tol_m']}",
                "The specimen does not slip out under load",
            ),
        ]
    checks += [
        Check(
            "parallel",
            ("W05-F01",),
            f"max(abs(signal('jaws.parallel_error_rad'))) <= {p['parallel_tol_rad']}",
            "The clamping faces stay parallel throughout",
        ),
        Check(
            "guide",
            ("W05-F01",),
            f"max(signal('jaws.guide_error_m')) <= {p['guide_tol_m']}",
            "The two jaws move along the actual guides",
        ),
    ]
    trials = [Trial("repeated_loaded_grip", 8 * t, tuple(actions), tuple(checks))]
    if p["insert_mode"]:
        if p["insert_hole_diameter_m"] <= p["insert_pin_diameter_m"]:
            raise ValueError("The insertion protocol must give a positive clearance; an interference fit is not the same task as this extension")
        # The three operating conditions use the same initial source model; the real moving stage sets the deviation first, and the pin shaft is not directly given a position trajectory.
        for case, offset, tilt in (
            ("aligned", 0, 0),
            ("offset", p["insert_offset_m"], 0),
            ("tilted", 0, p["insert_tilt_rad"]),
        ):
            acts = (
                drive("grip", 0, 6 * t, closed_target),
                drive("insert_lateral", t, 6 * t, offset),
                drive("insert_tilt", t, 6 * t, tilt),
                drive("insert_stage", 2 * t, 4 * t, p["insert_depth_m"]),
                drive("insert_stage", 4 * t, 5 * t, p["insert_depth_m"]),
                drive("insert_stage", 5 * t, 6 * t, 0),
            )
            ci = ("W05-E01",)
            tests = (
                Check(
                    "initial_offset",
                    ci,
                    f"abs(last({w('insert.offset_m',t,2*t)})-{offset}) <= {p['insert_pose_tol_m']}",
                    "Confirm the specified lateral deviation before insertion",
                ),
                Check(
                    "initial_tilt",
                    ci,
                    f"abs(last({w('insert.tilt_rad',t,2*t)})-{tilt}) <= {p['insert_pose_tol_rad']}",
                    "Confirm the specified tilt angle before insertion",
                ),
                Check(
                    "depth",
                    ci,
                    f"last({w('insert.depth_m',2*t,4*t)}) >= {p['insert_depth_m']-p['insert_depth_tol_m']}",
                    "Actual contact insertion reaches the depth",
                ),
                Check(
                    "force_cap",
                    ci,
                    f"max({w('insert.force_n',2*t,6*t)}) <= {p['insert_stage_effort_limit']}",
                    "Actual maximum pushing force does not exceed the protocol upper limit",
                ),
                Check(
                    "contact",
                    ci,
                    f"max({w('insert.contact_force_n',2*t,4*t)}) > 0",
                    "Real contact exists between pin and hole",
                ),
                Check(
                    "stopped",
                    ci,
                    f"span({w('insert.depth_m',4.25*t,4.75*t)}) <= {p['insert_depth_tol_m']}",
                    "Holds after reaching the depth",
                ),
                Check(
                    "withdraw",
                    ci,
                    f"abs(last({w('insert.depth_m',5*t,6*t)})) <= {p['insert_depth_tol_m']}",
                    "Can be withdrawn normally without jamming",
                ),
                Check(
                    "retained",
                    ci,
                    f"{slip(2*t,6*t)} <= {p['slip_tol_m']}",
                    "No failure to hold throughout insertion and withdrawal",
                ),
                Check(
                    "grip_force",
                    ci,
                    f"min({w('grip.force_n',2*t,6*t)}) >= {p['grip_force_min_n']}",
                    "Actual gripping is maintained during insertion and withdrawal",
                ),
            )
            trials.append(Trial("insert_" + case, 6 * t, acts, tests))
    return Template(
        "W05",
        ids,
        (),
        tuple(trials),
        description=__doc__,
        variant="insert_extension" if p["insert_mode"] else "grip",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
