"""Baby stroller: loaded forward motion and steering, brake recovery and optional fold and relock. All values are frozen by the instance protocol; diagnostic examples do not represent family thresholds."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter(
        "fold_release_motion",
        "Whether the folding unlock input is a rotation or a linear pin pull",
        "1",
        choices=("rotary", "linear"),
        default="rotary",
    ),
    Parameter("fold_unlock_m", "Pulled-out position of the unlock pin", "m"),
    Parameter("fold_lock_m", "Re-inserted position of the unlock pin", "m"),
    Parameter("fold_release_force_n", "Upper limit of the normal hand force for pin pulling", "N", minimum=1e-06),
    Parameter("fold_release_gain_n_m", "Finite position control gain for pin pulling", "N/m", minimum=1e-06),
    Parameter("fold_release_damping_n_s_m", "Manual damping for pin pulling", "N s/m", minimum=0),
    Parameter("phase_s", "Duration of one operation/observation phase; frozen per normal operation before the run", "s", minimum=0.01),
    Parameter("folding", "Whether it has the folding function of the original requirement", "1", choices=(False, True)),
    Parameter("payload_kg", "Specified load mass in the seat cabin", "kg", minimum=1e-06),
    Parameter("mass_tol_kg", "Load mass tolerance", "kg", minimum=0),
    Parameter("travel_m", "Minimum forward distance of each segment", "m", minimum=1e-06),
    Parameter("wheel_min_rad", "Minimum wheel rotation angle in the pulling phase", "rad", minimum=1e-06),
    Parameter("steer_angle_rad", "Normal steering operation angle", "rad"),
    Parameter("yaw_min_rad", "Minimum heading change of the body steering", "rad", minimum=1e-06),
    Parameter("tilt_limit_rad", "Upper bound of the allowed tilt of the cargo area", "rad", minimum=0),
    Parameter("support_limit_m", "Upper bound of the load-bearing deformation of the seat cabin and frame", "m", minimum=0),
    Parameter("brake_on_rad", "Engagement coordinate of the braking part", "rad"),
    Parameter("brake_off_rad", "Release coordinate of the braking part", "rad"),
    Parameter("brake_test_n", "Specified pushing force after braking", "N", minimum=1e-06),
    Parameter("brake_drift_m", "Allowed forward movement during braking", "m", minimum=0),
    Parameter("fold_unlock_rad", "Coordinate of the folding unlock part", "rad"),
    Parameter("fold_lock_rad", "Coordinate of the unfolded locking position", "rad"),
    Parameter("fold_closed_rad", "Folding target angle", "rad"),
    Parameter("fold_open_rad", "Unfolded use angle", "rad"),
    Parameter("fold_angle_tol_rad", "Angle error of the folding in position", "rad", minimum=0),
    Parameter("push_effort_limit", "Normal operation upper limit: normal push handle forward operation", "N", minimum=1e-06),
    Parameter("push_gain", "Position control gain: normal push handle forward operation", "N/m", minimum=1e-06),
    Parameter("push_damping", "Velocity damping: normal push handle forward operation", "N s/m", minimum=0),
    Parameter("steer_effort_limit", "Normal operation upper limit: normal steering operation", "N m", minimum=1e-06),
    Parameter("steer_gain", "Position control gain: normal steering operation", "N m/rad", minimum=1e-06),
    Parameter("steer_damping", "Velocity damping: normal steering operation", "N m s/rad", minimum=0),
    Parameter("brake_effort_limit", "Normal operation upper limit: real brake operation", "N m", minimum=1e-06),
    Parameter("brake_gain", "Position control gain: real brake operation", "N m/rad", minimum=1e-06),
    Parameter("brake_damping", "Velocity damping: real brake operation", "N m s/rad", minimum=0),
    Parameter("fold_release_effort_limit", "Normal operation upper limit: fold release operation", "N m", minimum=1e-06),
    Parameter("fold_release_gain", "Position control gain: fold release operation", "N m/rad", minimum=1e-06),
    Parameter("fold_release_damping", "Velocity damping: fold release operation", "N m s/rad", minimum=0),
    Parameter(
        "fold_hinge_effort_limit", "Normal operation upper limit: normal folding of the handrail/frame", "N m", minimum=1e-06
    ),
    Parameter("fold_hinge_gain", "Position control gain: normal folding of the handrail/frame", "N m/rad", minimum=1e-06),
    Parameter("fold_hinge_damping", "Velocity damping: normal folding of the handrail/frame", "N m s/rad", minimum=0),
)


def build(values):
    # A missing parameter raises an error immediately; the judge only binds objects and source observations and does not decide the pass threshold.
    folding = values.get("folding")
    release_motion = values.get("fold_release_motion", "rotary") if folding else "rotary"
    linear_fields = {
        "fold_unlock_m",
        "fold_lock_m",
        "fold_release_force_n",
        "fold_release_gain_n_m",
        "fold_release_damping_n_s_m",
    }
    rotary_fields = {
        "fold_unlock_rad",
        "fold_lock_rad",
        "fold_release_effort_limit",
        "fold_release_gain",
        "fold_release_damping",
    }
    unused = rotary_fields if release_motion == "linear" else linear_fields
    p = {
        item.name: item.resolve(values)
        for item in PARAMETERS
        if item.name not in unused and (folding or not item.name.startswith("fold_"))
    }
    t = p["phase_s"]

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

    def release(start, end, unlock):
        if release_motion == "linear":
            return Action(
                "fold_release",
                start,
                end,
                "position",
                p["fold_unlock_m"] if unlock else p["fold_lock_m"],
                p["fold_release_force_n"],
                gain=p["fold_release_gain_n_m"],
                damping=p["fold_release_damping_n_s_m"],
            )
        return drive(
            "fold_release", start, end, p["fold_unlock_rad"] if unlock else p["fold_lock_rad"]
        )

    def w(name, start, end):
        # Fixed numeric times are expanded into the DSL, and the common runner saves the actual samples at the boundaries.
        return f"window(signal('{name}'), {start}, {end})"

    ids = ("W09-F01", "W09-F05") + (("W09-F07",) if p["folding"] else ())
    actions = [
        drive("push", 0, 2 * t, 3 * p["travel_m"]),
        drive("steer", t, 2 * t, p["steer_angle_rad"]),
        drive("brake", 2 * t, 3 * t, p["brake_on_rad"]),
        Action("push", 2.25 * t, 3 * t, "effort", p["brake_test_n"], p["brake_test_n"]),
        drive("brake", 3 * t, 4 * t, p["brake_off_rad"]),
        drive("push", 4 * t, 5 * t, 6 * p["travel_m"]),
    ]
    checks = [
        Check(
            "payload",
            ("W09-F01",),
            f"max(abs({w('payload.mass_kg',0,5*t)}-{p['payload_kg']})) <= {p['mass_tol_kg']}",
            "Real loaded condition",
        ),
        Check(
            "support",
            ("W09-F01",),
            f"max({w('frame.deflection_m',0,5*t)}) <= {p['support_limit_m']}",
            "Cabin and frame can bear the load",
        ),
        Check(
            "stability",
            ("W09-F01",),
            f"max(abs({w('body.tilt_rad',0,5*t)})) <= {p['tilt_limit_rad']}",
            "Load-carrying area is stable",
        ),
        Check(
            "steering",
            ("W09-F01",),
            f"span({w('cart.yaw_rad',t,2*t)}) >= {p['yaw_min_rad']}",
            "Whole vehicle actually steers",
        ),
        Check(
            "brake_motion",
            ("W09-F05",),
            f"span({w('cart.position_m',2.25*t,3*t)}) <= {p['brake_drift_m']}",
            "Movement actually limited under the given push force",
        ),
        Check(
            "brake_engaged",
            ("W09-F05",),
            f"min({w('brake.engaged',2.25*t,3*t)}) >= 1",
            "Source brake actually engages",
        ),
        Check(
            "brake_released",
            ("W09-F05",),
            f"last({w('brake.engaged',3*t,4*t)}) <= 0",
            "Brake released normally",
        ),
    ]
    for i, (a, b) in enumerate(((0, t), (4 * t, 5 * t))):
        task = ("W09-F01",) if i == 0 else ("W09-F05",)
        checks += [
            Check(
                f"roll_{i}",
                task,
                f"last({w('cart.position_m',a,b)})-first({w('cart.position_m',a,b)}) >= {p['travel_m']}",
                "Normal forward motion and rolling recovery after brake release",
            ),
            Check(
                f"wheel_{i}",
                task,
                f"span({w('wheel.angle_rad',a,b)}) >= {p['wheel_min_rad']}",
                "Wheel actually rolls",
            ),
        ]
    end = 5 * t
    if p["folding"]:
        # These ports and signals are required only by the fold variant; a failing design cannot change class by removing a function.
        actions += [
            release(5 * t, 7 * t, True),
            drive("fold_hinge", 6 * t, 7 * t, p["fold_closed_rad"]),
            drive("fold_hinge", 7 * t, 8 * t, p["fold_open_rad"]),
            release(8 * t, 9 * t, False),
        ]
        task = ("W09-F07",)
        checks += [
            Check(
                "fold_unlock", task, f"last({w('fold.locked',5*t,6*t)}) <= 0", "First unlock in the normal way"
            ),
            Check(
                "fold_closed",
                task,
                f"abs(last({w('fold.angle_rad',6*t,7*t)})-{p['fold_closed_rad']}) <= {p['fold_angle_tol_rad']}",
                "Actually folded into place",
            ),
            Check(
                "fold_open",
                task,
                f"abs(last({w('fold.angle_rad',7*t,8*t)})-{p['fold_open_rad']}) <= {p['fold_angle_tol_rad']}",
                "Unfolded back to the use angle",
            ),
            Check(
                "fold_relock", task, f"last({w('fold.locked',8*t,9*t)}) >= 1", "Lock piece re-engages after unfolding"
            ),
            Check(
                "open_at_relock",
                task,
                f"abs(last({w('fold.angle_rad',9*t,9*t)})-{p['fold_open_rad']}) <= {p['fold_angle_tol_rad']}",
                "When re-locked it is still at the unfolded angle; it cannot merely have been unfolded at an earlier time",
            ),
        ]
        end = 9 * t
    return Template(
        "W09",
        ids,
        (),
        (Trial("loaded_roll_brake_fold", end, tuple(actions), tuple(checks)),),
        description=__doc__,
        variant="folding" if p["folding"] else "fixed",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
