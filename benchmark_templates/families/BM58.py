"""Folding shopping cart: loaded pulling, handle folding and unfolding, then resuming pulling. All values are frozen by the instance protocol; diagnostic examples do not represent family thresholds."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter("phase_s", "Duration of one operation/observation phase; frozen per normal operation before the run", "s", minimum=0.01),
    Parameter("travel_m", "Minimum effective distance of each pulling segment", "m", minimum=1e-06),
    Parameter("payload_kg", "Real test load mass of the cart bed", "kg", minimum=1e-06),
    Parameter("mass_tol_kg", "Load measurement tolerance", "kg", minimum=0),
    Parameter("fold_angle_rad", "Target angle of the handle folded", "rad"),
    Parameter("use_angle_rad", "Target angle of the handle in use", "rad"),
    Parameter("angle_tol_rad", "Allowed angle error of the handle in position", "rad", minimum=0),
    Parameter("deflection_limit_m", "Upper limit of the relative load-bearing deformation of the cart bed and frame", "m", minimum=0),
    Parameter("wheel_rotation_rad", "Minimum wheel rotation angle per pull", "rad", minimum=1e-06),
    Parameter("pull_effort_limit", "Normal operation upper limit: forward operation of the real pull handle", "N", minimum=1e-06),
    Parameter("pull_gain", "Position control gain: forward operation of the real pull handle", "N/m", minimum=1e-06),
    Parameter("pull_damping", "Velocity damping: forward operation of the real pull handle", "N s/m", minimum=0),
    Parameter("fold_effort_limit", "Normal operation upper limit: handle folding operation", "N m", minimum=1e-06),
    Parameter("fold_gain", "Position control gain: handle folding operation", "N m/rad", minimum=1e-06),
    Parameter("fold_damping", "Velocity damping: handle folding operation", "N m s/rad", minimum=0),
)


def build(values):
    # A missing parameter raises an error immediately; the judge only binds objects and source observations and does not decide the pass threshold.
    p = {item.name: item.resolve(values) for item in PARAMETERS}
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

    def w(name, start, end):
        # Fixed numeric times are expanded into the DSL, and the common runner saves the actual samples at the boundaries.
        return f"window(signal('{name}'), {start}, {end})"

    ids = ("BM58-F01", "BM58-F03")
    actions = (
        drive("pull", 0, t, 2 * p["travel_m"]),
        drive("fold", t, 2 * t, p["fold_angle_rad"]),
        drive("fold", 2 * t, 3 * t, p["use_angle_rad"]),
        drive("pull", 3 * t, 4 * t, 4 * p["travel_m"]),
    )
    checks = [
        Check(
            "payload",
            ("BM58-F01",),
            f"max(abs(signal('payload.mass_kg')-{p['payload_kg']})) <= {p['mass_tol_kg']}",
            "The cart bed has the specified mass",
        ),
        Check(
            "support",
            ("BM58-F01",),
            f"max(abs(signal('frame.deflection_m'))) <= {p['deflection_limit_m']}",
            "The frame and cart bed support the load",
        ),
        Check(
            "fold",
            ("BM58-F03",),
            f"abs(last({w('handle.angle_rad',t,2*t)})-{p['fold_angle_rad']}) <= {p['angle_tol_rad']}",
            "The handle folds normally",
        ),
        Check(
            "unfold",
            ("BM58-F03",),
            f"abs(last({w('handle.angle_rad',2*t,3*t)})-{p['use_angle_rad']}) <= {p['angle_tol_rad']}",
            "Unfolds back to the use position",
        ),
        Check(
            "connected",
            ("BM58-F03",),
            f"max(signal('assembly.separation_m')) <= {p['deflection_limit_m']}",
            "The connections stay together and do not come apart throughout",
        ),
    ]
    for i, (a, b) in enumerate(((0, t), (3 * t, 4 * t))):
        checks += [
            Check(
                f"roll_{i}",
                ("BM58-F01", "BM58-F03") if i else ("BM58-F01",),
                f"last({w('cart.position_m',a,b)})-first({w('cart.position_m',a,b)}) >= {p['travel_m']}",
                "Loaded pulling and recovery of use after unfolding",
            ),
            Check(
                f"wheel_{i}",
                ("BM58-F01",),
                f"span({w('wheel.angle_rad',a,b)}) >= {p['wheel_rotation_rad']}",
                "The load-bearing wheel actually rolls",
            ),
        ]
    return Template(
        "BM58",
        ids,
        (),
        (Trial("loaded_pull_fold_reopen", 4 * t, actions, tuple(checks)),),
        description=__doc__,
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
