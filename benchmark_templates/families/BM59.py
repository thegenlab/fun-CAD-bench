"""Four-layer mechanical cube: independent rotation of inner and outer layers, alignment and alternating reverse operation. All values are frozen by the instance protocol; diagnostic examples do not represent family thresholds."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter("phase_s", "Duration of one operation/observation phase; frozen per normal operation before the run", "s", minimum=0.01),
    Parameter("layer_turn_rad", "Normal rotation angle of the specified layer each time, which must be the source alignment step", "rad", minimum=1e-06),
    Parameter("angle_tol_rad", "Alignment of the operated layer and allowed offset of the non-operated layers", "rad", minimum=0),
    Parameter("separation_limit_m", "Allowed separation clearance of the block connection", "m", minimum=0),
    Parameter("outer_effort_limit", "Normal operation upper limit: specified outer layer", "N m", minimum=1e-06),
    Parameter("outer_gain", "Position control gain: specified outer layer", "N m/rad", minimum=1e-06),
    Parameter("outer_damping", "Velocity damping: specified outer layer", "N m s/rad", minimum=0),
    Parameter("inner_effort_limit", "Normal operation upper limit: specified inner layer", "N m", minimum=1e-06),
    Parameter("inner_gain", "Position control gain: specified inner layer", "N m/rad", minimum=1e-06),
    Parameter("inner_damping", "Velocity damping: specified inner layer", "N m s/rad", minimum=0),
)


def build(values):
    # A missing parameter raises an error immediately; the judge only binds objects and source observations and does not decide the pass threshold.
    p = {item.name: item.resolve(values) for item in PARAMETERS}
    # The allowed intervals of the start and the target must not overlap; otherwise a layer that does not move at all could be judged as turned into position.
    if 2 * p["angle_tol_rad"] >= p["layer_turn_rad"]:
        raise ValueError("The angle tolerance must be smaller than half of the rotation step, so that not turned and aligned in position can be told apart")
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

    ids = ("BM59-F01", "BM59-F02", "BM59-F05")
    actions, checks = [], []
    # Both kinds of layers go forward and reverse; run continuously on the same model without resetting, so as not to hide jamming left over from the previous step.
    sequence = (
        ("outer", p["layer_turn_rad"], "inner", 0, "BM59-F01"),
        ("inner", p["layer_turn_rad"], "outer", p["layer_turn_rad"], "BM59-F02"),
        ("outer", 0, "inner", p["layer_turn_rad"], "BM59-F01"),
        ("inner", 0, "outer", 0, "BM59-F02"),
    )
    for i, (layer, target, idle, idle_target, task) in enumerate(sequence):
        a = i * t
        actions.append(drive(layer, a, a + t, target))
        checks += [
            Check(
                f"align_{i}",
                (task, "BM59-F05"),
                f"abs(last({w(layer+'.angle_rad',a,a+t)})-{target}) <= {p['angle_tol_rad']}",
                "The current layer reaches the specified aligned position",
            ),
            Check(
                f"travel_{i}",
                (task, "BM59-F05"),
                f"span({w(layer+'.angle_rad',a,a+t)}) >= {p['layer_turn_rad']-p['angle_tol_rad']}",
                "Each step actually completes its rotation, including the reverse",
            ),
            Check(
                f"isolation_{i}",
                (task,),
                f"max(abs({w(idle+'.angle_rad',a,a+t)}-{idle_target})) <= {p['angle_tol_rad']}",
                "The other specified layer is not dragged off",
            ),
        ]
    checks += [
        Check(
            "other_layers",
            ids,
            f"max(abs(signal('other_layers.drift_rad'))) <= {p['angle_tol_rad']}",
            "All remaining layers are not dragged off",
        ),
        Check(
            "retained",
            ids,
            f"max(signal('cube.separation_m')) <= {p['separation_limit_m']}",
            "The inner and outer blocks do not scatter throughout",
        ),
    ]
    return Template(
        "BM59",
        ids,
        (),
        (Trial("continuous_outer_inner_reversal", 4 * t, tuple(actions), tuple(checks)),),
        description=__doc__,
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
