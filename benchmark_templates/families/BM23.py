# Fix the original problem operation and criteria; the common runner advances and records the real physics, and the binding cannot choose to delete tasks.
from math import pi
from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter("pawl_motion_rad", "Minimum angular travel that the actual pawl lift and fall must each reach", "rad", minimum=1e-06),
    Parameter("pawl_return_tol_rad", "Return error allowed in one real lift-and-fall cycle", "rad", minimum=0.0),
    Parameter("min_pawl_cycles", "Minimum number of actual lift-then-fall cycles to complete", "1", minimum=1.0),
    Parameter("phase_s", "Forward rotation and hold segment time", "s", minimum=0.001),
    Parameter("fall_s", "Time allowed for the pawl to fall under its own weight after release", "s", minimum=0.001),
    Parameter("speed_rad_s", "Forward turntable target speed", "rad/s", minimum=0.001),
    Parameter("drive_nm", "Upper limit of the normal forward rotation torque", "N m", minimum=0.001),
    Parameter("reverse_nm", "Specified reverse test torque", "N m", minimum=0.001),
    Parameter("gain", "Turntable speed gain", "N m s/rad", minimum=0.001),
    Parameter("damping", "Input damping", "N m s/rad", minimum=0.0),
    Parameter("min_forward_rad", "Each forward rotation must cross at least the required tooth pitch", "rad", minimum=1e-06),
    Parameter("backlash_rad", "Allowed back-rotation angle", "rad", minimum=0.0),
    Parameter("seat_distance_m", "Signed clearance of the pawl tip relative to the original tooth-top envelope, negative meaning it has entered the tooth gap", "m"),
    Parameter("normal_g", "Reference gravity magnitude", "m/s2", minimum=0.001),
    Parameter("low_g", "Low gravity magnitude", "m/s2", minimum=0.001),
)


def build(p):
    if not 0 < p["low_g"] < p["normal_g"]:
        raise ValueError("Low gravity must be strictly lower than the baseline")
    t, fall = p["phase_s"], p["fall_s"]
    if (
        int(p["min_pawl_cycles"]) != p["min_pawl_cycles"]
        or p["pawl_return_tol_rad"] >= p["pawl_motion_rad"]
    ):
        raise ValueError("The lift-and-fall count must be a positive integer, and the return tolerance must be smaller than the actual pawl lift travel")
    reverse_start = t + fall
    tasks = ("BM23-F01", "BM23-F03", "BM23-E01")
    trials = []
    for name, g in [("normal", p["normal_g"]), ("low", p["low_g"])]:
        ids = ("BM23-F01", "BM23-F03") if name == "normal" else ("BM23-E01",)
        motion_ids = ("BM23-F01",) if name == "normal" else ids
        actions = (
            Action(
                "disk",
                0,
                t,
                "speed",
                p["speed_rad_s"],
                p["drive_nm"],
                gain=p["gain"],
                damping=p["damping"],
            ),
            Action(
                "disk",
                reverse_start,
                reverse_start + t,
                "effort",
                -p["reverse_nm"],
                p["reverse_nm"],
            ),
            Action(
                "disk",
                reverse_start + t,
                reverse_start + 2 * t,
                "speed",
                p["speed_rad_s"],
                p["drive_nm"],
                gain=p["gain"],
                damping=p["damping"],
            ),
        )
        checks = (
            Check(
                "first_forward",
                motion_ids,
                f"last(window(signal('disk.angle_rad'), 0, {t}))-first(signal('disk.angle_rad')) >= {p['min_forward_rad']}",
                "First rotate forward across a tooth",
            ),
            Check(
                "pawl_lift_and_fall",
                motion_ids,
                f"cycles(window(signal('pawl.angle_rad'),0,{reverse_start}),{p['pawl_motion_rad']},{p['pawl_return_tol_rad']}) >= {p['min_pawl_cycles']}",
                "The pawl truly lifts to cross the tooth and falls back with no one moving the pawl; a stationary pawl cannot pass",
            ),
            Check(
                "pawl_tooth_contact",
                motion_ids,
                f"integral(window(signal('pawl.wheel_contact_n'),0,{reverse_start})) > 0",
                "The original pawl and the original wheel tooth truly have a force-bearing contact",
            ),
            Check(
                "fall_into_tooth",
                ids,
                f"last(window(signal('pawl.seat_distance_m'), {t}, {reverse_start})) <= {p['seat_distance_m']}",
                "With no one moving the pawl, the measured pawl tip enters inside the original tooth-top envelope; needs checking against source contact evidence",
            ),
            Check(
                "reverse_blocked",
                ids,
                f"first(window(signal('disk.angle_rad'), {reverse_start}, {reverse_start+t}))-min(window(signal('disk.angle_rad'), {reverse_start}, {reverse_start+t})) <= {p['backlash_rad']}",
                "During the specified reverse torque hold, it must not rotate back beyond the tolerance",
            ),
            Check(
                "resume_forward",
                ids,
                f"last(signal('disk.angle_rad'))-first(window(signal('disk.angle_rad'), {reverse_start+t}, {reverse_start+2*t})) >= {p['min_forward_rad']}",
                "After being blocked it can still cross a tooth forward",
            ),
        )
        trials.append(
            Trial(
                name,
                reverse_start + 2 * t,
                actions,
                checks,
                "Operation, reverse torque and frame constraints are identical under both gravities",
                gravity=g,
            )
        )
    return Template(
        "BM23",
        tasks,
        ("disk.angle_rad", "pawl.seat_distance_m", "pawl.angle_rad", "pawl.wheel_contact_n"),
        tuple(trials),
        description="Only the turntable is operated; the pawl lift and fall and the backstop come from the original mechanism",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
