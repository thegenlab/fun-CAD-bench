"""BM10 Kitchen tongs: fixed test procedure; physical stepping, recording and judging are all handled by the common executor."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

# Parameters without default values must first be filled in and frozen by the protocol, and the adapter must not lower thresholds according to results.
PARAMETERS = (
    Parameter("wrist_torque_nm", "Upper limit of the finite posture-holding torque for normally gripping the whole pair of tongs", "N m", minimum=0.0),
    Parameter("wrist_gain", "Posture control gain of the gripping end; does not drive the block", "N m/rad", minimum=0.0),
    Parameter("wrist_damping", "Posture damping of the gripping end", "N m s/rad", minimum=0.0),
    Parameter("phase_s", "Durations of the grip, lift, continued hold and release segments", "s", minimum=0.0),
    Parameter("settle_s", "Transient wait at the end of the fall after release", "s", minimum=0.0),
    Parameter("grip_force_n", "Normal sustained grip force on the original handle", "N", minimum=0.0),
    Parameter("lift_target_m", "Required lifted position of the operating end of the whole pair of tongs", "m", minimum=0.0),
    Parameter("lift_force_n", "Maximum manual force for lifting the whole pair of tongs", "N", minimum=0.0),
    Parameter("lift_gain", "Lift control gain", "N/m", minimum=0.0),
    Parameter("min_clearance_m", "Minimum clearance of the block lifted off the tabletop", "m", minimum=0.0),
    Parameter("max_slip_m", "Allowed slip of the block relative to the jaws during the continued hold", "m", minimum=0.0),
    Parameter("released_gap_m", "Minimum opening clearance of the jaws needed after release", "m", minimum=0.0),
    Parameter("min_table_force_n", "Minimum actual support contact force after dropping back onto the tabletop", "N", minimum=0.0),
    Parameter("table_height_tolerance_m", "Height error of the block bottom face returning to the tabletop", "m", minimum=0.0),
)


def build(p):
    t, s = p["phase_s"], p["settle_s"]
    if not 0 < s < t:
        raise ValueError("the fall-settling window must lie within the release phase")
    acts = (
        Action("lift", 0, t, "position", 0.0, p["lift_force_n"], gain=p["lift_gain"]),
        Action("grip", 0, 3 * t, "effort", p["grip_force_n"], p["grip_force_n"]),
        Action(
            "lift", t, 4 * t, "position", p["lift_target_m"], p["lift_force_n"], gain=p["lift_gain"]
        ),
    )
    # The human hand normally keeps the tool orientation, using finite torque; no constraint is added to the block and it is not driven directly.
    acts += tuple(
        Action(
            "wrist_" + axis,
            0,
            4 * t,
            "position",
            0.0,
            p["wrist_torque_nm"],
            gain=p["wrist_gain"],
            damping=p["wrist_damping"],
        )
        for axis in ("x", "y", "z")
    )
    checks = (
        Check(
            "lifted_object",
            ("BM10-F01",),
            f"min(window(signal('object.clearance_m'),{2*t},{3*t})) >= {p['min_clearance_m']}",
            "The block has been lifted off the tabletop and stays suspended",
        ),
        Check(
            "no_slip",
            ("BM10-F01",),
            "max(("
            + "+".join(
                f"(window(signal('object.grip_relative_{axis}_m'),{2*t},{3*t})-first(window(signal('object.grip_relative_{axis}_m'),{2*t},{2*t})))**2"
                for axis in ("x", "y", "z")
            )
            + f")**0.5) <= {p['max_slip_m']}",
            "During the continued hold, the 3D displacement of the block in the jaw coordinate frame does not exceed the limit",
        ),
        Check(
            "jaws_open",
            ("BM10-F04",),
            f"last(signal('jaw.gap_m')) >= {p['released_gap_m']}",
            "With only the grip force removed, the jaws open by themselves through the original elasticity",
        ),
        Check(
            "table_contact",
            ("BM10-F04",),
            f"min(window(signal('object.table_force_n'),{3*t+s},{4*t})) >= {p['min_table_force_n']}",
            "The released block actually drops back onto the original tabletop",
        ),
        Check(
            "table_height",
            ("BM10-F04",),
            f"max(abs(window(signal('object.clearance_m'),{3*t+s},{4*t}))) <= {p['table_height_tolerance_m']}",
            "The block rests at the tabletop height",
        ),
    )
    return Template(
        "BM10",
        ("BM10-F01", "BM10-F04"),
        (
            "object.clearance_m",
            "object.grip_relative_x_m",
            "object.grip_relative_y_m",
            "object.grip_relative_z_m",
            "jaw.gap_m",
            "object.table_force_n",
        ),
        (
            Trial(
                "grip_lift_hold_release",
                4 * t,
                acts,
                checks,
                sample_times=(t, 2 * t, 3 * t, 3 * t + s, 4 * t),
            ),
        ),
        description="Only the original tongs are gripped and lifted; the block is carried and released through real contact",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
