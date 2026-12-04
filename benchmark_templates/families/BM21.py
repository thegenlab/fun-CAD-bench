# Fixed continuous usage process; each check reads the real state, and the judge may not delete tasks or fill in pass values.
from math import pi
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
        "reset_motion",
        "Real reset operation type of the heavy-lift timer",
        "1",
        choices=("translation", "rotation"),
        default="translation",
    ),
    Parameter("reset_target_rad", "Normally crank backward to reset to the original assembly angle", "rad"),
    Parameter("reset_torque_nm", "Upper limit of the normal crank reset torque", "N m", minimum=0.001),
    Parameter("reset_rotary_gain", "Crank reset position gain", "N m/rad", minimum=0.001),
    Parameter("reset_rotary_damping", "Crank reset input damping", "N m s/rad", minimum=0.0),
    Parameter(
        "mechanism_kind",
        "Gravity energy storage mode: lifting a weight or a spool rolling down the track",
        "1",
        choices=("lifted_weight", "rolling_spool"),
        default="lifted_weight",
    ),
    Parameter("reset_duration_s", "Duration of the real manual reset", "s", minimum=0.001),
    Parameter("reset_wait_s", "Wait from completion of the first observation to the start of reset", "s", minimum=0),
    Parameter(
        "spool_reset_force_n", "Force of manually pushing the spool back against the track direction", "N", minimum=0.000001
    ),
    Parameter("flag_reset_rad", "Source joint target angle of the normal reset flag", "rad"),
    Parameter("flag_reset_torque_nm", "Normal maximum torque of the flag reset", "N m", minimum=0.000001),
    Parameter("flag_reset_gain", "Flag reset position gain", "N m/rad", minimum=0.000001),
    Parameter("flag_reset_damping", "Flag reset velocity damping", "N m s/rad", minimum=0),
    Parameter("spool_home_m", "Reset coordinate of the spool relative to the original start reference point", "m"),
    Parameter("spool_home_tol_m", "Reset position tolerance", "m", minimum=0),
    Parameter("spool_min_run_m", "Minimum along-track displacement for each autonomous roll-down", "m", minimum=0.000001),
    Parameter(
        "flag_visible_displacement_m", "Visible displacement threshold of the real flag COM", "m", minimum=0.000001
    ),
    Parameter("phase_s", "Normal operation duration for lifting the weight and resetting", "s", minimum=0.001),
    Parameter("lift_m", "Source vertical position after the counterweight is raised", "m", minimum=1e-06),
    Parameter("lift_force_n", "Upper limit of the normal weight-lifting force", "N", minimum=0.001),
    Parameter("lift_gain", "Weight-lifting position gain", "N/m", minimum=0.001),
    Parameter("lift_damping", "Weight-lifting input damping", "N s/m", minimum=0.0),
    Parameter("reset_m", "Normal operation travel of the original reset part", "m", minimum=1e-06),
    Parameter("reset_force_n", "Upper limit of the reset operating force", "N", minimum=0.001),
    Parameter("reset_gain", "Reset position gain", "N/m", minimum=0.001),
    Parameter("reset_damping", "Reset input damping", "N s/m", minimum=0.0),
    Parameter("earliest_s", "Earliest time a trigger is allowed after release", "s", minimum=0.001),
    Parameter("latest_s", "Latest time a trigger is allowed after release", "s", minimum=0.001),
    Parameter("visible_hold_s", "Observation time the flag stays visible after the trigger", "s", minimum=0.001),
    Parameter(
        "visible_angle_rad", "Minimum actual angle required for the flag to enter the visible zone", "rad", minimum=1e-06
    ),
    Parameter("lift_tol_m", "Counterweight raised position tolerance", "m", minimum=0.0),
    Parameter("min_fall_m", "Minimum real descent of the counterweight during autonomous running", "m", minimum=1e-06),
)


def _rolling_spool(p):
    # The original machine is already in a reachable reset posture; the first run is fully autonomous, after which the spool is actually pushed and the flag reset before release.
    observe = p["latest_s"] + p["visible_hold_s"]
    reset_start = observe + p["reset_wait_s"]
    release = reset_start + p["reset_duration_s"]
    end = release + observe
    acts = (
        Action(
            "spool_reset",
            reset_start,
            release,
            "effort",
            p["spool_reset_force_n"],
            p["spool_reset_force_n"],
        ),
        Action(
            "flag_reset",
            reset_start,
            release,
            "position",
            p["flag_reset_rad"],
            p["flag_reset_torque_nm"],
            gain=p["flag_reset_gain"],
            damping=p["flag_reset_damping"],
        ),
    )
    checks = []
    for label, start, finish, task in [
        ("first", 0.0, observe, "BM21-F01"),
        ("after_manual_reset", release, end, "BM21-F06"),
    ]:
        ids = (task,)
        checks += [
            Check(
                label + "_ready",
                ids,
                f"abs(first(window(signal('spool.position_m'),{start},{finish}))-{p['spool_home_m']}) <= {p['spool_home_tol_m']}",
                "The source spool is truly at a runnable starting point",
            ),
            Check(
                label + "_self_run",
                ids,
                f"last(window(signal('spool.position_m'),{start},{finish}))-first(window(signal('spool.position_m'),{start},{finish})) >= {p['spool_min_run_m']}",
                "After the human force is removed, it truly rolls down along the track",
            ),
            Check(
                label + "_not_early",
                ids,
                f"last(window(signal('trigger.first_since_reset_s'),{start},{finish})) >= {start+p['earliest_s']}",
                "The real first trigger is not early",
            ),
            Check(
                label + "_on_time",
                ids,
                f"last(window(signal('trigger.first_since_reset_s'),{start},{finish})) <= {start+p['latest_s']}",
                "The real first trigger is not late",
            ),
            Check(
                label + "_visible",
                ids,
                f"min(window(signal('flag.displacement_m'),{start+p['latest_s']},{finish})) >= {p['flag_visible_displacement_m']}",
                "The actual flag stays visible after the time is reached",
            ),
        ]
    return Template(
        "BM21",
        ("BM21-F01", "BM21-F06"),
        ("spool.position_m", "trigger.first_since_reset_s", "flag.displacement_m"),
        (Trial("two_rolling_runs_with_manual_reset", end, acts, tuple(checks)),),
        description="The original rolling spool times autonomously at first, then is actually pushed back and the flag reset, and times autonomously again",
        variant="rolling_spool",
    )


def build(p):
    kind = p.get("mechanism_kind", "lifted_weight")
    if kind == "rolling_spool":
        if not p["earliest_s"] < p["latest_s"]:
            raise ValueError("Trigger times must be strictly ordered")
        return _rolling_spool(p)
    if kind != "lifted_weight":
        raise ValueError("Unknown gravity energy storage mode")
    if not p["earliest_s"] < p["latest_s"]:
        raise ValueError("The trigger window must be frozen before the trial and its upper and lower bounds strictly ordered")
    t = p["phase_s"]
    observe = p["latest_s"] + p["visible_hold_s"]
    tasks = ("BM21-F01", "BM21-F06")
    first_release = t
    reset_start = t + observe
    second_lift = reset_start + 2 * t
    second_release = second_lift + t
    end = second_release + observe
    reset_motion = p.get("reset_motion", "translation")
    if reset_motion not in ("translation", "rotation"):
        raise ValueError("Unknown reset operation type")
    actions = [
        Action(
            "weight_lift",
            0,
            t,
            "position",
            p["lift_m"],
            p["lift_force_n"],
            gain=p["lift_gain"],
            damping=p["lift_damping"],
        )
    ]
    if reset_motion == "rotation":
        # The original normal crank returns to the assembly angle; only the same 2t manual reset window is used, without driving the flagpole or forcing the weight.
        actions.append(
            Action(
                "reset",
                reset_start,
                reset_start + 2 * t,
                "position",
                p["reset_target_rad"],
                p["reset_torque_nm"],
                gain=p["reset_rotary_gain"],
                damping=p["reset_rotary_damping"],
            )
        )
    else:
        actions.extend(
            (
                Action(
                    "reset",
                    reset_start,
                    reset_start + t,
                    "position",
                    p["reset_m"],
                    p["reset_force_n"],
                    gain=p["reset_gain"],
                    damping=p["reset_damping"],
                ),
                Action(
                    "reset",
                    reset_start + t,
                    reset_start + 2 * t,
                    "position",
                    0,
                    p["reset_force_n"],
                    gain=p["reset_gain"],
                    damping=p["reset_damping"],
                ),
            )
        )
    actions.append(
        Action(
            "weight_lift",
            second_lift,
            second_release,
            "position",
            p["lift_m"],
            p["lift_force_n"],
            gain=p["lift_gain"],
            damping=p["lift_damping"],
        )
    )
    actions = tuple(actions)
    checks = []
    for label, release, finish, ids in [
        ("first", first_release, reset_start, (tasks[0],)),
        ("after_manual_reset", second_release, end, (tasks[1],)),
    ]:
        checks += [
            Check(
                label + "_lifted",
                ids,
                f"abs(first(window(signal('weight.position_m'), {release}, {finish}))-{p['lift_m']}) <= {p['lift_tol_m']}",
                "First raise the original counterweight to the specified position",
            ),
            Check(
                label + "_self_run",
                ids,
                f"first(window(signal('weight.position_m'), {release}, {finish}))-last(window(signal('weight.position_m'), {release}, {finish})) >= {p['min_fall_m']}",
                "After release, runs autonomously on the original gravity stored energy",
            ),
            Check(
                label + "_not_early",
                ids,
                f"last(window(signal('trigger.first_since_reset_s'), {release}, {finish})) >= {release+p['earliest_s']}",
                "The first real trigger after this reset must not be early",
            ),
            Check(
                label + "_on_time",
                ids,
                f"last(window(signal('trigger.first_since_reset_s'), {release}, {finish})) <= {release+p['latest_s']}",
                "The first real trigger is before the latest time",
            ),
            Check(
                label + "_visible",
                ids,
                f"min(window(signal('flag.angle_rad'), {release+p['latest_s']}, {finish})) >= {p['visible_angle_rad']}",
                "After the time is reached the flag stays actually visible",
            ),
        ]
    return Template(
        "BM21",
        tasks,
        ("weight.position_m", "trigger.first_since_reset_s", "flag.angle_rad"),
        (
            Trial(
                "two_runs_with_manual_reset",
                end,
                actions,
                tuple(checks),
                "The same mechanism is reset manually and timed again, with no sustained human drive during timing",
            ),
        ),
        description="Lift the weight and release for autonomous timing, visible hold at the time point, real manual reset, then timing again",
        variant="rotation_reset" if reset_motion == "rotation" else "default",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
