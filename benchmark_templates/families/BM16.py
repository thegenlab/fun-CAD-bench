"""BM16 Toggle clamping / pressing mechanism (including locking pliers and press variants): fixed test procedure; physical stepping, recording and judging are all handled by the common executor."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

# Parameters without default values must first be filled in and frozen by the protocol, and the adapter must not lower thresholds according to results.
PARAMETERS = (
    Parameter(
        "structure",
        "Mechanism structure; self-locking is specified separately by the protocol functional property",
        "1",
        choices=("clamp", "locking_pliers", "press"),
    ),
    Parameter(
        "self_locking",
        "Whether the selected variant of the original problem requires self-locking; classifying by result is not allowed",
        "1",
        choices=("required", "not_required"),
    ),
    Parameter("release_method", "Normal unlocking method of the original design; the two are mutually exclusive", "1", choices=("handle", "trigger")),
    Parameter("phase_s", "Duration of each phase: closing, loaded holding, unlocking and reclosing", "s", minimum=0.0),
    Parameter("settle_s", "Time left for the transient after each action phase completes", "s", minimum=0.0),
    Parameter("handle_close_rad", "Target handle angle for normal closing", "rad", minimum=0.0),
    Parameter("handle_open_rad", "Target handle angle for normal opening", "rad"),
    Parameter("handle_torque_nm", "Upper limit of normal handle input torque", "N m", minimum=0.0),
    Parameter("handle_gain", "Handle position control gain", "N m/rad", minimum=0.0),
    Parameter("trigger_force_n", "Operating force of the separate release trigger, used only by the trigger variant", "N", minimum=0.0),
    Parameter("reverse_force_n", "Specified force pushing open the jaw/pressure block during self-lock holding", "N", minimum=0.0),
    Parameter("resistance_n", "Specified resistance on the press head in the press variant", "N", minimum=0.0),
    Parameter("closed_gap_m", "Required maximum jaw clearance after closing", "m", minimum=0.0),
    Parameter("open_gap_m", "Minimum open clearance needed to load and unload the workpiece", "m", minimum=0.0),
    Parameter("lock_margin_m", "Minimum measured signed margin required to pass the locking geometry position", "m", minimum=0.0),
    Parameter("max_hold_drift_m", "Allowed jaw change when a reverse force is applied after release", "m", minimum=0.0),
    Parameter("min_press_stroke_m", "Required travel of each press in the press variant", "m", minimum=0.0),
    Parameter("min_press_force_n", "Required actual clamping force in the press variant", "N", minimum=0.0),
    Parameter("return_tolerance_m", "Allowed return error after repeated pressing", "m", minimum=0.0),
    Parameter("max_misalignment_rad", "Maximum deflection angle of the press head", "rad", minimum=0.0),
    Parameter("max_joint_separation_m", "Maximum allowed separation of each connection in the force transmission chain", "m", minimum=0.0),
)


def build(p):
    # Whether the clamp self-locks is determined by the task attribute and must not be inferred from the name alone; the unlocking method can only be the one the source structure already has.
    t, s = p["phase_s"], p["settle_s"]
    if not 0 < s < t:
        raise ValueError("settle_s must be within a single phase")
    locking, press = p["self_locking"] == "required", p["structure"] == "press"
    if p["structure"] == "locking_pliers" and not locking:
        raise ValueError("The selected self-locking pliers variant must keep the self-locking requirement; it must not be changed to not require self-locking because a test failed")
    ids = ["BM16-F01", "BM16-F05"]
    if locking:
        ids.append("BM16-F03")
    if press:
        ids.append("BM16-F06")
    acts = [
        Action(
            "handle",
            0,
            t,
            "position",
            p["handle_close_rad"],
            p["handle_torque_nm"],
            gain=p["handle_gain"],
        ),
        Action(
            "handle",
            3 * t,
            4 * t,
            "position",
            p["handle_close_rad"],
            p["handle_torque_nm"],
            gain=p["handle_gain"],
        ),
    ]
    if locking:
        acts.append(
            Action("jaw_reverse", t, 2 * t, "effort", p["reverse_force_n"], p["reverse_force_n"])
        )
    # Unlocking in the source way happens only after the reverse load stops; no manual handle driving force is kept in the release phase.
    if p["release_method"] == "handle":
        acts.append(
            Action(
                "handle",
                2 * t,
                3 * t,
                "position",
                p["handle_open_rad"],
                p["handle_torque_nm"],
                gain=p["handle_gain"],
            )
        )
    else:
        acts.append(
            Action(
                "release_trigger",
                2 * t,
                3 * t,
                "effort",
                p["trigger_force_n"],
                p["trigger_force_n"],
            )
        )
    checks = [
        Check(
            "close",
            ("BM16-F01",),
            f"first(window(signal('jaw.gap_m'),{t},{t})) <= {p['closed_gap_m']}",
            "Closes to the required position",
        ),
        Check(
            "release_clearance",
            ("BM16-F05",),
            f"first(window(signal('jaw.gap_m'),{3*t},{3*t})) >= {p['open_gap_m']}",
            "Has room for pick-and-place after unlocking in the source way",
        ),
        Check(
            "reclose",
            ("BM16-F05",),
            f"last(signal('jaw.gap_m')) <= {p['closed_gap_m']}",
            "Clamps again in the same continuous motion",
        ),
    ]
    if locking:
        checks += [
            Check(
                "lock_position",
                ("BM16-F01",),
                f"first(window(signal('lock.margin_m'),{t},{t})) >= {p['lock_margin_m']}",
                "Reaches the actual locked side of the source mechanism",
            ),
            Check(
                "hold_reverse",
                ("BM16-F03",),
                f"max(abs(window(signal('jaw.gap_m'),{t},{2*t})-first(window(signal('jaw.gap_m'),{t},{t})))) <= {p['max_hold_drift_m']}",
                "Still holds against the specified opening force after release",
            ),
        ]
    trials = [
        Trial(
            "close_hold_release_reclose",
            4 * t,
            tuple(acts),
            tuple(checks),
            description="Full closing, optional self-locking load, a single unlocking method, closing again",
            required_signals=("lock.margin_m",) if locking else (),
            sample_times=(t, 2 * t, 3 * t, 4 * t),
        )
    ]
    if press:
        actions, repeated = [], []
        # Repeats must run continuously on one model; a new instance reset must not mask return or accumulated deviation.
        for i in range(3):
            a = 2 * i * t
            actions += [
                Action(
                    "handle",
                    a,
                    a + t,
                    "position",
                    p["handle_close_rad"],
                    p["handle_torque_nm"],
                    gain=p["handle_gain"],
                ),
                Action(
                    "handle",
                    a + t,
                    a + 2 * t,
                    "position",
                    p["handle_open_rad"],
                    p["handle_torque_nm"],
                    gain=p["handle_gain"],
                ),
                Action("head_resistance", a, a + t, "effort", p["resistance_n"], p["resistance_n"]),
            ]
            repeated += [
                Check(
                    f"press_stroke_{i}",
                    ("BM16-F06",),
                    f"first(window(signal('head.position_m'),{a+t},{a+t}))-first(window(signal('head.position_m'),{a},{a})) >= {p['min_press_stroke_m']}",
                    "Every press stroke actually reaches the requirement",
                ),
                Check(
                    f"press_force_{i}",
                    ("BM16-F06",),
                    f"max(window(signal('head.force_n'),{a+s},{a+t})) >= {p['min_press_force_n']}",
                    "Actual clamping force reaches the requirement",
                ),
                Check(
                    f"press_return_{i}",
                    ("BM16-F06",),
                    f"abs(first(window(signal('head.position_m'),{a+2*t},{a+2*t}))-first(signal('head.position_m'))) <= {p['return_tolerance_m']}",
                    "Returns to the original position every time; the first success does not substitute for the repeats",
                ),
            ]
        repeated += [
            Check(
                "press_alignment",
                ("BM16-F06",),
                f"max(abs(signal('head.misalignment_rad'))) <= {p['max_misalignment_rad']}",
                "No noticeable deflection while pressing down",
            ),
            Check(
                "press_attachments",
                ("BM16-F06",),
                f"max(signal('joint.max_separation_m')) <= {p['max_joint_separation_m']}",
                "No disengagement; jamming is also checked as each stroke advances and retreats to the requirement",
            ),
        ]
        trials.append(
            Trial(
                "repeated_press",
                6 * t,
                tuple(actions),
                tuple(repeated),
                required_signals=(
                    "head.position_m",
                    "head.force_n",
                    "head.misalignment_rad",
                    "joint.max_separation_m",
                ),
                sample_times=tuple(i * t for i in range(7)),
            )
        )
    return Template(
        "BM16",
        tuple(ids),
        ("jaw.gap_m",),
        tuple(trials),
        description="Self-locking and press tasks are selected by frozen functional attributes; the source unlocking methods are mutually exclusive",
        variant=p["structure"] + ":" + p["self_locking"] + ":" + p["release_method"],
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
