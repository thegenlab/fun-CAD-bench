# Fixed continuous usage process; each check reads the real state, and the judge may not delete tasks or fill in pass values.
from math import pi
from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter(
        "input_motion",
        "Real coordinate type of the normal counting input",
        "1",
        choices=("translation", "rotation"),
        default="translation",
    ),
    Parameter("stroke_rad", "Full swing angle of the rotation input", "rad", minimum=0.000001),
    Parameter("torque_nm", "Upper limit of normal torque for the rotation input", "N m", minimum=0.000001),
    Parameter("rotary_gain", "Rotation input position gain", "N m/rad", minimum=0.000001),
    Parameter("rotary_damping", "Rotation input velocity damping", "N m s/rad", minimum=0),
    Parameter("phase_s", "Observation time for each forward push, pull back and release", "s", minimum=0.001),
    Parameter("stroke_m", "Full forward push travel of the original push rod", "m", minimum=1e-06),
    Parameter("force_n", "Upper limit of the normal operating force of the push rod", "N", minimum=0.001),
    Parameter("gain", "Push rod position control gain", "N/m", minimum=0.001),
    Parameter("damping", "Push rod input damping", "N s/m", minimum=0.0),
    Parameter("detent_tol_rad", "Tolerance of the actual angle deviation of the read digit", "rad", minimum=0.0),
)


def build(p):
    motion = p.get("input_motion", "translation")
    if motion not in ("translation", "rotation"):
        raise ValueError("Unknown counting input motion type")
    stroke = p["stroke_rad"] if motion == "rotation" else p["stroke_m"]
    effort = p["torque_nm"] if motion == "rotation" else p["force_n"]
    gain = p["rotary_gain"] if motion == "rotation" else p["gain"]
    damping = p["rotary_damping"] if motion == "rotation" else p["damping"]
    t = p["phase_s"]
    tasks = ("BM19-F01", "BM19-F07")
    actions = []
    checks = [
        Check(
            "initial_zero",
            tasks,
            f"max(abs(window(signal('display.value'), 0, {t}))) == 0",
            "The source starts from 00, and must not change by itself when initially not operated",
        )
    ]
    # Twenty consecutive forward push/pull-back/release cycles, explicitly crossing 09 to 10 and 19 to 20.
    for i in range(20):
        a = (1 + 3 * i) * t
        target = i + 1
        actions += [
            Action("pushrod", a, a + t, "position", stroke, effort, gain=gain, damping=damping),
            Action("pushrod", a + t, a + 2 * t, "position", 0, effort, gain=gain, damping=damping),
        ]
        checks += [
            Check(
                f"one_increment_{i}",
                (tasks[0],),
                f"last(window(signal('display.value'), {a}, {a+t})) == {target}",
                "Each forward push adds only one",
            ),
            Check(
                f"units_{i}",
                (tasks[0],),
                f"last(window(signal('units.digit'), {a}, {a+t})) == {target%10}",
                "Units digit goes to the correct number and returns to zero on carry",
            ),
            Check(
                f"tens_{i}",
                (tasks[0],),
                f"last(window(signal('tens.digit'), {a}, {a+t})) == {target//10}",
                "Tens digit adds one only when it should carry",
            ),
            Check(
                f"no_reverse_{i}",
                (tasks[0],),
                f"max(abs(window(signal('display.value'), {a+t}, {a+2*t})-{target})) == 0",
                "No counting down or extra counting during the pull-back",
            ),
            Check(
                f"released_stable_{i}",
                (tasks[1],),
                f"max(abs(window(signal('display.value'), {a+2*t}, {a+3*t})-{target})) == 0",
                "No self-change after release",
            ),
            Check(
                f"seated_{i}",
                tasks,
                f"max(window(signal('display.detent_error_rad'), {a+2*t}, {a+3*t})) <= {p['detent_tol_rad']}",
                "The stable reading corresponds to an actual code position, without using rounding to hide half a tooth",
            ),
        ]
    return Template(
        "BM19",
        tasks,
        ("display.value", "units.digit", "tens.digit", "display.detent_error_rad"),
        (
            Trial(
                "count_00_through_20",
                61 * t,
                tuple(actions),
                tuple(checks),
                "The same model is operated continuously, and the counter must not be reset each time",
            ),
        ),
        description="Increment by one each time, two tens carries, pull-back and release stable",
        variant=motion,
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
