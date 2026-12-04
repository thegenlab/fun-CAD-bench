# Inputs come from the frozen protocol and observations from the original mechanism; the template does not construct objects or advance the solver in its place.
from math import pi
from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter("empty_gap_m", "Actual clearance of the empty clip jaw when the source clothespin fully self-returns", "m", minimum=0.0),
    Parameter("phase_s", "Single-segment manual operation and release duration", "s", minimum=0.001),
    Parameter("tail_open_m", "Normal pinch travel of the source clothespin tail", "m", minimum=1e-06),
    Parameter("tail_force_n", "Upper limit of the tail pinch", "N", minimum=0.001),
    Parameter("tail_gain", "Tail position control gain", "N/m", minimum=0.001),
    Parameter("tail_damping", "Tail input damping", "N s/m", minimum=0.0),
    Parameter("specimen_out_m", "Test piece exit coordinate, clamped position is zero", "m", minimum=1e-06),
    Parameter("specimen_force_n", "Upper limit of the operating force for inserting/extracting the test piece", "N", minimum=0.001),
    Parameter("specimen_gain", "Test piece position gain", "N/m", minimum=0.001),
    Parameter("specimen_damping", "Test piece input damping", "N s/m", minimum=0.0),
    Parameter("test_load_n", "Specified external test force along the test piece slip-off direction", "N", minimum=0.001),
    Parameter("open_gap_m", "Minimum jaw opening required to place/release the test piece", "m", minimum=1e-06),
    Parameter("thickness_m", "Specified test piece thickness", "m", minimum=1e-06),
    Parameter("gap_tol_m", "Clamping thickness and empty-clip return tolerance", "m", minimum=0.0),
    Parameter("slip_limit_m", "Maximum 3D displacement allowed for the test piece from release to the end of loading", "m", minimum=0.0),
    Parameter("position_tol_m", "Test piece removal seating tolerance", "m", minimum=0.0),
)


def build(p):
    t = p["phase_s"]
    task = ("BM50-F01",)
    actions = []
    checks = []
    for i in range(3):
        a = 7 * i * t
        # Take the real position when the insertion hand force is withdrawn as the datum; the test piece must not slide first and then be re-zeroed to count as held.
        terms = [
            f"(window(signal('specimen.{axis}'),{a+2*t},{a+4*t})-first(window(signal('specimen.{axis}'),{a+2*t},{a+2*t})))**2"
            for axis in ("position_m", "position_y_m", "position_z_m")
        ]
        held_displacement = "(" + "+".join(terms) + ")**0.5"
        # No manual clamping force after the tail is released; the test piece is held by the original spring and contact.
        actions += [
            Action(
                "tail",
                a,
                a + 2 * t,
                "position",
                p["tail_open_m"],
                p["tail_force_n"],
                gain=p["tail_gain"],
                damping=p["tail_damping"],
            ),
            Action(
                "specimen",
                a + t,
                a + 2 * t,
                "position",
                0,
                p["specimen_force_n"],
                gain=p["specimen_gain"],
                damping=p["specimen_damping"],
            ),
            Action("specimen", a + 3 * t, a + 4 * t, "effort", p["test_load_n"], p["test_load_n"]),
            Action(
                "tail",
                a + 4 * t,
                a + 6 * t,
                "position",
                p["tail_open_m"],
                p["tail_force_n"],
                gain=p["tail_gain"],
                damping=p["tail_damping"],
            ),
            Action(
                "specimen",
                a + 5 * t,
                a + 6 * t,
                "position",
                p["specimen_out_m"],
                p["specimen_force_n"],
                gain=p["specimen_gain"],
                damping=p["specimen_damping"],
            ),
        ]
        checks += [
            Check(
                f"open_{i}",
                task,
                f"last(window(signal('jaw.gap_m'), {a}, {a+t})) >= {p['open_gap_m']}",
                "Pinching the tail actually opens the jaw",
            ),
            Check(
                f"inserted_{i}",
                task,
                f"abs(last(window(signal('specimen.position_m'), {a+t}, {a+2*t}))) <= {p['position_tol_m']}",
                "The specified test piece does enter the clamping zone",
            ),
            Check(
                f"clamp_{i}",
                task,
                f"abs(last(window(signal('jaw.gap_m'), {a+2*t}, {a+3*t}))-{p['thickness_m']}) <= {p['gap_tol_m']}",
                "After release, the original spring closes it onto the test piece thickness",
            ),
            Check(
                f"no_slip_{i}",
                task,
                f"max({held_displacement}) <= {p['slip_limit_m']}",
                "From release to the end of the external load, the test piece must not slip off noticeably in any direction",
            ),
            Check(
                f"released_gap_{i}",
                task,
                f"last(window(signal('jaw.gap_m'), {a+4*t}, {a+5*t})) >= {p['open_gap_m']}",
                "Pinch the tail again to release the clamp",
            ),
            Check(
                f"specimen_released_{i}",
                task,
                f"abs(last(window(signal('specimen.position_m'), {a+5*t}, {a+6*t}))-{p['specimen_out_m']}) <= {p['position_tol_m']}",
                "The test piece is actually removed with a finite force",
            ),
            Check(
                f"self_return_{i}",
                task,
                f"abs(last(window(signal('jaw.gap_m'), {a+6*t}, {a+7*t}))-{p['empty_gap_m']}) <= {p['gap_tol_m']}",
                "After releasing again, the empty clip closes and returns by itself",
            ),
        ]
    return Template(
        "BM50",
        task,
        ("jaw.gap_m", "specimen.position_m", "specimen.position_y_m", "specimen.position_z_m"),
        (
            Trial(
                "three_grip_release_cycles",
                21 * t,
                tuple(actions),
                tuple(checks),
                "Three consecutive clampings and releases on the same original mechanism",
            ),
        ),
        description="Jaw opening, release-and-clamp, release and self-return under the real test piece and load",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
