# This template fixes the operation and criteria; the binding only selects native inputs/signals and fills in the frozen protocol.
# Does not construct the mechanism or advance time; all results must come from real motion recorded by the common runner.
from math import pi
from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter("handle_open_rad", "Original handle open target coordinate, mapped to the target blade angle by the source geometry", "rad", minimum=0.0),
    Parameter("handle_close_rad", "Original handle closed target coordinate, mapped to the target blade angle by the source geometry", "rad", minimum=0.0),
    Parameter("phase_s", "Single-segment operation time; frozen according to the original source normal operation", "s", minimum=0.001),
    Parameter("effort", "Upper limit of the manual input; frozen according to normal operation", "N m", minimum=0.001),
    Parameter("gain", "Position control gain; according to the source control settings", "N m/rad", minimum=0.001),
    Parameter("damping", "Input damping; does not replace the source internal damping", "N m s/rad", minimum=0.0),
    Parameter("open_angle_rad", "Blade opening angle required by the original problem", "rad", minimum=0.001),
    Parameter("closed_angle_rad", "Closing angle required by the original problem", "rad", minimum=0.0),
    Parameter("angle_tol_rad", "Seating angle tolerance", "rad", minimum=0.0),
    Parameter("separation_limit_m", "Separation allowed at the rotating shaft", "m", minimum=0.0),
    Parameter("jam_limit_s", "Maximum stall time in the non-endpoint region", "s", minimum=0.0),
)


def build(p):
    t = p["phase_s"]
    task = ("BM51-F01",)
    actions, checks = [], []
    # All three openings and closings are driven by the original handle; it is not claimed that it can cut material.
    for i in range(3):
        a = 2 * i * t
        actions += [
            Action(
                "handle",
                a,
                a + t,
                "position",
                p["handle_open_rad"],
                p["effort"],
                gain=p["gain"],
                damping=p["damping"],
            ),
            Action(
                "handle",
                a + t,
                a + 2 * t,
                "position",
                p["handle_close_rad"],
                p["effort"],
                gain=p["gain"],
                damping=p["damping"],
            ),
        ]
        for label, start, end, target in [
            ("open", a, a + t, p["open_angle_rad"]),
            ("close", a + t, a + 2 * t, p["closed_angle_rad"]),
        ]:
            checks.append(
                Check(
                    f"{label}_{i}",
                    task,
                    f"abs(last(window(signal('blades.angle_rad'), {start}, {end}))-{target}) <= {p['angle_tol_rad']}",
                    "The opening and closing angles of the original problem are reached every time",
                )
            )
    checks += [
        Check(
            "pivot_retention",
            task,
            f"max(signal('pivot.separation_m')) <= {p['separation_limit_m']}",
            "The rotating shaft does not come apart",
        ),
        Check(
            "no_jam",
            task,
            f"max(signal('blades.nonendpoint_stall_s')) <= {p['jam_limit_s']}",
            "After excluding the endpoint dwell, there is no sustained jamming from mutual collision",
        ),
    ]
    return Template(
        "BM51",
        task,
        ("blades.angle_rad", "pivot.separation_m", "blades.nonendpoint_stall_s"),
        (Trial("repeat_open_close", 6 * t, tuple(actions), tuple(checks)),),
        description="Three consecutive scissor openings and closings, without adding a material-cutting task",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
