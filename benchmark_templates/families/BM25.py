# Inputs come from the frozen protocol and observations from the original mechanism; the template does not construct objects or advance the solver in its place.
from math import pi
from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter("drive_s", "Continuous drive time per level", "s", minimum=0.001),
    Parameter("coast_s", "Observation time after input removal per level", "s", minimum=0.001),
    Parameter("settle_s", "Frozen start-up transition time", "s", minimum=0.0),
    Parameter("speed_rad_s", "Target forward rotation speed of the input shaft", "rad/s", minimum=0.001),
    Parameter("drive_nm", "Finite drive torque of the input shaft", "N m", minimum=0.001),
    Parameter("speed_gain", "Input shaft speed control gain", "N m s/rad", minimum=0.001),
    Parameter("damping", "Input-end damping", "N m s/rad", minimum=0.0),
    Parameter("light_nm", "Constant-magnitude dynamic braking torque at the light-level output", "N m", minimum=0.001),
    Parameter("medium_nm", "Constant-magnitude dynamic braking torque at the medium-level output", "N m", minimum=0.001),
    Parameter("heavy_nm", "Constant-magnitude dynamic braking torque at the heavy-level output", "N m", minimum=0.001),
    Parameter("min_input_speed", "Minimum continuous input speed under load", "rad/s", minimum=1e-06),
    Parameter("speed_tol", "Speed error tolerance per level", "rad/s", minimum=0.0),
    Parameter("energy_tol_j", "Energy balance tolerance after input removal", "J", minimum=0.0),
    Parameter("zero_torque_tol_nm", "Measurement tolerance after the manual input is removed", "N m", minimum=0.0),
)


def build(p):
    t, c, s = p["drive_s"], p["coast_s"], p["settle_s"]
    if not 0 <= s < t or not p["light_nm"] < p["medium_nm"] < p["heavy_nm"]:
        raise ValueError("Requires a valid startup observation window and strictly increasing three-level braking")
    tasks = ("BM25-F01", "BM25-F05")
    trials = []
    for name in ("light", "medium", "heavy"):
        brake = p[name + "_nm"]
        actions = (
            Action(
                "input",
                0,
                t,
                "speed",
                p["speed_rad_s"],
                p["drive_nm"],
                gain=p["speed_gain"],
                damping=p["damping"],
            ),
            Action("output_brake", 0, t + c, "resistance", brake, brake),
        )
        checks = []
        # Each stage 3:1 reverse, total 27:1; the four real shafts are measured, and tooth counts are not taken as motion evidence.
        for previous, current in [
            ("input", "intermediate_1"),
            ("intermediate_1", "intermediate_2"),
            ("intermediate_2", "output"),
        ]:
            checks.append(
                Check(
                    f"ratio_{current}",
                    (tasks[0],),
                    f"rms(window(signal('{current}.speed_rad_s')+signal('{previous}.speed_rad_s')/3, {s}, {t})) <= {p['speed_tol']}",
                    "Each stage 3:1 reverse reduction",
                )
            )
        checks += [
            Check(
                "total_ratio",
                (tasks[0],),
                f"rms(window(signal('output.speed_rad_s')+signal('input.speed_rad_s')/27, {s}, {t})) <= {p['speed_tol']}",
                "Total reduction ratio 27:1",
            ),
            Check(
                "continuous_input",
                tasks,
                f"min(window(signal('input.speed_rad_s'), {s}, {t})) >= {p['min_input_speed']}",
                "Sustained driving under the specified resistance at each level",
            ),
            Check(
                "continuous_output",
                tasks,
                f"min(-window(signal('output.speed_rad_s'), {s}, {t})) >= {p['min_input_speed']/27}",
                "The output keeps rotating in the correct direction",
            ),
            Check(
                "input_removed",
                (tasks[1],),
                f"abs(last(window(signal('input.manual_torque_nm'), {t}, {t+c}))) <= {p['zero_torque_tol_nm']}",
                "At the final moment confirm that the manual input is withdrawn; speed control does not continue after the Action ends",
            ),
            Check(
                "brake_dissipates",
                (tasks[1],),
                "max(signal('brake.power_w')) <= 0",
                "The braking can only consume energy",
            ),
            Check(
                "natural_deceleration",
                (tasks[1],),
                f"last(window(signal('mechanism.energy_j'), {t}, {t+c}))-first(window(signal('mechanism.energy_j'), {t}, {t+c})) <= {p['energy_tol_j']}",
                "After the input is removed the total mechanical energy must not increase",
            ),
            Check(
                "coast_energy_balance",
                (tasks[1],),
                f"abs(last(window(signal('mechanism.energy_j'), {t}, {t+c}))-first(window(signal('mechanism.energy_j'), {t}, {t+c}))+integral(window(signal('mechanism.dissipation_w'), {t}, {t+c}))) <= {p['energy_tol_j']}",
                "The deceleration agrees with the remaining energy of the original mechanism and all dissipation",
            ),
        ]
        trials.append(
            Trial(
                name,
                t + c,
                actions,
                tuple(checks),
                "Driving and the natural deceleration after release proceed continuously; the constant-magnitude dynamic braking provides no static friction locking",
            )
        )
    return Template(
        "BM25",
        tasks,
        (
            "input.speed_rad_s",
            "intermediate_1.speed_rad_s",
            "intermediate_2.speed_rad_s",
            "output.speed_rad_s",
            "input.manual_torque_nm",
            "brake.power_w",
            "mechanism.energy_j",
            "mechanism.dissipation_w",
        ),
        tuple(trials),
        description="Three-stage reduction under three load levels and energy evolution after the input is removed",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
