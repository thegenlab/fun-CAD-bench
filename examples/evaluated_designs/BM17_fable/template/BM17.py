# This template fixes the operation and criteria; the binding only selects native inputs/signals and fills in the frozen protocol.
# Does not construct the mechanism or advance time; all results must come from real motion recorded by the common runner.
from math import pi
from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter("loaded_drive_torque_nm", "Upper limit of the crank torque under the source loaded condition", "N m", minimum=0.001),
    Parameter(
        "load_mode",
        "Original load constitutive law: constant negative-X force or bidirectional dynamic resistance",
        "enum",
        choices=("constant_force", "dynamic_resistance"),
    ),
    Parameter("nominal_stroke_m", "Nominal full travel determined by the source crank radius and connecting rod geometry", "m", minimum=1e-6),
    Parameter("endpoint_neighborhood_m", "Neighborhood width excluded for reversal at both ends of the source nominal travel", "m", minimum=1e-6),
    Parameter("stall_speed_m_s", "Small fraction of the nominal average travel speed; frozen in advance", "m/s", minimum=1e-9),
    Parameter("startup_s", "Startup segment frozen according to the normal-input acceleration characteristics", "s", minimum=0.001),
    Parameter("cycle_s", "One round-trip period; determined by the normal crank speed", "s", minimum=0.001),
    Parameter("stroke_m", "Minimum one-way distance for each full round trip", "m", minimum=1e-06),
    Parameter("return_tol_m", "Return-to-start tolerance per period", "m", minimum=0.0),
    Parameter("drive_torque_nm", "Upper limit of the normal crank input torque", "N m", minimum=0.001),
    Parameter("speed_gain", "Crank speed control gain", "N m s/rad", minimum=0.001),
    Parameter("damping", "Crank input damping", "N m s/rad", minimum=0.0),
    Parameter("resistance_n", "Specified load resistance magnitude", "N", minimum=0.001),
    Parameter("retention_limit_m", "Allowed separation distance between the guide and the connecting rod", "m", minimum=0.0),
    Parameter("stall_limit_s", "Longest stall time allowed in the non-reversing region", "s", minimum=0.0),
)


def build(p):
    if 2 * p["endpoint_neighborhood_m"] >= p["nominal_stroke_m"]:
        raise ValueError("The reversal endpoint neighborhood must not cover the entire travel")
    if not 0 < p["stall_speed_m_s"] < p["nominal_stroke_m"] / p["cycle_s"]:
        raise ValueError("The stall speed threshold must be positive and lower than the source nominal travel speed")
    t = p["cycle_s"]
    start = p["startup_s"]
    end = start + 3 * t  # Full observation margin; at least two full round trips can be observed under any initial phase
    tasks = ("BM17-F01", "BM17-F04")
    trials = []
    # One continuous trajectory each for unloaded and specified resistance; after the frozen startup segment, measure at least two full periods.
    for loaded in (False, True):
        ids = (tasks[1],) if loaded else (tasks[0],)
        actions = [
            Action(
                "crank",
                0,
                end,
                "speed",
                2 * pi / t,
                p["loaded_drive_torque_nm"] if loaded else p["drive_torque_nm"],
                gain=p["speed_gain"],
                damping=p["damping"],
            )
        ]
        if loaded:
            actions.append(
                Action(
                    "resistance",
                    0,
                    end,
                    "effort" if p["load_mode"] == "constant_force" else "resistance",
                    -p["resistance_n"] if p["load_mode"] == "constant_force" else p["resistance_n"],
                    p["resistance_n"],
                )
            )
        checks = [
            Check(
                "two_cycles",
                ids,
                f"cycles(window(signal('slider.position_m'), {start}, {end}), {p['stroke_m']}, {p['return_tol_m']}) >= 2",
                "Measure two full round trips, with both legs reaching the travel",
            ),
            Check(
                "retained",
                ids,
                f"max(signal('mechanism.separation_m')) <= {p['retention_limit_m']}",
                "The guide and the connecting rod do not come apart",
            ),
            Check(
                "no_stall",
                ids,
                f"max(signal('slider.nonturning_stall_s')) <= {p['stall_limit_s']}",
                "No sustained stall after excluding the normal zero velocity at reversal",
            ),
        ]
        # The full cycles measurement already checks both legs and the actual return closure; the actual phase is not forced by the commanded period.
        if loaded:
            checks.append(
                Check(
                    "load_present",
                    ids,
                    f"max(abs(signal('resistance.force_n'))) >= {p['resistance_n']}",
                    "Reaches the source-specified load magnitude; the constant negative X force can assist on the return stroke",
                )
            )
            if p["load_mode"] == "dynamic_resistance":
                checks.append(
                    Check(
                        "dissipative_load",
                        ids,
                        "max(signal('resistance.power_w')) <= 0",
                        "The bidirectional dynamic resistance only dissipates energy; the return-stroke assist of the constant negative X force is not bound by this assertion",
                    )
                )
        trials.append(
            Trial(
                "loaded" if loaded else "unloaded",
                end,
                tuple(actions),
                tuple(checks),
                "Original source runs continuous reciprocation, not pumping performance",
            )
        )
    return Template(
        "BM17",
        tasks,
        (
            "slider.position_m",
            "mechanism.separation_m",
            "slider.nonturning_stall_s",
            "resistance.force_n",
            "resistance.power_w",
        ),
        tuple(trials),
        description="Piston continuous reciprocating motion and travel under the specified resistance",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
