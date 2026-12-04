# Inputs come from the frozen protocol and observations from the original mechanism; the template does not construct objects or advance the solver in its place.
from math import pi
from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter(
        "crank_bias_nm",
        "Source-declared feed-forward hand torque for supporting the load; counted within the same total hand force limit, withdrawn on release",
        "N m",
        default=0.0,
    ),
    Parameter(
        "payout_mode",
        "Whether normal rope payout is dynamic friction braking or a hand-limited force following the speed",
        "enum",
        choices=("resistance", "speed_control"),
        default="resistance",
    ),
    Parameter("payout_speed_rad_s", "Negative handle target speed during controlled rope payout", "rad/s"),
    Parameter("phase_s", "Single-segment operation and hold time", "s", minimum=0.001),
    Parameter("crank_speed_rad_s", "Normal winding speed target", "rad/s", minimum=0.001),
    Parameter("crank_nm", "Upper limit of the normal hand-crank torque", "N m", minimum=0.001),
    Parameter("crank_gain", "Handle speed gain", "N m s/rad", minimum=0.001),
    Parameter("crank_damping", "Handle manual damping", "N m s/rad", minimum=0.0),
    Parameter("reverse_nm", "Specified reverse handle test torque", "N m", minimum=0.001),
    Parameter("release_angle_rad", "Normal unlock operating part travel", "rad", minimum=1e-06),
    Parameter("release_nm", "Upper limit of the unlock operating torque", "N m", minimum=0.001),
    Parameter("release_gain", "Unlock position control gain", "N m/rad", minimum=0.001),
    Parameter("release_damping", "Unlock input damping", "N m s/rad", minimum=0.0),
    Parameter("payout_brake_nm", "Finite dynamic braking provided by the handle during rope payout", "N m", minimum=0.001),
    Parameter("load_mass_kg", "Real suspended load mass specified by the original problem", "kg", minimum=0.001),
    Parameter("mass_tol_kg", "Load mass reading tolerance", "kg", minimum=0.0),
    Parameter("wind_distance_m", "Specified minimum load lift distance when winding the rope", "m", minimum=1e-06),
    Parameter("payout_distance_m", "Minimum distance required for controlled payout", "m", minimum=1e-06),
    Parameter("max_payout_speed_m_s", "Maximum allowed speed of controlled rope payout", "m/s", minimum=0.001),
    Parameter("slip_limit_m", "Maximum load descent distance during the backstop period", "m", minimum=0.0),
    Parameter("backlash_rad", "Maximum drum back-rotation angle during the backstop period", "rad", minimum=0.0),
)


def build(p):
    t = p["phase_s"]
    tasks = ("BM52-F01", "BM52-F03", "BM52-F05")

    def crank(a, b, speed):
        return Action(
            "crank",
            a,
            b,
            "speed",
            speed,
            p["crank_nm"],
            gain=p["crank_gain"],
            damping=p["crank_damping"],
            bias_effort=p["crank_bias_nm"],
        )

    actions = [
        crank(0, t, p["crank_speed_rad_s"]),
        Action("crank", 2 * t, 3 * t, "effort", -p["reverse_nm"], p["reverse_nm"]),
        Action(
            "release",
            3 * t,
            5 * t,
            "position",
            p["release_angle_rad"],
            p["release_nm"],
            gain=p["release_gain"],
            damping=p["release_damping"],
        ),
        Action(
            "release",
            5 * t,
            6 * t,
            "position",
            0,
            p["release_nm"],
            gain=p["release_gain"],
            damping=p["release_damping"],
        ),
        crank(7 * t, 8 * t, p["crank_speed_rad_s"]),
    ]
    if p["payout_mode"] == "speed_control":
        if p["payout_speed_rad_s"] >= 0:
            raise ValueError("The payout target must be opposite to forward winding")
        # A person first limits the payout speed and holds first when the check is restored; after 6t everyone lets go, to verify the actual ratchet holding.
        actions += [crank(3 * t, 5 * t, p["payout_speed_rad_s"]), crank(5 * t, 6 * t, 0.0)]
    else:
        actions.append(
            Action("crank", 3 * t, 6 * t, "resistance", p["payout_brake_nm"], p["payout_brake_nm"])
        )
    checks = [
        Check(
            "prescribed_load",
            tasks,
            f"max(abs(signal('load.mass_kg')-{p['load_mass_kg']})) <= {p['mass_tol_kg']}",
            "The original suspended mass matches the problem; gravity is kept, and no duplicate load is added",
        ),
        Check(
            "wind",
            (tasks[0],),
            f"last(window(signal('load.height_m'), 0, {t}))-first(signal('load.height_m')) >= {p['wind_distance_m']}",
            "The handle actually lifts the load through the original transmission and the drum",
        ),
        Check(
            "payout",
            (tasks[2],),
            f"first(window(signal('load.height_m'), {4*t}, {5*t}))-last(window(signal('load.height_m'), {4*t}, {5*t})) >= {p['payout_distance_m']}",
            "After normal unlocking the rope is actually paid out",
        ),
        Check(
            "payout_controlled",
            (tasks[2],),
            f"max(abs(window(signal('load.speed_m_s'), {3*t}, {6*t}))) <= {p['max_payout_speed_m_s']}",
            "Speed is controlled from backstop release to recovery",
        ),
        Check(
            "rewind",
            (tasks[2],),
            f"last(signal('load.height_m'))-first(window(signal('load.height_m'), {7*t}, {8*t})) >= {p['wind_distance_m']}",
            "After the backstop re-engages, winding can still continue",
        ),
    ]
    for label, a, b, ids in [
        ("stop_and_reverse", t, 3 * t, (tasks[1],)),
        ("reengaged", 6 * t, 7 * t, (tasks[2],)),
    ]:
        checks += [
            Check(
                label + "_load",
                ids,
                f"first(window(signal('load.height_m'), {a}, {b}))-min(window(signal('load.height_m'), {a}, {b})) <= {p['slip_limit_m']}",
                "Relies on the original ratchet to hold the load, which must not slide down",
            ),
            Check(
                label + "_drum",
                ids,
                f"first(window(signal('drum.angle_rad'), {a}, {b}))-min(window(signal('drum.angle_rad'), {a}, {b})) <= {p['backlash_rad']}",
                "The drum must not reverse beyond the allowed clearance",
            ),
        ]
    return Template(
        "BM52",
        tasks,
        ("load.mass_kg", "load.height_m", "load.speed_m_s", "drum.angle_rad"),
        (
            Trial(
                "wind_hold_release_reengage",
                8 * t,
                tuple(actions),
                tuple(checks),
                "The whole segment keeps the same hanging load, rope and ratchet state",
            ),
        ),
        description="Wind in, stop/reverse-rotation check, controlled rope payout, restore the check and wind in again",
        variant=p["payout_mode"],
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
