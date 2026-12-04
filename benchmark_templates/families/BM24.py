# Normal operation of the original bolt door: pushed while locked, then the same door edge is pushed again after the bolt is extracted; the original mechanical constraints are not changed.
from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter(
        "door_input_kind",
        "Source normal door-opening input: edge force or manual torque",
        "enum",
        choices=("edge_force", "torque"),
    ),
    Parameter(
        "pin_open_state",
        "Source operating requirement during door opening: keep holding the extracted bolt or release it",
        "enum",
        choices=("manual_hold", "released"),
    ),
    Parameter("phase_s", "Single-segment operation/observation duration", "s", minimum=0.001),
    Parameter("pin_insert_m", "Source bolt-inserted coordinate", "m"),
    Parameter("pin_withdraw_m", "Source normal extraction coordinate", "m"),
    Parameter("pin_force_n", "Upper limit of the bolt manual force", "N", minimum=0.001),
    Parameter("pin_gain", "Bolt position gain", "N/m", minimum=0.001),
    Parameter("pin_damping", "Bolt input damping", "N s/m", minimum=0.0),
    Parameter("door_locked_effort", "Source normal force or torque applied in the door-locking test", "N or N m", minimum=0.001),
    Parameter(
        "door_open_effort", "Source normal force or torque applied at the same input end after unlocking", "N or N m", minimum=0.001
    ),
    Parameter("door_open_rad", "Specified minimum opening angle", "rad", minimum=0.001),
    Parameter("locked_limit_rad", "Door angle play allowed while locked", "rad", minimum=0.0),
    Parameter("pin_tol_m", "Bolt seating tolerance", "m", minimum=0.0),
    Parameter("separation_limit_m", "Separation allowed in the limited support region", "m", minimum=0.0),
)


def build(p):
    t = p["phase_s"]
    tasks = ("BM24-F01", "BM24-F02")
    if p["pin_insert_m"] == p["pin_withdraw_m"]:
        raise ValueError("The insertion and extraction coordinates must be different")
    pin = lambda a, b, q: Action(
        "pin", a, b, "position", q, p["pin_force_n"], gain=p["pin_gain"], damping=p["pin_damping"]
    )
    actions = [
        pin(0, t, p["pin_insert_m"]),
        Action("door", t, 2 * t, "effort", p["door_locked_effort"], p["door_locked_effort"]),
        pin(2 * t, 4 * t if p["pin_open_state"] == "manual_hold" else 3 * t, p["pin_withdraw_m"]),
        Action("door", 3 * t, 4 * t, "effort", p["door_open_effort"], p["door_open_effort"]),
    ]
    checks = (
        Check(
            "inserted",
            (tasks[0],),
            f"abs(last(window(signal('pin.position_m'),0,{t}))-{p['pin_insert_m']}) <= {p['pin_tol_m']}",
            "The bolt is actually seated",
        ),
        Check(
            "locked",
            (tasks[0],),
            f"max(abs(window(signal('door.angle_rad'),{t},{2*t}))) <= {p['locked_limit_rad']}",
            "The normal door-opening force without holding the bolt is blocked by the original pin/latch",
        ),
        Check(
            "withdrawn",
            (tasks[1],),
            f"abs(last(window(signal('pin.position_m'),{2*t},{3*t}))-{p['pin_withdraw_m']}) <= {p['pin_tol_m']}",
            "Normal bolt extraction clears the latch",
        ),
        Check(
            "opened",
            (tasks[1],),
            f"last(signal('door.angle_rad')) >= {p['door_open_rad']}",
            "The original source requires a minimum opening angle, with no implicit overshoot prohibition added",
        ),
        Check(
            "supported",
            tasks,
            f"max(signal('supports.separation_m')) <= {p['separation_limit_m']}",
            "The door hinge axis and the bolt guide do not come apart",
        ),
    )
    return Template(
        "BM24",
        tasks,
        ("pin.position_m", "door.angle_rad", "supports.separation_m"),
        (Trial("lock_unlock_open", 4 * t, tuple(actions), checks),),
        variant=p["door_input_kind"] + "_" + p["pin_open_state"],
        description="The input type and whether it is hand-held are determined by the original source normal operation, and all functions are still mandatory tests",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
