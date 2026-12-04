"""Four-station intermittent indexing table: continuous input runs through four stations with a dwell at each. All values are frozen by the instance protocol; diagnostic examples do not represent family thresholds."""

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
        "preparation_s",
        "Preparation time of the normal continuous source input; the station must not be completed early during preparation",
        "s",
        minimum=0.0,
        default=0.0,
    ),
    Parameter(
        "phase_s", "Duration of one operation/observation phase; frozen per normal operation before the run", "s", minimum=0.01
    ),
    Parameter(
        "input_speed_rad_s",
        "Normal continuous input speed; the initial phase and the phase times must be frozen from the source cycle",
        "rad/s",
        minimum=1e-06,
    ),
    Parameter("angle_tol_rad", "Upper bound of the angle error of each specified station", "rad", minimum=0),
    Parameter("dwell_speed_rad_s", "Upper bound of the angular velocity during dwell", "rad/s", minimum=0),
    Parameter("separation_limit_m", "Maximum separation clearance of the transmission connection", "m", minimum=0),
    Parameter("input_effort_limit", "Normal operation upper limit: continuous input shaft", "N m", minimum=1e-06),
    Parameter("input_gain", "Velocity control gain: continuous input shaft", "N m s/rad", minimum=1e-06),
    Parameter("input_damping", "Velocity damping: continuous input shaft", "N m s/rad", minimum=0),
)


def build(values):
    # A missing parameter raises an error immediately; the judge only binds objects and source observations and does not decide the pass threshold.
    p = {item.name: item.resolve(values) for item in PARAMETERS}
    from math import pi

    if p["angle_tol_rad"] >= pi / 4:
        raise ValueError("The angle tolerance of the four stations must be smaller than half a station interval, so that staying at the original position cannot count as arriving at a station")
    t = p["phase_s"]
    preparation = p["preparation_s"]

    def w(name, start, end):
        # Fixed numeric times are expanded into the DSL, and the common runner saves the actual samples at the boundaries.
        if preparation:
            start += preparation
            end += preparation
        return f"window(signal('{name}'), {start}, {end})"

    ids = ("BM62-F01",)
    checks = []
    # The original task specifies four stations; the judge must not arbitrarily reduce the number of stations. If the source file differs, the original task must be reviewed first.
    for i in range(4):
        a = 2 * i * t
        target = (i + 1) * pi / 2
        checks += [
            Check(
                f"advance_{i}",
                ids,
                f"last({w('table.angle_rad',a,a+t)})-first({w('table.angle_rad',a,a+t)}) >= {pi/2-p['angle_tol_rad']}",
                "Each station indeed advances a quarter turn",
            ),
            Check(
                f"station_{i}",
                ids,
                f"max(abs({w('table.angle_rad',a+1.25*t,a+1.75*t)}-{target})) <= {p['angle_tol_rad']}",
                "Stops at the specified station, station by station",
            ),
            Check(
                f"dwell_{i}",
                ids,
                f"max(abs({w('table.speed_rad_s',a+1.25*t,a+1.75*t)})) <= {p['dwell_speed_rad_s']}",
                "Each station has a real dwell",
            ),
        ]
    checks += [
        Check(
            "continuous_input",
            ids,
            f"min({w('input.speed_rad_s',0.25*t,8*t)}) > 0",
            "The input keeps rotating continuously during the dwell",
        ),
        Check(
            "connected",
            ids,
            f"max(signal('drive.separation_m')) <= {p['separation_limit_m']}",
            "No transmission disengagement",
        ),
    ]
    if preparation:
        checks.append(
            Check(
                "preparation_no_index",
                ids,
                f"span(window(signal('table.angle_rad'), 0, {preparation})) <= {p['angle_tol_rad']}",
                "During normal preparation only the input idle travel is run; the indexing station must not be completed early",
            )
        )
    return Template(
        "BM62",
        ids,
        (),
        (
            Trial(
                "all_four_stations",
                preparation + 8 * t,
                (
                    Action(
                        "input",
                        0,
                        preparation + 8 * t,
                        "speed",
                        p["input_speed_rad_s"],
                        p["input_effort_limit"],
                        gain=p["input_gain"],
                        damping=p["input_damping"],
                    ),
                ),
                tuple(checks),
            ),
        ),
        description=__doc__,
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
