"""Interchangeable-tune music box: normal power supply, sequential plucking recovery, stopping, and solid tune score swapping. All values are frozen by the instance protocol; diagnostic examples do not represent family thresholds."""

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
        "pluck_motion_min_m",
        "Minimum actual movement of the reed relative to its pre-contact position during real pin contact",
        "m",
        minimum=1e-12,
    ),
    Parameter(
        "wind_release",
        "The stop lever may be released at the same time during winding, or only after winding is complete",
        "1",
        choices=("simultaneous", "after_winding"),
        default="simultaneous",
    ),
    Parameter(
        "phase_s", "Duration of one operation/observation phase; frozen per normal operation before the run", "s", minimum=0.01
    ),
    Parameter("song", "The solid score played first; another one must be swapped in afterwards", "1", choices=("A", "B")),
    Parameter(
        "power_mode",
        "Normal power supply mode; after winding, the manual input is removed and the source spring motor is kept",
        "1",
        choices=("continuous", "wind"),
    ),
    Parameter("power_turn_rad", "Normal winding target angle", "rad", minimum=1e-06),
    Parameter("power_torque_nm", "Normal input torque for continuous power supply", "N m", minimum=1e-06),
    Parameter("score_a_m", "Normal installation part coordinate of score A", "m"),
    Parameter("score_b_m", "Normal installation part coordinate of score B", "m"),
    Parameter("stop_on_rad", "Normal stop part operation angle", "rad"),
    Parameter("stop_off_rad", "Resume playing operation angle", "rad"),
    Parameter("score_rotation_min_rad", "Minimum score travel per tune played", "rad", minimum=1e-06),
    Parameter("score_speed_min_rad_s", "Minimum rhythm speed for stable playing", "rad/s", minimum=1e-06),
    Parameter("score_speed_max_rad_s", "Maximum rhythm speed for stable playing", "rad/s", minimum=1e-06),
    Parameter("stop_speed_max_rad_s", "Residual speed allowed after stopping", "rad/s", minimum=0),
    Parameter(
        "phase_gap_tol_rad", "Maximum event phase difference when plucking in the real score pin sequence", "rad", minimum=0
    ),
    Parameter(
        "restore_tol_m", "Tolerance on the residual displacement closest to the free position between two actual pluckings", "m", minimum=0
    ),
    Parameter("pluck_min_count", "Minimum number of real pluckings per tune, integer at least 2", "1", minimum=2),
    Parameter(
        "power_effort_limit", "Normal operation upper limit: normal power supply or winding input", "N m", minimum=1e-06
    ),
    Parameter(
        "power_gain", "Position control gain: normal power supply or winding input", "N m/rad", minimum=1e-06
    ),
    Parameter("power_damping", "Velocity damping: normal power supply or winding input", "N m s/rad", minimum=0),
    Parameter("stop_effort_limit", "Normal operation upper limit: actual stop part", "N m", minimum=1e-06),
    Parameter("stop_gain", "Position control gain: actual stop part", "N m/rad", minimum=1e-06),
    Parameter("stop_damping", "Velocity damping: actual stop part", "N m s/rad", minimum=0),
    Parameter(
        "score_change_effort_limit",
        "Normal operation upper limit: normal solid score removal and installation path",
        "N",
        minimum=1e-06,
    ),
    Parameter(
        "score_change_gain",
        "Position control gain: normal solid score removal and installation path",
        "N/m",
        minimum=1e-06,
    ),
    Parameter(
        "score_change_damping", "Velocity damping: normal solid score removal and installation path", "N s/m", minimum=0
    ),
)


def build(values):
    # A missing parameter raises an error immediately; the judge only binds objects and source observations and does not decide the pass threshold.
    mode = next(x for x in PARAMETERS if x.name == "power_mode").resolve(values)
    unused = (
        {"power_torque_nm"}
        if mode == "wind"
        else {
            "wind_release",
            "power_turn_rad",
            "power_effort_limit",
            "power_gain",
            "power_damping",
        }
    )
    p = {
        item.name: item.resolve(values)
        for item in PARAMETERS
        if item.name not in unused
    }
    t = p["phase_s"]
    if (
        p["score_speed_max_rad_s"] < p["score_speed_min_rad_s"]
        or p["stop_speed_max_rad_s"] >= p["score_speed_min_rad_s"]
    ):
        raise ValueError("The playing speed range and the stop tolerance must be distinct from each other")

    def drive(port, start, end, target):
        # Finite-force position operation of the real input end; no desired trajectory is set for the output part.
        return Action(
            port,
            start,
            end,
            "position",
            target,
            p[port + "_effort_limit"],
            gain=p[port + "_gain"],
            damping=p[port + "_damping"],
        )

    def w(name, start, end):
        # Fixed numeric times are expanded into the DSL, and the common runner saves the actual samples at the boundaries.
        return f"window(signal('{name}'), {start}, {end})"

    if int(p["pluck_min_count"]) != p["pluck_min_count"]:
        raise ValueError("The number of pluckings must be an integer")
    ids = ("W12-F01", "W12-F06")
    actions, checks = [], []
    songs = (p["song"], "B" if p["song"] == "A" else "A")
    wind_stopped = mode == "wind" and p["wind_release"] == "after_winding"
    extra = t if wind_stopped else 0.0
    period = 7 * t + extra
    for i, song in enumerate(songs):
        a = period * i
        code = 1 if song == "A" else 2
        # The score is installed normally in the stopped state and then started; the winding path applies manual input only in the preparation phase.
        actions += [
            drive("stop", a, a + 3 * t if wind_stopped else a + t, p["stop_on_rad"]),
            drive(
                "score_change",
                a + t,
                a + 2 * t,
                p["score_a_m"] if song == "A" else p["score_b_m"],
            ),
            drive("stop", a + 2 * t + extra, a + 3 * t + extra, p["stop_off_rad"]),
        ]
        if p["power_mode"] == "wind":
            actions.append(
                drive("power", a + 2 * t, a + 3 * t, (i + 1) * p["power_turn_rad"])
            )
        else:
            actions.append(
                Action(
                    "power",
                    a + 3 * t + extra,
                    a + 6 * t + extra,
                    "effort",
                    p["power_torque_nm"],
                    p["power_torque_nm"],
                )
            )
        actions.append(
            drive("stop", a + 6 * t + extra, a + 7 * t + extra, p["stop_on_rad"])
        )
        task = ("W12-F01",) if i == 0 else ("W12-F06",)
        checks += [
            Check(
                f"stopped_during_change_{i}",
                task,
                f"max(abs({w('score.speed_rad_s',a+1.25*t,a+1.75*t)})) <= {p['stop_speed_max_rad_s']}",
                "The score is swapped only after it has stopped",
            ),
            Check(
                f"installed_{i}",
                task,
                f"last({w('score.installed_id',a+t,a+2*t)}) == {code}",
                "The correct solid score is actually seated in place",
            ),
            Check(
                f"rotation_{i}",
                task,
                f"last({w('score.angle_rad',a+3*t+extra,a+6*t+extra)})-first({w('score.angle_rad',a+3*t+extra,a+6*t+extra)}) >= {p['score_rotation_min_rad']}",
                "The score actually travels in the normal direction",
            ),
            Check(
                f"rhythm_min_{i}",
                task,
                f"min({w('score.speed_rad_s',a+3.25*t+extra,a+5.75*t+extra)}) >= {p['score_speed_min_rad_s']}",
                "Rhythm is not below the protocol lower limit",
            ),
            Check(
                f"rhythm_max_{i}",
                task,
                f"max({w('score.speed_rad_s',a+3.25*t+extra,a+5.75*t+extra)}) <= {p['score_speed_max_rad_s']}",
                "Rhythm does not exceed the protocol upper limit",
            ),
            Check(
                f"plucked_{i}",
                task,
                f"last({w('sound.pluck_count',a+3*t+extra,a+6*t+extra)})-first({w('sound.pluck_count',a+3*t+extra,a+6*t+extra)}) >= {p['pluck_min_count']}",
                "Sounding parts plucked by real contact",
            ),
            Check(
                f"correct_tine_{i}",
                task,
                f"max(abs({w('sound.event_pin_note_id',a+3*t+extra,a+6*t+extra)}-{w('sound.event_tine_note_id',a+3*t+extra,a+6*t+extra)})) == 0",
                "Score pins pluck the corresponding note parts",
            ),
            Check(
                f"order_{i}",
                task,
                f"max(abs({w('sound.event_phase_gap_rad',a+3*t+extra,a+6*t+extra)})) <= {p['phase_gap_tol_rad']}",
                "Plucking order corresponds to the actual score geometry",
            ),
            Check(
                f"restored_{i}",
                task,
                f"max({w('sound.restore_error_m',a+3*t+extra,a+6*t+extra)}) <= {p['restore_tol_m']}",
                "The sounding part recovered close to the free position between two actual pluckings",
            ),
            Check(
                f"repluck_{i}",
                task,
                f"last({w('sound.repluck_count',a+3*t+extra,a+6*t+extra)})-first({w('sound.repluck_count',a+3*t+extra,a+6*t+extra)}) >= 1",
                "At least one sounding part can sound again",
            ),
            Check(
                f"stop_{i}",
                ("W12-F01",),
                f"max(abs({w('score.speed_rad_s',a+6.25*t+extra,a+6.75*t+extra)})) <= {p['stop_speed_max_rad_s']}",
                "After normal stopping, the score actually stops",
            ),
        ]
    # The original F06 also requires recognizing the melody on the physical unit; when no listening-check evidence is received, the whole item cannot be passed by mechanical criteria instead.
    checks.append(
        Check(
            "recognizable_melody",
            ("W12-F06",),
            "",
            "The melody after swapping can be recognized by listening to the physical unit",
            evidence="manual",
        )
    )
    return Template(
        "W12",
        ids,
        (),
        (Trial("play_stop_change_play", 2 * period, tuple(actions), tuple(checks)),),
        description=__doc__,
        variant=p["song"]
        + "_"
        + p["power_mode"]
        + ("_wind_before_release" if wind_stopped else ""),
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
