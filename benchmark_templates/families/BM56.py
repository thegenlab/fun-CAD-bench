"""Full-travel ratchet crimping tool: loaded half-travel holding, release at the end, natural reopening and repetition. All values are frozen by the instance protocol; diagnostic examples do not represent family thresholds."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter("load_tolerance_n", "Allowed deviation of the measured value of the specified load; frozen by the load and measurement protocol", "N", minimum=0),
    Parameter("phase_s", "Duration of one operation/observation phase; frozen per normal operation before the run", "s", minimum=0.01),
    Parameter("half_handle_rad", "Normal handle angle that reaches about half travel", "rad"),
    Parameter("full_handle_rad", "Handle target for a full squeeze", "rad"),
    Parameter("load_n", "Specified reverse load on the crimping head", "N", minimum=1e-06),
    Parameter("stroke_m", "Minimum travel of a full crimp", "m", minimum=1e-06),
    Parameter("half_stroke_m", "Minimum pressing amount at half travel", "m", minimum=1e-06),
    Parameter("force_min_n", "Minimum clamping force", "N", minimum=1e-06),
    Parameter("backslide_m", "Allowed backsliding after release at half travel", "m", minimum=0),
    Parameter("open_tol_m", "Allowed error from the opening zero after natural reopening", "m", minimum=0),
    Parameter("cycles", "Number of loaded repeats, integer, at least 2", "1", minimum=2),
    Parameter("handle_effort_limit", "Normal operation upper limit: real squeeze handle", "N m", minimum=1e-06),
    Parameter("handle_gain", "Position control gain: real squeeze handle", "N m/rad", minimum=1e-06),
    Parameter("handle_damping", "Velocity damping: real squeeze handle", "N m s/rad", minimum=0),
)


def build(values):
    # A missing parameter raises an error immediately; the judge only binds objects and source observations and does not decide the pass threshold.
    p = {item.name: item.resolve(values) for item in PARAMETERS}
    t = p["phase_s"]
    if (
        not 0 < p["half_stroke_m"] < p["stroke_m"]
        or p["backslide_m"] >= p["half_stroke_m"]
        or p["open_tol_m"] >= p["half_stroke_m"]
    ):
        raise ValueError("The tolerances of half travel, full travel, holding and reopening must remain distinguishable")
    if p["load_tolerance_n"] >= p["load_n"]:
        raise ValueError("The load tolerance must be smaller than the specified positive load")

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

    if int(p["cycles"]) != p["cycles"]:
        raise ValueError("cycles must be an integer")
    ids = ("BM56-F01", "BM56-F03", "BM56-F08")
    actions, checks = [], []
    for i in range(int(p["cycles"])):
        a = 4 * i * t
        actions += [
            drive("handle", a, a + t, p["half_handle_rad"]),
            drive("handle", a + 2 * t, a + 3 * t, p["full_handle_rad"]),
            Action("jaw_load", a, a + 3 * t, "effort", -p["load_n"], p["load_n"]),
        ]
        # At half travel the manual grip is removed; after the grip is finally removed the source spring reopens the tool by itself, without driving the handle in reverse.
        checks += [
            Check(
                f"half_travel_{i}",
                ("BM56-F03", "BM56-F08"),
                f"last({w('jaw.position_m',a,a+t)}) >= {p['half_stroke_m']}",
                "First reach a nonzero half travel",
            ),
            Check(
                f"half_not_full_{i}",
                ("BM56-F03", "BM56-F08"),
                f"last({w('jaw.position_m',a,a+t)}) < {p['stroke_m']}",
                "The holding test takes place before the actual end of travel",
            ),
            Check(
                f"hold_{i}",
                ("BM56-F03", "BM56-F08"),
                f"max(first({w('jaw.position_m',a+t,a+2*t)})-{w('jaw.position_m',a+t,a+2*t)}) <= {p['backslide_m']}",
                "Still held after release at half travel",
            ),
            Check(
                f"guard_hold_{i}",
                ("BM56-F03",),
                f"min({w('guard.engaged',a+t,a+2*t)}) >= 1",
                "The pawl stays engaged throughout half travel",
            ),
            Check(
                f"full_travel_{i}",
                ("BM56-F01", "BM56-F08"),
                f"max({w('jaw.position_m',a+2*t,a+3*t)}) >= {p['stroke_m']}",
                "Keep squeezing to reach the full travel",
            ),
            Check(
                f"force_{i}",
                ("BM56-F01", "BM56-F08"),
                f"max({w('jaw.force_n',a+2*t,a+3*t)}) >= {p['force_min_n']}",
                "Actual clamping force meets the requirement",
            ),
            Check(
                f"load_{i}",
                ("BM56-F01", "BM56-F08"),
                f"mean({w('jaw.load_n',a,a+3*t)}) >= {p['load_n']-p['load_tolerance_n']}",
                "Verify the crimping load",
            ),
            Check(
                f"release_{i}",
                ("BM56-F01", "BM56-F08"),
                f"max({w('clutch.released',a+2*t,a+4*t)}) >= 1",
                "Automatic release at the actual end of travel",
            ),
            Check(
                f"reopen_{i}",
                ("BM56-F01", "BM56-F08"),
                f"abs(last({w('jaw.position_m',a+3*t,a+4*t)})) <= {p['open_tol_m']}",
                "Opens fully by itself after the squeeze is removed",
            ),
            Check(
                f"rearm_{i}",
                ("BM56-F01", "BM56-F08"),
                f"last({w('guard.engaged',a+3*t,a+4*t)}) >= 1",
                "Pawl returns to its seat",
            ),
        ]
    return Template(
        "BM56",
        ids,
        (),
        (Trial("loaded_repeated_press", 4 * p["cycles"] * t, tuple(actions), tuple(checks)),),
        description=__doc__,
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
