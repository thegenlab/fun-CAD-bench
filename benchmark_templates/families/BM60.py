"""Two-cylinder engine transmission: dual piston reciprocation, designed phase and stroke, guidance and jamming. All values are frozen by the instance protocol; diagnostic examples do not represent family thresholds."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter("phase_s", "Duration of one operation/observation phase; frozen per normal operation before the run", "s", minimum=0.01),
    Parameter("input_speed_rad_s", "Normal crankshaft speed", "rad/s", minimum=1e-06),
    Parameter("run_phases", "Number of continuous run phases, integer, at least 2", "1", minimum=2),
    Parameter("stroke_a_m", "Design travel of piston A", "m", minimum=1e-06),
    Parameter("stroke_b_m", "Design travel of piston B", "m", minimum=1e-06),
    Parameter("stroke_tol_m", "Allowed error of the travel of the two pistons", "m", minimum=0),
    Parameter("phase_rad", "Design phase difference of the crankshaft angles at which the same kind of extremum of the two pistons occurs, modulo 2pi", "rad"),
    Parameter("phase_tol_rad", "Upper limit of the phase error of the same kind of extremum", "rad", minimum=0),
    Parameter("guide_limit_m", "Upper limit of the lateral offset of each piston relative to its own guide", "m", minimum=0),
    Parameter("jam_contact_limit_n", "Upper limit of the disallowed mutual collision contact force; normal transmission contact is not counted", "N", minimum=0),
    Parameter("cycles", "Minimum number of full reciprocations, integer, at least 2", "1", minimum=2),
    Parameter("crank_effort_limit", "Normal operation upper limit: real crankshaft input", "N m", minimum=1e-06),
    Parameter("crank_gain", "Velocity control gain: real crankshaft input", "N m s/rad", minimum=1e-06),
    Parameter("crank_damping", "Velocity damping: real crankshaft input", "N m s/rad", minimum=0),
)


def build(values):
    # A missing parameter raises an error immediately; the judge only binds objects and source observations and does not decide the pass threshold.
    p = {item.name: item.resolve(values) for item in PARAMETERS}
    t = p["phase_s"]
    if p["stroke_tol_m"] >= min(p["stroke_a_m"], p["stroke_b_m"]):
        raise ValueError("The travel tolerance must be smaller than the design travel of the two pistons")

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

    if any(int(p[k]) != p[k] for k in ("cycles", "run_phases")):
        raise ValueError("The run phases and the number of cycles must be integers")
    ids = ("BM60-F01",)
    end = p["run_phases"] * t
    checks = []
    for letter in ("a", "b"):
        stroke = p[f"stroke_{letter}_m"]
        name = f"piston_{letter}.position_m"
        checks += [
            Check(
                "stroke_" + letter,
                ids,
                f"abs(span(signal('{name}'))-{stroke}) <= {p['stroke_tol_m']}",
                "The respective actual travels match the design",
            ),
            Check(
                "cycles_" + letter,
                ids,
                f"cycles(signal('{name}'),{stroke-p['stroke_tol_m']},{p['stroke_tol_m']}) >= {p['cycles']}",
                "Each of the two pistons completes a full reciprocation",
            ),
        ]
    checks += [
        Check(
            "phase_pairs",
            ids,
            f"last(signal('pistons.phase_pairs')) >= {p['cycles']}",
            "The phase comes from enough real events of the same kind of extremum",
        ),
        Check(
            "phase",
            ids,
            f"max(signal('pistons.max_phase_error_rad')) <= {p['phase_tol_rad']}",
            "The phase of every pair of actual peak events matches the design, judged by the shortest circular distance",
        ),
        Check(
            "guide",
            ids,
            f"max(signal('pistons.guide_error_m')) <= {p['guide_limit_m']}",
            "Did not leave the guides",
        ),
        Check(
            "interference",
            ids,
            f"max(signal('pistons.interference_force_n')) <= {p['jam_contact_limit_n']}",
            "No jamming from forbidden contact",
        ),
    ]
    return Template(
        "BM60",
        ids,
        (),
        (
            Trial(
                "continuous_crank_drive",
                end,
                (
                    Action(
                        "crank",
                        0,
                        end,
                        "speed",
                        p["input_speed_rad_s"],
                        p["crank_effort_limit"],
                        gain=p["crank_gain"],
                        damping=p["crank_damping"],
                    ),
                ),
                tuple(checks),
            ),
        ),
        description=__doc__,
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
