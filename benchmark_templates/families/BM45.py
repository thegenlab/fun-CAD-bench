# This template fixes the operation and criteria; the binding only selects native inputs/signals and fills in the frozen protocol.
# Does not construct the mechanism or advance time; all results must come from real motion recorded by the common runner.
from math import pi
from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter("phase_s", "Single-segment operation time; frozen according to the original source normal operation", "s", minimum=0.001),
    Parameter("effort", "Upper limit of the manual input; frozen according to normal operation", "N m", minimum=0.001),
    Parameter("gain", "Position control gain; according to the source control settings", "N m/rad", minimum=0.001),
    Parameter("damping", "Input damping; does not replace the source internal damping", "N m s/rad", minimum=0.0),
    Parameter("axial_limit_m", "Axial slip allowed relative to the rotating shaft; frozen according to the assembly tolerance", "m", minimum=0.0),
    Parameter("support_translation_m", "Displacement allowed for the support", "m", minimum=0.0),
    Parameter("support_tilt_rad", "Tilt angle allowed for the support", "rad", minimum=0.0),
    Parameter("radial_limit_m", "Radial eccentricity allowed at the bearing center", "m", minimum=0.0),
)


def build(p):
    t = p["phase_s"]
    target, tol = 60 * pi / 180, 3 * pi / 180
    task = ("BM45-F01",)
    # Reach the position and return within the same trajectory; the original problem does not require holding the angle after release.
    actions = (
        Action(
            "manual", 0, t, "position", target, p["effort"], gain=p["gain"], damping=p["damping"]
        ),
        Action(
            "manual", t, 2 * t, "position", 0, p["effort"], gain=p["gain"], damping=p["damping"]
        ),
    )
    checks = (
        Check(
            "initial_pose",
            task,
            f"abs(first(signal('moving.angle_rad'))) <= {tol}",
            "The initial position is the original problem start point",
        ),
        Check(
            "reach",
            task,
            f"abs(last(window(signal('moving.angle_rad'), 0, {t}))-{target}) <= {tol}",
            "The door leaf reaches 60 degrees +/-3 degrees",
        ),
        Check(
            "return", task, f"abs(last(signal('moving.angle_rad'))) <= {tol}", "Continuously returns to the original position +/-3 degrees"
        ),
        Check(
            "axial_retention",
            task,
            f"max(abs(signal('moving.axial_shift_m'))) <= {p['axial_limit_m']}",
            "No axial slip-off relative to the original rotating shaft",
        ),
        Check(
            "support_position",
            task,
            f"max(signal('support.displacement_m')) <= {p['support_translation_m']}",
            "The door frame stays at its original position",
        ),
        Check(
            "support_tilt",
            task,
            f"max(abs(signal('support.tilt_rad'))) <= {p['support_tilt_rad']}",
            "The door frame does not wobble or topple",
        ),
        Check(
            "radial_retention",
            task,
            f"max(signal('moving.radial_offset_m')) <= {p['radial_limit_m']}",
            "The moving part has no eccentricity or off-axis motion",
        ),
    )
    return Template(
        "BM45",
        task,
        (
            "moving.angle_rad",
            "moving.axial_shift_m",
            "support.displacement_m",
            "support.tilt_rad",
            "moving.radial_offset_m",
        ),
        (Trial("out_and_back", 2 * t, actions, checks, "Finite input completes continuous reaching and return"),),
        description="Door leaf operation and support are maintained; no extra angle-locking or load-bearing requirement",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
