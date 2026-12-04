"""BM13 binding to the unchanged prepared CAD assembly and source physics."""
from pathlib import Path

from benchmark_templates.cad_native import build_native
from benchmark_templates.native import Actuator, Signal

PROTOCOL = {
    "phase_s": 0.35,
    "repeats": 3,
    "handle_speed_rad_s": 6.0,
    "handle_torque_nm": 1.2,
    "gain": 0.1,
    "resistance_nm": 0.08,
    "min_advance_rad": 0.25,
    "max_backslide_rad": 0.05,
}


def build_model(source_dir, step_s, protocol):
    """Expose real rotation and external torque without changing source mechanics."""
    prepared = Path(__file__).resolve().parent.parent / "prepared" / "prepared.json"
    model = build_native(prepared)
    bodies = model.objects["bodies"]
    support = bodies["workbench"]
    for signal_name, body_name in (
        ("handle.angle_rad", "handle"),
        ("bit.angle_rad", "bit_shaft"),
    ):
        model.signals[signal_name] = Signal(
            bodies[body_name], "body_angle", reference=support, axis=(1.0, 0.0, 0.0)
        )
    model.actuators["handle"] = Actuator(
        bodies["handle"], "body_torque", reference=support,
        axis=(1.0, 0.0, 0.0), react_on_reference=False,
    )
    # The template requests positive effort for the constant opposing load.
    model.actuators["bit_load"] = Actuator(
        bodies["bit_shaft"], "body_torque", reference=support,
        axis=(-1.0, 0.0, 0.0), react_on_reference=False,
    )
    return model
