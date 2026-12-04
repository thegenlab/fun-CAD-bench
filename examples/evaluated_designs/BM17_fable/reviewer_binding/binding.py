"""BM17 observations and operating ports for the unchanged prepared CAD model."""
from pathlib import Path

from benchmark_templates.cad_native import build_native
from benchmark_templates.native import Actuator, Signal

PROTOCOL = {
    "nominal_stroke_m": 0.04,
    "stroke_m": 0.039,
    "return_tol_m": 0.001,
    "endpoint_neighborhood_m": 0.004,
    "cycle_s": 1.0,
    "startup_s": 1.0,
    "stall_speed_m_s": 0.004,
    "stall_limit_s": 0.2,
    "drive_torque_nm": 2.0,
    "loaded_drive_torque_nm": 4.0,
    "speed_gain": 4.0,
    "damping": 0.05,
    "load_mode": "constant_force",
    "resistance_n": 30.0,
    "retention_limit_m": 0.001,
}


def build_model(source_dir, step_s, protocol):
    """Add read-only observations and external efforts; preserve source mechanics."""
    from simulation_ready_cad_workflow.validation_pipeline.slim_harness import runtime as sr

    c = sr.load_pychrono_core()
    model = build_native(Path(__file__).resolve().parent.parent / "prepared" / "prepared.json")
    bodies = model.objects["bodies"]
    joints = model.objects["joints"]
    piston = bodies["piston"]
    model.actuators["crank"] = Actuator(
        bodies["crankshaft"], "body_torque", axis=(0, 0, 1),
        react_on_reference=False,
    )
    load = Actuator(piston, "body_force", axis=(1, 0, 0), react_on_reference=False)
    model.actuators["resistance"] = load
    position = Signal(piston, "body_position", axis=(1, 0, 0))
    velocity = Signal(piston, "body_speed", axis=(1, 0, 0))
    # The delivered pose is head-side dead centre; store a numeric initial value.
    high = position.read()
    low = high - protocol["nominal_stroke_m"]
    state = {"stall_s": 0.0}
    anchors = []
    for item in joints.values():
        spec = item["spec"]
        a, b = bodies[spec["body_a"]], bodies[spec["body_b"]]
        anchor = c.ChVector3d(*spec["anchor"])
        # Transform returns local numeric vectors, independent of later body motion.
        la = a.TransformPointParentToLocal(anchor)
        lb = b.TransformPointParentToLocal(anchor)
        anchors.append((spec, a, b, la, lb))

    def separation():
        gaps = []
        for spec, a, b, la, lb in anchors:
            delta = a.TransformPointLocalToParent(la) - b.TransformPointLocalToParent(lb)
            if spec["type"] == "prismatic":
                axis = b.TransformDirectionLocalToParent(c.ChVector3d(*spec["axis"]))
                delta = delta - axis * delta.Dot(axis)
                # Finite source guide segments also detect loss of axial overlap.
                gaps.append(sr.segment_distance(
                    *sr._world_region(c, a, spec["region_a"]),
                    *sr._world_region(c, b, spec["region_b"]),
                ))
            gaps.append(delta.Length())
        return max(gaps)

    original_after_step = model.after_step

    def after_step(now, dt):
        if original_after_step is not None:
            original_after_step(now, dt)
        x = position.read()
        near_turn = min(abs(x - low), abs(x - high)) <= protocol["endpoint_neighborhood_m"]
        if now > protocol["startup_s"] and not near_turn and abs(velocity.read()) < protocol["stall_speed_m_s"]:
            state["stall_s"] += min(dt, now - protocol["startup_s"])
        else:
            state["stall_s"] = 0.0

    model.after_step = after_step
    model.signals.update({
        "slider.position_m": position,
        "slider.speed_m_s": velocity,
        "mechanism.separation_m": Signal(separation, "source_scalar"),
        "slider.nonturning_stall_s": Signal(lambda: state["stall_s"], "source_scalar"),
        "resistance.force_n": Signal(lambda: load._last_input, "source_scalar"),
        "resistance.power_w": Signal(lambda: load._last_input * load.speed(), "source_scalar"),
        "crank.angle_rad": Signal(bodies["crankshaft"], "body_angle", axis=(0, 0, 1)),
    })
    for key, item in joints.items():
        model.signals[key + ".active"] = Signal(lambda row=item: float(row["active"]), "source_scalar")
    return model
