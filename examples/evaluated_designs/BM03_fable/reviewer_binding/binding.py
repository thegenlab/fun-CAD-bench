"""Independent BM03 binding: native source mechanics and measured observations."""
import math
from pathlib import Path
from benchmark_templates.cad_native import build_native
from benchmark_templates.native import Signal, Actuator
from benchmark_templates.observations import observe_cycle_returns
from simulation_ready_cad_workflow.validation_pipeline.mechanism.pychrono_core import load_pychrono_core

PROTOCOL = {
    "period_s": 1.6,
    "repeats": 3,
    "input_speed_rad_s": 4.71238898038469,
    "input_torque_nm": 0.3,
    "gain": 0.05,
    "sweep_rad": 1.2217304763960306,
    "return_tolerance_rad": 0.05235987755982989,
    "min_input_turn_rad": 6.233185307179586,
    "max_joint_separation_m": 0.0005
}
PREPARED = Path(__file__).resolve().parent.parent / "prepared" / "prepared.json"

def build_model(source_dir, step_s, protocol):
    """Load the supplied prepared model without altering any source mechanics."""
    model = build_native(PREPARED)
    ch = load_pychrono_core()
    bodies = model.objects["bodies"]
    reference = bodies["base_frame"]
    input_signal = Signal(bodies["drive_crank"], "body_angle", reference=reference)
    output_signal = Signal(bodies["wiper_rocker"], "body_angle", reference=reference)
    model.signals["input.angle_rad"] = input_signal
    model.signals["wiper.angle_rad"] = output_signal
    model.actuators["input"] = Actuator(
        bodies["drive_crank"], "body_torque", reference=reference,
        axis=(0.0, 0.0, 1.0), react_on_reference=True,
    )
    # Copy each common initial pivot into both moving body frames. Later
    # separation is measured from actual transformed anchors, never closure math.
    anchors = []
    for item in model.objects["joints"].values():
        spec = item["spec"]
        a, b = bodies[spec["body_a"]], bodies[spec["body_b"]]
        world = ch.ChVector3d(*spec["anchor"])
        pa = a.TransformPointParentToLocal(world)
        pb = b.TransformPointParentToLocal(world)
        anchors.append((a, b, (pa.x, pa.y, pa.z), (pb.x, pb.y, pb.z)))

    def max_separation():
        return max(
            (a.TransformPointLocalToParent(ch.ChVector3d(*pa))
             - b.TransformPointLocalToParent(ch.ChVector3d(*pb))).Length()
            for a, b, pa, pb in anchors
        )

    model.signals["link.max_separation_m"] = Signal(max_separation, "source_scalar")
    # The public observer calls the original after_step first. before_step and
    # commit_inputs remain exactly as supplied by build_native.
    observe_cycle_returns(
        model, input_signal, output_signal, math.tau,
        count_name="input.completed_turns",
        error_name="wiper.max_cycle_return_error_rad",
    )
    return model
