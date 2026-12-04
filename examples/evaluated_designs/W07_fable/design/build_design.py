"""Rebuild the complete W07 winch delivery from model.py.

Steps:
  1. Slim asset builder: one STEP per rigid body, parts.json, scene.json.
  2. Add the Harness `spur_gears` equivalent tooth declaration and the author's
     construction-diagnostic tests (template modes treat scene.tests as
     diagnostics only; the Harness template owns the formal tests).
  3. Export the complete assembly STEP (all parts, assembled world pose).
  4. Write design_report.json with the derived numbers used in README.md.

Run with the fixed CAD Python from this directory:
  PYTHONPATH=<workspace> python build_design.py
"""
from __future__ import annotations

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import model  # noqa: E402
from simulation_ready_cad_workflow.validation_pipeline.slim_harness.asset import build_file  # noqa: E402


def development_tests():
    """Construction diagnostics that mimic the W07 template sequence with a constant
    drum load torque standing in for the hanging mass (the cable fixture belongs to
    the Harness template). Not acceptance evidence."""
    t = 1.25  # phase length, s (7 phases = 8.75 s; native cost ~10 ms per step keeps a 0.5 ms run under 300 s)
    load_torque = -(29.43 * model.ROPE_PITCH_RADIUS * 1e-3)  # 3 kg at 32 mm, unwinding = -Y
    reverse = -0.5
    turn = -math.pi  # half crank turn; input winds when it rotates negatively about +Y (external gear pair)

    def handle(start, end, target):
        # Hand on the 110 mm crank: 1.5 N m limit (14 N; the 3 kg load needs 0.24 N m at the input),
        # 1.2 N m/rad gain and 0.5 N m s/rad damping give a hand-like motion (about 2.5 rad/s,
        # 0.4 s time constant). The limit also bounds the back-push on the pawl during release.
        return {"joint": "input_bearing", "mode": "position", "value": target, "max_effort": 1.5,
                "gain": 1.2, "damping": 0.5, "start_s": start, "end_s": end}

    def release(start, end, target):
        # Release lever: while the operator also pushes the crank back (up to 1.5 N m at the input,
        # plus 0.24 N m from the load) the tooth face presses the pawl nose with about 85 N; lifting
        # it against 0.3 friction plus the 0.5 mm seating offset needs about 1.1 N m at the pivot.
        # The lever allows 2.5 N m (50 N at the 50 mm knob). Gain 30 N m/rad is needed because the
        # Harness controller divides the demand by (1 + damping*dt/I + gain*dt^2/I) for the light
        # pawl (I ~ 1e-4 kg m^2): with 10 N m/rad only 1.7 N m reached the pivot and it did not lift.
        return {"joint": "pawl_pivot", "mode": "position", "value": target, "max_effort": 2.5,
                "gain": 30.0, "damping": 0.1, "start_s": start, "end_s": end}

    def drum_torque(start, end, value):
        return {"body": "drum", "torque_nm": [0.0, value, 0.0], "start_s": start, "end_s": end}

    def w(sig, a, b):
        return f"window(signal('{sig}'), {a}, {b})"

    full = {
        "id": "wind_hold_release_reengage",
        "purpose": "Development mirror of the W07 sequence with a constant 0.94 N m drum load torque (3 kg at the "
                   "32 mm rope pitch radius): wind half a crank turn, stop and add 0.5 N m reverse torque (pawl must "
                   "hold), release the pawl and back the handle to 0 (controlled payout), re-engage, hold, wind "
                   "again, hold.",
        "duration_s": 7 * t, "step_s": 0.0005,
        "inputs": [handle(0, t, turn), release(2 * t, 4 * t, 0.30), handle(2 * t, 4 * t, 0.0),
                   release(4 * t, 5 * t, 0.0), handle(5 * t, 6 * t, turn)],
        "loads": [drum_torque(0, 7 * t, load_torque), drum_torque(t, 2 * t, reverse),
                  drum_torque(4 * t, 5 * t, reverse), drum_torque(6 * t, 7 * t, reverse)],
        "assertions": [
            {"id": "lift_0", "criterion_ids": ["task"], "purpose": "first winding lifts the load (drum +angle >= 0.5 rad)",
             "expression": f"last({w('drum.angle.y_rad', 0, t)}) - first({w('drum.angle.y_rad', 0, t)}) >= 0.5"},
            {"id": "ratio", "criterion_ids": ["task"], "purpose": "input angle equals 4 x drum angle within 0.1 rad",
             "expression": f"abs(abs(last({w('input.angle.y_rad', 0, t)})) - 4.0*abs(last({w('drum.angle.y_rad', 0, t)}))) <= 0.1"},
            {"id": "hold_0", "criterion_ids": ["task"], "purpose": "pawl holds under reverse torque after the handle is released (drop <= 0.1 rad at the drum)",
             "expression": f"first({w('drum.angle.y_rad', t, 2*t)}) - min({w('drum.angle.y_rad', t, 2*t)}) <= 0.1"},
            {"id": "payout", "criterion_ids": ["task"], "purpose": "release + handle back to zero pays out >= 0.4 rad at the drum",
             "expression": f"first({w('drum.angle.y_rad', 2*t, 4*t)}) - last({w('drum.angle.y_rad', 2*t, 4*t)}) >= 0.4"},
            {"id": "payout_speed", "criterion_ids": ["task"], "purpose": "controlled payout: drum speed <= 6 rad/s",
             "expression": f"max(abs({w('drum.angular_speed.y_rad_s', 2*t, 4*t)})) <= 6.0"},
            {"id": "hold_1", "criterion_ids": ["task"], "purpose": "re-engaged pawl holds (drop <= 0.1 rad after settling)",
             "expression": f"first({w('drum.angle.y_rad', 4.25*t, 5*t)}) - min({w('drum.angle.y_rad', 4.25*t, 5*t)}) <= 0.1"},
            {"id": "lift_1", "criterion_ids": ["task"], "purpose": "winding resumes after re-engagement (>= 0.5 rad)",
             "expression": f"last({w('drum.angle.y_rad', 5*t, 6*t)}) - first({w('drum.angle.y_rad', 5*t, 6*t)}) >= 0.5"},
            {"id": "hold_2", "criterion_ids": ["task"], "purpose": "final hold under reverse torque",
             "expression": f"first({w('drum.angle.y_rad', 6*t, 7*t)}) - min({w('drum.angle.y_rad', 6*t, 7*t)}) <= 0.1"},
            {"id": "pawl_seated", "criterion_ids": ["task"], "purpose": "pawl angle stays below 0.05 rad in the hold windows",
             "expression": f"max(abs({w('pawl.angle.y_rad', 1.1*t, 2*t)})) <= 0.05"},
        ],
    }
    hold_only = {
        "id": "static_hold",
        "purpose": "Cheap development check: with the load torque and 0.5 N m reverse torque on the drum and no handle "
                   "input, the ratchet pawl must stop the drum within one ratchet pitch (0.065 rad at the drum).",
        "duration_s": 3.0, "step_s": 0.0005,
        "inputs": [],
        "loads": [drum_torque(0, 3.0, load_torque), drum_torque(0, 3.0, reverse)],
        "assertions": [
            {"id": "hold", "criterion_ids": ["task"], "purpose": "drum reverse travel <= 0.08 rad (one ratchet pitch / ratio + compliance)",
             "expression": "max(abs(signal('drum.angle.y_rad'))) <= 0.08"},
            {"id": "settled", "criterion_ids": ["task"], "purpose": "drum at rest in the last second",
             "expression": "max(abs(after(signal('drum.angular_speed.y_rad_s'), 2.0))) <= 0.05"},
            {"id": "pawl_seated", "criterion_ids": ["task"], "purpose": "pawl not lifted",
             "expression": "max(abs(signal('pawl.angle.y_rad'))) <= 0.05"},
        ],
    }
    return [hold_only, full]


def export_assembly(asset, path: Path):
    from build123d import Compound, export_step
    children = []
    for name, part in sorted(asset.parts.items()):
        shape = part.shape
        shape.label = name
        children.append(shape)
    assembly = Compound(children=children)
    assembly.label = "W07_reduction_winch"
    if not export_step(assembly, path):
        raise RuntimeError("assembly STEP export failed")


def main():
    output = HERE
    result = build_file(HERE / "model.py", output)
    scene_path = Path(result["scene"])
    scene = json.loads(scene_path.read_text(encoding="utf-8"))
    scene["spur_gears"] = model.spur_gears()
    scene["tests"] = development_tests()
    scene["description"] = model.description()
    sources = list(scene.get("authoring_sources", []))
    for extra in ("build_design.py",):
        if extra not in sources:
            sources.insert(1, extra)
    scene["authoring_sources"] = sources
    scene_path.write_text(json.dumps(scene, ensure_ascii=False, indent=2), encoding="utf-8")

    asset = model.build()
    export_assembly(asset, output / "winch_assembly.step")

    geo = model.pawl_geometry(model.XI, model.ZI)
    report = {
        "units": "mm unless suffixed",
        "reduction_ratio_input_over_drum": model.TEETH_GEAR / model.TEETH_PINION,
        "module_mm": model.MODULE, "teeth_pinion": model.TEETH_PINION, "teeth_gear": model.TEETH_GEAR,
        "centre_distance_mm": model.CENTER_DISTANCE,
        "drum_axis_world": {"point_mm": [0.0, 0.0, 0.0], "direction": [0, 1, 0]},
        "input_axis_world": {"point_mm": [model.XI, 0.0, model.ZI], "direction": [0, 1, 0]},
        "pawl_pivot_world_mm": [geo["pivot"][0], -76.0, geo["pivot"][1]],
        "pawl_release_knob_world_mm": [geo["knob"][0], -76.0, geo["knob"][1]],
        "barrel_radius_mm": model.BARREL_R, "rope_diameter_mm": model.ROPE_DIAMETER,
        "rope_pitch_radius_m": model.ROPE_PITCH_RADIUS * 1e-3,
        "rope_departure_point_world_mm": [-model.ROPE_PITCH_RADIUS, 0.0, 0.0],
        "rope_direction": "straight down (-Z) from the -X tangent of the barrel, mid-barrel (Y = 0)",
        "winding_sense": "drum positive rotation about +Y winds the rope in; the input then rotates negatively about +Y",
        "ratchet": {"teeth": model.RATCHET_TEETH, "tip_radius_mm": model.RATCHET_TIP_R,
                    "root_radius_mm": model.RATCHET_ROOT_R, "pitch_rad": 2 * math.pi / model.RATCHET_TEETH,
                    "max_backlash_drop_at_drum_rad": 2 * math.pi / model.RATCHET_TEETH / (model.TEETH_GEAR / model.TEETH_PINION),
                    "max_backlash_payout_m": 2 * math.pi / model.RATCHET_TEETH / (model.TEETH_GEAR / model.TEETH_PINION) * model.ROPE_PITCH_RADIUS * 1e-3},
        "pawl": {"nose_clears_tooth_tips_above_rad": 0.15, "recommended_release_open_rad": 0.30,
                 "release_closed_rad": 0.0, "positive_rotation_about_plus_Y": "lifts the nose (release)",
                 "self_seating_moment_arm_mm": model.PAWL_PIVOT_OFFSET,
                 "seating": "gravity (pawl centre of mass ahead of the pivot) plus the 0.5 mm self-seating offset "
                            f"({model.PAWL_PIVOT_OFFSET} mm); release under load needs N*(offset + 0.3*40 mm)"},
        "handle": {"crank_radius_mm": model.CRANK_RADIUS, "grip_centre_world_mm_at_assembly": [model.XI, model.CRANK_Y[1] + model.GRIP_LEN / 2, model.ZI - model.CRANK_RADIUS],
                   "winding_direction": "negative rotation about +Y (looking from +Y toward -Y: clockwise... see README)"},
        "payload_clear_zone": "below Z = -90 mm for |X| <= 200 mm, |Y| <= 200 mm; nothing of the winch is there",
        "mount_basis": "back plate bolted (4 x M8) to a rigid vertical post no wider than 136 mm (Y), face at X = 108 mm",
    }
    (output / "design_report.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps({"scene": str(scene_path), "parts": result["parts"], "bodies": result["bodies"],
                      "assembly_step": str(output / "winch_assembly.step")}, indent=2))


if __name__ == "__main__":
    main()
