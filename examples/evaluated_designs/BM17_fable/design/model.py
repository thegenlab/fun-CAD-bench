"""BM17 dry piston-pump mechanism: single-cylinder crank-slider with trunk piston.

Rebuildable build123d source. All CAD dimensions are millimetres and the
geometry is authored directly in its assembled world pose:

* world Y is up (gravity -Y), the base plate rests on y = 0;
* the piston axis is the horizontal line y = AXIS_Y, z = 0, pointing +X toward
  the cylinder head;
* the crankshaft axis is the line x = 0, y = AXIS_Y, parallel to +Z.

Delivered pose: crank angle 0 (crank pin on +X), piston at the head-side dead
centre. The mechanism is a planar four-body loop: frame -> crankshaft
(revolute) -> connecting rod (revolute) -> piston (revolute) -> frame
(prismatic). Only these four declared connections carry the motion; every
other body pair stays separated by real clearance so that no hidden contact
guides the piston.

Rigid bodies (one STEP file each, written by the Slim asset builder):
  frame          fixed   base plate, two pillow-block pedestals, cylinder block, head
  crankshaft     dynamic journal, two webs, crank pin, thrust collar, flywheel hub, flywheel, knob
  connecting_rod dynamic big end, shank, small end
  piston         dynamic trunk piston (crown, ringed skirt, pin bosses) with pressed wrist pin
"""
from math import pi

from build123d import Align, Box, Cylinder, Pos, Rot, SlotCenterToCenter, extrude

from simulation_ready_cad_workflow.validation_pipeline.slim_harness.asset import Asset, Part

# --------------------------------------------------------------------------
# Kinematic layout (mm)
# --------------------------------------------------------------------------
CRANK_R = 20.0          # crank radius; stroke = 2 * CRANK_R = 40 mm
ROD_L = 80.0            # connecting-rod centre distance (L/R = 4)
AXIS_Y = 90.0           # height of the common piston/crank axis above the base underside (clears the 75 mm flywheel)
PIN_X0 = CRANK_R + ROD_L  # wrist-pin x at the delivered dead centre (100 mm)

# Piston and cylinder
PISTON_R = 15.0         # piston outer radius (30 mm diameter)
BORE_R = 15.3           # cylinder bore radius: 0.3 mm radial running clearance (dry PTFE-ring fit)
PISTON_LEN = 36.0
PIN_FROM_OPEN = 12.0    # wrist-pin distance from the open (crank-side) skirt end
CAVITY_R = 12.0         # inner radius of the trunk skirt (3 mm wall)
CROWN_T = 8.0           # solid crown thickness
PISTON_X_OPEN = PIN_X0 - PIN_FROM_OPEN            # 88
PISTON_X_CROWN = PISTON_X_OPEN + PISTON_LEN       # 124
BORE_X0 = ROD_L - CRANK_R - PIN_FROM_OPEN - 4.0   # 44: open mouth, 4 mm before the skirt at BDC
BORE_X1 = PISTON_X_CROWN + 2.0                    # 126: head face, 2 mm clearance volume at TDC
BLOCK_R = 22.0

# Pins and bearings (radial clearance 0.3 mm each)
MAIN_R, MAIN_BORE_R = 6.0, 6.3
CRANKPIN_R, BIGEND_BORE_R = 5.0, 5.3
WRIST_R, SMALLEND_BORE_R = 4.0, 4.3
ROD_W = 8.0             # rod width along Z
ROD_T = 6.0             # shank thickness along Y
BIGEND_R, SMALLEND_R = 9.0, 7.0
WEB_HALF_GAP = 4.5      # webs start 0.5 mm outside the rod faces
WEB_T = 6.0
WEB_W = 22.0            # web slot width (radius 11 around both journals)
PED_Z = 24.0            # pedestal centres at z = +/-24, 12 mm thick
PED_T = 12.0
# Flywheel: rim-and-web steel wheel. Its polar inertia (about 5e-3 kg m^2, dominated by the
# rim) smooths the crank speed against the pulsating piston load and keeps the explicit
# speed controller of the public template runner stable at its 1 ms step for gains up to
# about 8 N m s/rad (gain*dt/I < 2). A bare crankshaft (4e-4 kg m^2) would not.
FLYWHEEL_R = 75.0
FLYWHEEL_RIM_R = 60.0
FLYWHEEL_Z0, FLYWHEEL_Z1 = 34.0, 50.0     # 16 mm rim
FLYWHEEL_WEB_T = 8.0
KNOB_RADIUS_POS = 50.0

DENSITY_STEEL = 7800.0
DENSITY_CAST_IRON = 7200.0
DENSITY_ALUMINIUM = 2700.0


# --------------------------------------------------------------------------
# Primitive helpers: every solid is created directly in world coordinates.
# --------------------------------------------------------------------------
def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def cyl_x(r, x0, x1, y, z):
    return Pos((x0 + x1) / 2, y, z) * Rot(0, 90, 0) * Cylinder(r, x1 - x0)


def cyl_y(r, y0, y1, x, z):
    return Pos(x, (y0 + y1) / 2, z) * Rot(90, 0, 0) * Cylinder(r, y1 - y0)


def cyl_z(r, z0, z1, x, y):
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(r, z1 - z0)


# --------------------------------------------------------------------------
# Frame (fixed): base plate, pedestals, cylinder block, cylinder head
# --------------------------------------------------------------------------
def base_plate():
    return box(-95, 150, 0, 10, -50, 80)


def pedestal(zc):
    """Pillow block: wide foot flange, upright, round bearing cap with the main bore."""
    body = box(-15, 15, 10, AXIS_Y, zc - PED_T / 2, zc + PED_T / 2)
    body += box(-24, 24, 10, 22, zc - PED_T / 2, zc + PED_T / 2)
    body += cyl_z(15.0, zc - PED_T / 2, zc + PED_T / 2, 0, AXIS_Y)
    body -= cyl_z(MAIN_BORE_R, zc - PED_T / 2 - 1, zc + PED_T / 2 + 1, 0, AXIS_Y)
    return body


def cylinder_block():
    tube = cyl_x(BLOCK_R, BORE_X0, BORE_X1, AXIS_Y, 0)
    foot = box(60, 120, 10, AXIS_Y - BLOCK_R + 7, -14, 14)
    block = tube + foot
    block -= cyl_x(BORE_R, BORE_X0 - 1, BORE_X1 + 1, AXIS_Y, 0)
    return block


def cylinder_head():
    head = box(BORE_X1, BORE_X1 + 10, AXIS_Y - 28, AXIS_Y + 28, -28, 28)
    for z in (-12.0, 12.0):
        head += cyl_y(5.0, AXIS_Y + 28, AXIS_Y + 42, BORE_X1 + 5, z)   # inlet / discharge port bosses
        head -= cyl_y(2.5, AXIS_Y + 10, AXIS_Y + 43, BORE_X1 + 5, z)   # blind port passages (no fluid domain)
    return head


# --------------------------------------------------------------------------
# Crankshaft with flywheel (dynamic, one rigid body)
# --------------------------------------------------------------------------
def web(z0, z1):
    profile = SlotCenterToCenter(CRANK_R, WEB_W)
    solid = extrude(profile, amount=(z1 - z0) / 2, both=True)
    return Pos(CRANK_R / 2, AXIS_Y, (z0 + z1) / 2) * solid


def crankshaft():
    # The main journal is interrupted between the webs so the connecting rod can
    # sweep across the crank axis at bottom dead centre; the webs carry the load.
    shaft = cyl_z(MAIN_R, -40, -WEB_HALF_GAP, 0, AXIS_Y)
    shaft += cyl_z(MAIN_R, WEB_HALF_GAP, FLYWHEEL_Z1, 0, AXIS_Y)
    shaft += web(-WEB_HALF_GAP - WEB_T, -WEB_HALF_GAP)
    shaft += web(WEB_HALF_GAP, WEB_HALF_GAP + WEB_T)
    shaft += cyl_z(CRANKPIN_R, -WEB_HALF_GAP - WEB_T, WEB_HALF_GAP + WEB_T, CRANK_R, AXIS_Y)
    shaft += cyl_z(9.0, -34, -31, 0, AXIS_Y)                     # thrust collar outside left pedestal
    shaft += cyl_z(14.0, 31, FLYWHEEL_Z1, 0, AXIS_Y)             # flywheel hub outside right pedestal
    web_z0 = (FLYWHEEL_Z0 + FLYWHEEL_Z1) / 2 - FLYWHEEL_WEB_T / 2
    shaft += cyl_z(FLYWHEEL_RIM_R, web_z0, web_z0 + FLYWHEEL_WEB_T, 0, AXIS_Y)          # flywheel web
    shaft += cyl_z(FLYWHEEL_R, FLYWHEEL_Z0, FLYWHEEL_Z1, 0, AXIS_Y) - cyl_z(FLYWHEEL_RIM_R, FLYWHEEL_Z0 - 1, FLYWHEEL_Z1 + 1, 0, AXIS_Y)  # rim
    shaft += cyl_z(5.0, web_z0 + FLYWHEEL_WEB_T, FLYWHEEL_Z1 + 16, KNOB_RADIUS_POS, AXIS_Y)  # hand knob on the web
    return shaft


# --------------------------------------------------------------------------
# Connecting rod (dynamic)
# --------------------------------------------------------------------------
def connecting_rod():
    big_end = cyl_z(BIGEND_R, -ROD_W / 2, ROD_W / 2, CRANK_R, AXIS_Y)
    small_end = cyl_z(SMALLEND_R, -ROD_W / 2, ROD_W / 2, PIN_X0, AXIS_Y)
    shank = box(CRANK_R + 6, PIN_X0 - 5, AXIS_Y - ROD_T / 2, AXIS_Y + ROD_T / 2, -3, 3)
    rod = big_end + shank + small_end
    rod -= cyl_z(BIGEND_BORE_R, -ROD_W, ROD_W, CRANK_R, AXIS_Y)
    rod -= cyl_z(SMALLEND_BORE_R, -ROD_W, ROD_W, PIN_X0, AXIS_Y)
    return rod


# --------------------------------------------------------------------------
# Trunk piston with pressed wrist pin (dynamic, one rigid body)
# --------------------------------------------------------------------------
def piston():
    body = cyl_x(PISTON_R, PISTON_X_OPEN, PISTON_X_CROWN, AXIS_Y, 0)
    body -= cyl_x(CAVITY_R, PISTON_X_OPEN - 1, PISTON_X_CROWN - CROWN_T, AXIS_Y, 0)
    for x0 in (PISTON_X_CROWN - 6.5, PISTON_X_CROWN - 3.0):   # two 2 mm ring grooves, 1.5 mm deep
        groove = cyl_x(PISTON_R + 1, x0, x0 + 2, AXIS_Y, 0) - cyl_x(PISTON_R - 1.5, x0, x0 + 2, AXIS_Y, 0)
        body -= groove
    for z0, z1 in ((-13.0, -WEB_HALF_GAP), (WEB_HALF_GAP, 13.0)):   # pin bosses, 0.5 mm off the rod faces
        body += cyl_z(7.0, z0, z1, PIN_X0, AXIS_Y)
    body += cyl_z(WRIST_R, -14.0, 14.0, PIN_X0, AXIS_Y)   # wrist pin pressed through bosses and skirt
    return body


# --------------------------------------------------------------------------
# Joints (world mm). body_a moves relative to body_b; axis is the +coordinate sense.
# --------------------------------------------------------------------------
def joints():
    left_bearing_z = (-PED_Z - PED_T / 2, -PED_Z + PED_T / 2)
    return [
        {
            "id": "crank_bearing",
            "type": "revolute",
            "body_a": "crankshaft",
            "body_b": "frame",
            "anchor": [0.0, AXIS_Y, -PED_Z],
            "axis": [0.0, 0.0, 1.0],
            "region_a": {"points": [[0.0, AXIS_Y, left_bearing_z[0]], [0.0, AXIS_Y, left_bearing_z[1]]], "radius": 7.0},
            "region_b": {"points": [[0.0, AXIS_Y, left_bearing_z[0]], [0.0, AXIS_Y, left_bearing_z[1]]], "radius": 7.0},
            "support": {
                "shaft": {"body": "crankshaft", "center": [0.0, AXIS_Y, -PED_Z], "axis": [0, 0, 1], "radius": MAIN_R, "length": PED_T},
                "bore": {"body": "frame", "center": [0.0, AXIS_Y, -PED_Z], "axis": [0, 0, 1], "radius": MAIN_BORE_R, "length": PED_T},
                "max_clearance": 0.4,
            },
            "description": "Crankshaft main bearing in the left pillow block (the right block is a second radial support); axial float limited to 1 mm by the thrust collar and flywheel hub. This is the drive input: +coordinate = counter-clockwise seen from +Z.",
        },
        {
            "id": "crank_pin",
            "type": "revolute",
            "body_a": "connecting_rod",
            "body_b": "crankshaft",
            "anchor": [CRANK_R, AXIS_Y, 0.0],
            "axis": [0.0, 0.0, 1.0],
            "region_a": {"points": [[CRANK_R, AXIS_Y, -ROD_W / 2], [CRANK_R, AXIS_Y, ROD_W / 2]], "radius": 6.0},
            "region_b": {"points": [[CRANK_R, AXIS_Y, -ROD_W / 2], [CRANK_R, AXIS_Y, ROD_W / 2]], "radius": 6.0},
            "support": {
                "shaft": {"body": "crankshaft", "center": [CRANK_R, AXIS_Y, 0.0], "axis": [0, 0, 1], "radius": CRANKPIN_R, "length": ROD_W},
                "bore": {"body": "connecting_rod", "center": [CRANK_R, AXIS_Y, 0.0], "axis": [0, 0, 1], "radius": BIGEND_BORE_R, "length": ROD_W},
                "max_clearance": 0.4,
            },
            "description": "Big-end bearing on the crank pin; the rod is held axially between the two crank webs (0.5 mm each side).",
        },
        {
            "id": "wrist_pin",
            "type": "revolute",
            "body_a": "piston",
            "body_b": "connecting_rod",
            "anchor": [PIN_X0, AXIS_Y, 0.0],
            "axis": [0.0, 0.0, 1.0],
            "region_a": {"points": [[PIN_X0, AXIS_Y, -ROD_W / 2], [PIN_X0, AXIS_Y, ROD_W / 2]], "radius": 5.0},
            "region_b": {"points": [[PIN_X0, AXIS_Y, -ROD_W / 2], [PIN_X0, AXIS_Y, ROD_W / 2]], "radius": 5.0},
            "support": {
                "shaft": {"body": "piston", "center": [PIN_X0, AXIS_Y, 0.0], "axis": [0, 0, 1], "radius": WRIST_R, "length": ROD_W},
                "bore": {"body": "connecting_rod", "center": [PIN_X0, AXIS_Y, 0.0], "axis": [0, 0, 1], "radius": SMALLEND_BORE_R, "length": ROD_W},
                "max_clearance": 0.4,
            },
            "description": "Small-end bearing on the wrist pin pressed into the piston; the small end is held axially between the two pin bosses (0.5 mm each side).",
        },
        {
            "id": "piston_guide",
            "type": "prismatic",
            "body_a": "piston",
            "body_b": "frame",
            "anchor": [PIN_X0, AXIS_Y, 0.0],
            "axis": [1.0, 0.0, 0.0],
            "region_a": {"points": [[PISTON_X_OPEN, AXIS_Y, 0.0], [PISTON_X_CROWN, AXIS_Y, 0.0]], "radius": 16.0},
            "region_b": {"points": [[BORE_X0, AXIS_Y, 0.0], [BORE_X1, AXIS_Y, 0.0]], "radius": 16.0},
            "damping": 2.0,
            "description": "Piston skirt guided in the cylinder bore over the finite bore length (44..126 mm). +coordinate = toward the head. Damping 2 N s/m represents dry PTFE ring drag (order 0.5 N at nominal speed) and is not the specified task resistance.",
        },
    ]


# --------------------------------------------------------------------------
# Development-only scene tests (construction diagnostics; the BM17 template
# owns the formal functional tests and the reviewer binds them).
# --------------------------------------------------------------------------
STROKE_M = 2 * CRANK_R / 1000.0           # 0.040 m nominal
MIN_LEG_M = 0.038                         # per-leg travel accepted by the cycle counter
RETURN_TOL_M = 0.002
CYCLE_S = 1.0                             # 60 rpm normal hand/motor crank speed
STARTUP_S = 1.0
RESISTANCE_N = 30.0


def tests():
    # Same controller numbers proposed to the template reviewer in template_adjustment.json.
    drive = {"joint": "crank_bearing", "mode": "speed", "value": 2 * pi / CYCLE_S,
             "max_effort": 2.0, "gain": 4.0, "damping": 0.05}
    end = STARTUP_S + 3 * CYCLE_S
    common_checks = [
        {"id": "two_full_cycles", "criterion_ids": ["task"],
         "purpose": "Piston completes at least two consecutive full reciprocations after the startup window",
         "expression": f"cycles(window(signal('piston.position.x_m'), {STARTUP_S}, {end}), {MIN_LEG_M}, {RETURN_TOL_M}) >= 2"},
        {"id": "travel_matches_crank", "criterion_ids": ["task"],
         "purpose": "Total piston travel equals the 40 mm crank stroke within 1 mm",
         "expression": f"abs(span(signal('piston.position.x_m')) - {STROKE_M}) <= 0.001"},
        {"id": "wrist_pin_retained", "criterion_ids": ["task"],
         "purpose": "Small-end connection never releases", "expression": "min(signal('wrist_pin.active')) >= 1"},
        {"id": "crank_pin_retained", "criterion_ids": ["task"],
         "purpose": "Big-end connection never releases", "expression": "min(signal('crank_pin.active')) >= 1"},
        {"id": "guide_retained", "criterion_ids": ["task"],
         "purpose": "Piston stays inside the bore guide", "expression": "min(signal('piston_guide.active')) >= 1"},
        {"id": "no_lateral_drift", "criterion_ids": ["task"],
         "purpose": "Piston axis stays on the bore axis (y, z within 0.1 mm)",
         "expression": "span(signal('piston.position.y_m')) + span(signal('piston.position.z_m')) <= 0.0002"},
        {"id": "crank_turned_three_times", "criterion_ids": ["task"],
         "purpose": "The speed-controlled crank actually completed about three revolutions",
         "expression": f"last(signal('crank_bearing.coordinate')) >= {2 * pi * 2.5}"},
    ]
    return [
        {"id": "unloaded_cycles", "purpose": "BM17-F01 development check: continuous crank rotation drives repeated full strokes with the joints retained",
         "duration_s": end, "step_s": 0.001, "inputs": [dict(drive)], "loads": [], "assertions": common_checks},
        {"id": "loaded_cycles", "purpose": f"BM17-F04 development check: the same strokes against a constant {RESISTANCE_N:.0f} N piston resistance toward the crank (constant_force load mode)",
         "duration_s": end, "step_s": 0.001,
         "inputs": [dict(drive, max_effort=4.0)],
         "loads": [{"body": "piston", "force_n": [-RESISTANCE_N, 0.0, 0.0]}],
         "assertions": common_checks + [
             {"id": "drive_effort_bounded", "criterion_ids": ["task"],
              "purpose": "Crank torque stays within the 4 N m loaded limit",
              "expression": "max(abs(signal('input.crank_bearing.effort'))) <= 4.0"}]},
    ]


def build():
    parts = {
        "base_plate": Part(base_plate(), "frame", "fixed", DENSITY_CAST_IRON, [0.35, 0.35, 0.38]),
        "pedestal_left": Part(pedestal(-PED_Z), "frame", "fixed", DENSITY_CAST_IRON, [0.35, 0.35, 0.38]),
        "pedestal_right": Part(pedestal(PED_Z), "frame", "fixed", DENSITY_CAST_IRON, [0.35, 0.35, 0.38]),
        "cylinder_block": Part(cylinder_block(), "frame", "fixed", DENSITY_CAST_IRON, [0.45, 0.45, 0.48]),
        "cylinder_head": Part(cylinder_head(), "frame", "fixed", DENSITY_CAST_IRON, [0.45, 0.45, 0.48]),
        "crankshaft": Part(crankshaft(), "crankshaft", "dynamic", DENSITY_STEEL, [0.75, 0.55, 0.2]),
        "connecting_rod": Part(connecting_rod(), "connecting_rod", "dynamic", DENSITY_STEEL, [0.2, 0.45, 0.8]),
        "piston": Part(piston(), "piston", "dynamic", DENSITY_ALUMINIUM, [0.8, 0.25, 0.25]),
    }
    return Asset(
        parts=parts,
        units="mm",
        joints=joints(),
        tests=tests(),
        gravity_m_s2=[0.0, -9.81, 0.0],
        description=("BM17 dry piston pump: horizontal single-cylinder crank-slider. Crank radius 20 mm -> 40 mm stroke, "
                     "rod 80 mm, 30 mm trunk piston in a 30.6 mm bore. Drive input: revolute crank_bearing. "
                     "Output: piston.position.x_m along the bore axis."),
        dependencies=[],
    )
