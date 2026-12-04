"""One-way ratcheting screwdriver - rebuildable CAD source for the Slim harness.

World frame (assembled coordinates, millimetres in this file):
  +X  tool axis, pointing from the handle toward the bit tip / screw
  +Y  vertical (gravity is -Y); the fixture base plate lies below the tool
  +Z  completes the right-handed frame

Working direction: the bit advances (tightens) when it rotates about +X in the
right-hand sense (positive body angle about +X). Polar angles in the YZ plane
are measured from +Y toward +Z, so a positive rotation about +X increases them.

Rigid bodies (each is one STEP file, see parts.json):
  handle      grip tube + conical neck + ratchet head housing with the pawl slot
  bit_shaft   ratchet wheel, drive shank, 1/4" hex bit, M6 screw (turn together)
  pawl        radially sliding steel pawl (plunger) with a small nose that
              engages the wheel teeth; prismatic joint in the housing slot
  pawl_spring helical compression spring above the pawl (elastic reference
              body; modelled as an equivalent linear_spring element,
              collision excluded)
  workbench   fixed base plate, screw workpiece block and handle support ring

Function-critical contact: pawl nose <-> ratchet wheel teeth (mesh contact).
The pawl slides along a radial axis; the driving flank of every tooth is
parallel to that axis, so the drive load is carried by the slot (prismatic
joint) and puts no force along the pawl travel.  The screw-thread friction
that holds the screw against pawl drag and against the specified opposing
torque is an equivalent friction_clutch element on the screw_thread revolute
joint (thread contact itself is excluded via a flexible contact region so the
ideal joint + clutch own that interface).
"""
from __future__ import annotations

import math

from build123d import (Box, CenterOf, Circle, Cylinder, Helix, Plane, Polygon, Pos, RegularPolygon,
                       Rot, extrude, sweep)

from simulation_ready_cad_workflow.validation_pipeline.slim_harness.asset import Asset, Part

# ----------------------------------------------------------------------------
# Key dimensions (mm)
# ----------------------------------------------------------------------------
N_TEETH = 24
PITCH = 2 * math.pi / N_TEETH
R_TIP = 15.0          # ratchet tooth tip radius
R_ROOT = 14.2         # ratchet tooth root radius (tooth height 0.8)
LAND_DEG = 3.0        # flat crest land (0.8 mm wide): the pawl nose edge crosses a face, not a sharp line
WHEEL_X0, WHEEL_X1 = -32.0, -12.0   # ratchet wheel axial span
SHANK_D = 10.0        # drive shank diameter (wheel is keyed/press fitted on it)
HOUSING_D = 66.0      # ratchet head outer diameter
CAVITY_R = 16.3       # clearance bore around the wheel tips
HOUSING_X0, HOUSING_X1 = -40.0, -4.0
WALL = 7.0            # side wall thickness of the housing
CAVITY_X0, CAVITY_X1 = HOUSING_X0 + WALL, HOUSING_X1 - WALL   # -33 .. -11
# sliding pawl (plunger): 16 mm wide (X), 12 mm deep (Z), 10 mm tall body + nose.
# The pawl is 2 mm narrower than the wheel on each side so that its contact
# edges end inside the tooth faces (well-posed vertex/face contacts).
SLOT_CLEAR = 0.25     # running clearance pawl / housing slot (each side)
PAWL_X0, PAWL_X1 = WHEEL_X0 + 2.0, WHEEL_X1 - 2.0
PAWL_XC = (PAWL_X0 + PAWL_X1) / 2
G0 = 0.05             # assembled gap between the nose ridge and the driving flank
NOSE_W = 1.2          # nose width (Z)
NOSE_TILT_DEG = 3.0   # nose underside rises toward the front so only its rear edge meets the ramp
RIDGE_Y = 14.7        # height of the nose drive ridge (mid flank)
FACET_DEG = 45.0      # drive face = two facets at 45 deg meeting on the ridge (line contact)
BACK_CHAMFER_DEG = 30.0   # nose back chamfer: clearance behind edge E for the approaching crest
BODY_Z_DEPTH = 12.0
BODY_Y0 = R_TIP + 0.3 # pawl body underside clears the tooth tips by 0.3 mm when seated
BODY_Y1 = BODY_Y0 + 10.0
Z_FRONT = -G0 - (BODY_Y0 - RIDGE_Y) * math.tan(math.radians(FACET_DEG))   # body front face plane
Z_BACK = Z_FRONT - BODY_Z_DEPTH
PAWL_ZC = (Z_FRONT + Z_BACK) / 2
SPRING_SEAT_Y = 29.0  # top of the slot = spring seat
GRIP_D, GRIP_BORE_D = 34.0, 24.0
GRIP_X0, GRIP_X1 = -150.0, -52.0
CONE_X0, CONE_X1 = -52.0, -40.0
SHANK_X0, SHANK_X1 = -46.0, 40.0
HEX_AF = 6.35         # 1/4 inch hex bit across flats
BIT_X0, BIT_X1 = 30.0, 79.0
SCREW_HEAD_X0, SCREW_HEAD_X1 = 74.0, 79.7
SCREW_SHANK_X1 = 100.0
BLOCK_X0, BLOCK_X1 = 80.2, 110.2
PLATE_Y = -70.0


def polar(r, ang):
    return (r * math.cos(ang), r * math.sin(ang))


def _tooth_profile_points():
    """Saw-tooth ratchet profile (Y, Z): tooth k has its driving flank on the
    radial line at angle k*PITCH (root at R_ROOT, crest at R_TIP), a flat crest
    land of LAND_DEG and a straight ramp from the land down to the root of tooth k+1.  The pocket in front of
    the flank of tooth 0 (angles just below 0, i.e. at the top, -Z side) holds
    the pawl nose; the flank at angle 0 is parallel to the pawl travel (+Y).
    """
    pts = []
    for k in range(N_TEETH):
        a = k * PITCH
        pts.append(polar(R_ROOT, a))
        pts.append(polar(R_TIP, a))
        pts.append(polar(R_TIP, a + math.radians(LAND_DEG)))
    return pts


def ramp_y(z):
    """Height (Y) of the ramp of tooth -1 (land ends at -PITCH+LAND, root at angle 0) at Z=z."""
    cy, cz = polar(R_TIP, -PITCH + math.radians(LAND_DEG))
    ry, rz = R_ROOT, 0.0
    return ry + (z - rz) / (cz - rz) * (cy - ry)


def nose_geometry():
    """Rear bottom edge E and front bottom corner F of the pawl nose (Y, Z)."""
    z_e = -G0 - NOSE_W
    y_e = ramp_y(z_e) + 0.05                        # 0.05 mm above the ramp when seated
    y_f = y_e + NOSE_W * math.tan(math.radians(NOSE_TILT_DEG))
    z_f = -G0 - (RIDGE_Y - y_f) * math.tan(math.radians(FACET_DEG))   # lower drive facet
    return (y_e, z_e), (y_f, z_f)


NOSE_E, NOSE_F = nose_geometry()


def yz_face(points):
    """Polygon in the world YZ plane (local x -> world Y, local y -> world Z)."""
    return Plane.YZ * Polygon(*points, align=None)


def prism_x(face, x0, x1):
    """Extrude a YZ-plane face along +X from x0 to x1."""
    return Pos(x0, 0, 0) * extrude(face, x1 - x0, dir=(1, 0, 0))


def cyl_x(r, x0, x1, cy=0.0, cz=0.0):
    return Pos((x0 + x1) / 2, cy, cz) * Rot(0, 90, 0) * Cylinder(r, x1 - x0)


def hex_x(across_flats, x0, x1):
    face = Plane.YZ * RegularPolygon(across_flats / math.sqrt(3), 6)
    return prism_x(face, x0, x1)


# ----------------------------------------------------------------------------
# handle body: grip, ratchet head housing with pawl slot
# ----------------------------------------------------------------------------
def grip_handle():
    tube = cyl_x(GRIP_D / 2, GRIP_X0, GRIP_X1)
    # hollow grip, closed at the rear end
    tube -= cyl_x(GRIP_BORE_D / 2, GRIP_X0 + 8.0, GRIP_X1 + 0.5)
    # 6 shallow finger flutes for grip
    for i in range(6):
        ang = i * 60.0
        flute = Pos((GRIP_X0 + GRIP_X1) / 2 - 4.0, 0, 0) * Rot(ang, 0, 0) * Pos(0, GRIP_D / 2 + 1.0, 0) * \
            Rot(0, 90, 0) * Cylinder(3.0, GRIP_X1 - GRIP_X0 - 30.0)
        tube -= flute
    # conical neck from the grip to the ratchet head (frustum)
    cone = Pos(CONE_X0, 0, 0) * Rot(0, 90, 0) * _frustum(GRIP_D / 2, HOUSING_D / 2 - 4.0, CONE_X1 - CONE_X0)
    cone -= cyl_x(SHANK_D / 2 + 0.3, CONE_X0 - 1.0, CONE_X1 + 1.0)
    return tube + cone


def _frustum(r0, r1, h):
    from build123d import Cone
    return Pos(0, 0, h / 2) * Cone(r0, r1, h)


def slot_box():
    x0, x1 = PAWL_X0 - SLOT_CLEAR, PAWL_X1 + SLOT_CLEAR      # guide walls 0.25 mm off the pawl sides
    z0, z1 = Z_BACK - SLOT_CLEAR, Z_FRONT + SLOT_CLEAR
    y0, y1 = 8.0, SPRING_SEAT_Y                              # from above the shank bore to the seat
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def ratchet_head():
    body = cyl_x(HOUSING_D / 2, HOUSING_X0, HOUSING_X1)
    # wheel cavity between the two side walls
    body -= cyl_x(CAVITY_R, CAVITY_X0, CAVITY_X1)
    # rectangular pawl slot, radial (+Y) from the cavity up to the spring seat
    body -= slot_box()
    # shank bores through both side walls (running clearance 0.3 mm)
    body -= cyl_x(SHANK_D / 2 + 0.3, HOUSING_X0 - 1.0, HOUSING_X1 + 1.0)
    return body


# ----------------------------------------------------------------------------
# bit_shaft body: ratchet wheel, drive shank, hex bit, screw
# ----------------------------------------------------------------------------
def ratchet_wheel():
    wheel = prism_x(yz_face(_tooth_profile_points()), WHEEL_X0, WHEEL_X1)
    wheel -= cyl_x(SHANK_D / 2, WHEEL_X0 - 1.0, WHEEL_X1 + 1.0)
    return wheel


def drive_shank():
    shank = cyl_x(SHANK_D / 2, SHANK_X0, SHANK_X1)
    # front hex socket (0.075 mm per side clearance) for the 1/4" bit
    shank -= hex_x(HEX_AF + 0.15, BIT_X0, SHANK_X1 + 1.0)
    return shank


def hex_bit():
    bit = hex_x(HEX_AF, BIT_X0, 68.0)
    bit += cyl_x(3.0, 67.0, 71.0)            # neck
    bit += hex_x(5.0, 70.0, BIT_X1)          # 5 mm hex tip
    return bit


def screw():
    head = cyl_x(5.0, SCREW_HEAD_X0, SCREW_HEAD_X1)
    head -= hex_x(5.1, SCREW_HEAD_X0 - 1.0, SCREW_HEAD_X0 + 5.0)   # hex socket
    shank = cyl_x(3.0, SCREW_HEAD_X1 - 0.5, SCREW_SHANK_X1)
    return head + shank


# ----------------------------------------------------------------------------
# pawl (sliding plunger) body
# ----------------------------------------------------------------------------
def pawl_outline():
    """Cross-section (Y, Z) of the pawl: rectangular body plus the nose that
    reaches down into the tooth pocket.  All faces are planar; the drive face is
    two 45 deg facets meeting on a ridge so the flank contact is a line, the
    nose underside is tilted so only its rear edge E rides on the tooth ramp,
    and the back of the nose is a 30 deg chamfer that keeps the nose clear of the
    approaching crest while the rear edge E rides up the tooth ramp on the return stroke."""
    (y_e, z_e), (y_f, z_f) = NOSE_E, NOSE_F
    z_chamfer = z_e - (BODY_Y0 - y_e) / math.tan(math.radians(BACK_CHAMFER_DEG))
    return yz_face([
        (y_f, z_f),                 # F: front bottom corner of the nose
        (RIDGE_Y, -G0),             # drive ridge, G0 in front of the flank plane Z=0
        (BODY_Y0, Z_FRONT),         # upper facet ends at the body underside
        (BODY_Y1, Z_FRONT),         # body front face
        (BODY_Y1, Z_BACK),          # body top / back
        (BODY_Y0, Z_BACK),
        (BODY_Y0, z_chamfer),       # body underside back to the nose chamfer
        (y_e, z_e),                 # E: rear bottom edge of the nose (rides on the ramp)
    ])


def pawl():
    return prism_x(pawl_outline(), PAWL_X0, PAWL_X1)


# ----------------------------------------------------------------------------
# compression spring (elastic reference body, visual + inertia only)
# ----------------------------------------------------------------------------
WIRE_D = 0.5
COIL_MEAN_D = 5.0
COIL_TURNS = 3
SPRING_A = (PAWL_XC, BODY_Y1, PAWL_ZC)            # lower end on the pawl top face
SPRING_B = (PAWL_XC, SPRING_SEAT_Y, PAWL_ZC)      # upper end on the housing seat


def pawl_spring():
    length = SPRING_SEAT_Y - BODY_Y1 - WIRE_D      # coil between the two seats
    pitch = length / COIL_TURNS
    helix = Helix(pitch, length, COIL_MEAN_D / 2)
    section = Plane(origin=helix @ 0, z_dir=helix % 0) * Circle(WIRE_D / 2)
    coil = sweep(section, path=helix)
    # helix runs along local Z from the origin: map Z -> world Y
    return Pos(PAWL_XC, BODY_Y1 + WIRE_D / 2, PAWL_ZC) * Rot(-90, 0, 0) * coil


# ----------------------------------------------------------------------------
# workbench (fixed): base plate, screw workpiece block, handle support ring
# ----------------------------------------------------------------------------
def base_plate():
    # plate top face is at PLATE_Y; the block and the support post stand on it
    return Pos(-25.0, PLATE_Y - 5.0, 0) * Box(300.0, 10.0, 90.0)


def workpiece_block():
    top = 12.0
    block = Pos((BLOCK_X0 + BLOCK_X1) / 2, (PLATE_Y + top) / 2, 0) * Box(BLOCK_X1 - BLOCK_X0, top - PLATE_Y, 40.0)
    block -= cyl_x(3.3, BLOCK_X0 - 1.0, BLOCK_X1 - 5.0)     # tapped hole (thread modelled by clutch)
    return block


def handle_support():
    x0, x1 = -140.0, -128.0
    ring = cyl_x(GRIP_D / 2 + 6.0, x0, x1)
    ring -= cyl_x(GRIP_D / 2 + 0.3, x0 - 1.0, x1 + 1.0)
    post_top = -(GRIP_D / 2 + 3.0)
    post = Pos((x0 + x1) / 2, (PLATE_Y + post_top) / 2, 0) * Box(x1 - x0, post_top - PLATE_Y, 12.0)
    return ring + post


# ----------------------------------------------------------------------------
# Slim asset
# ----------------------------------------------------------------------------
def mm(v):
    return [float(x) / 1000.0 for x in v]


def _mass_center(shapes):
    """Volume-weighted centre of equal-density solids (mm)."""
    total, acc = 0.0, [0.0, 0.0, 0.0]
    for shape in shapes:
        v = shape.volume
        c = shape.center(CenterOf.MASS)
        total += v
        acc = [acc[0] + v * c.X, acc[1] + v * c.Y, acc[2] + v * c.Z]
    return [a / total for a in acc]


def build() -> Asset:
    grip, head, plunger = grip_handle(), ratchet_head(), pawl()
    parts = {
        "grip_handle": Part(grip, "handle", density_kg_m3=2700.0, color=[0.85, 0.25, 0.15, 1.0]),
        "ratchet_head": Part(head, "handle", density_kg_m3=2700.0, color=[0.85, 0.25, 0.15, 1.0]),
        "ratchet_wheel": Part(ratchet_wheel(), "bit_shaft", density_kg_m3=7800.0, color=[0.55, 0.6, 0.7, 1.0]),
        "drive_shank": Part(drive_shank(), "bit_shaft", density_kg_m3=7800.0, color=[0.55, 0.6, 0.7, 1.0]),
        "hex_bit": Part(hex_bit(), "bit_shaft", density_kg_m3=7800.0, color=[0.55, 0.6, 0.7, 1.0]),
        "screw": Part(screw(), "bit_shaft", density_kg_m3=7800.0, color=[0.55, 0.6, 0.7, 1.0]),
        "pawl": Part(plunger, "pawl", density_kg_m3=7800.0, color=[0.95, 0.75, 0.1, 1.0]),
        "pawl_spring": Part(pawl_spring(), "pawl_spring", density_kg_m3=7800.0, color=[0.2, 0.6, 0.9, 1.0]),
        "base_plate": Part(base_plate(), "workbench", role="fixed", color=[0.35, 0.35, 0.38, 1.0]),
        "workpiece_block": Part(workpiece_block(), "workbench", role="fixed", color=[0.35, 0.35, 0.38, 1.0]),
        "handle_support": Part(handle_support(), "workbench", role="fixed", color=[0.35, 0.35, 0.38, 1.0]),
    }

    # body-frame (mass-centre) coordinates of the spring end points
    com_pawl = _mass_center([plunger])
    com_handle = _mass_center([grip, head])
    point_a = mm([SPRING_A[i] - com_pawl[i] for i in range(3)])
    point_b = mm([SPRING_B[i] - com_handle[i] for i in range(3)])

    slide_axis = [[PAWL_XC, BODY_Y0, PAWL_ZC], [PAWL_XC, BODY_Y1, PAWL_ZC]]
    joints = [
        {
            "id": "hand_grip", "type": "revolute", "body_a": "handle", "body_b": "workbench",
            "anchor": [-134.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0],
            "region_a": {"points": [[-140.0, 0.0, 0.0], [-128.0, 0.0, 0.0]], "radius": 18.0},
            "region_b": {"points": [[-140.0, 0.0, 0.0], [-128.0, 0.0, 0.0]], "radius": 18.0},
        },
        {
            "id": "screw_thread", "type": "revolute", "body_a": "bit_shaft", "body_b": "workbench",
            "anchor": [90.0, 0.0, 0.0], "axis": [1.0, 0.0, 0.0],
            "region_a": {"points": [[82.0, 0.0, 0.0], [98.0, 0.0, 0.0]], "radius": 4.0},
            "region_b": {"points": [[82.0, 0.0, 0.0], [98.0, 0.0, 0.0]], "radius": 4.0},
        },
        {
            "id": "pawl_slide", "type": "prismatic", "body_a": "pawl", "body_b": "handle",
            "anchor": [PAWL_XC, (BODY_Y0 + BODY_Y1) / 2, PAWL_ZC], "axis": [0.0, 1.0, 0.0],
            # Equivalent viscous drag of the grease-packed ratchet head: the pawl
            # side faces (about 9 cm^2) shear the grease film (0.25 mm) in the
            # slot. eta*A/h with eta ~ 15 Pa s gives ~55 N s/m; declared nominal.
            "damping": 60.0,
            "region_a": {"points": slide_axis, "radius": 9.5},
            "region_b": {"points": slide_axis, "radius": 9.5},
        },
        {
            "id": "spring_seat", "type": "fixed", "body_a": "pawl_spring", "body_b": "handle",
            "anchor": [PAWL_XC, SPRING_SEAT_Y - 0.5, PAWL_ZC],
            # spring end coil bears on the seat face at the top of the slot
            "region_a": {"points": [[PAWL_XC, BODY_Y1 + 1.0, PAWL_ZC], [PAWL_XC, SPRING_SEAT_Y, PAWL_ZC]], "radius": 3.5},
            "region_b": {"points": [[PAWL_XC, SPRING_SEAT_Y - 1.0, PAWL_ZC], [PAWL_XC, SPRING_SEAT_Y + 2.0, PAWL_ZC]], "radius": 3.5},
        },
    ]

    equivalent_elasticity = {
        "schema_version": "slim_equivalent_elasticity_v1",
        "units": "m",
        "elastic_reference_body_ids": ["pawl_spring"],
        "flexible_contact_regions": [
            {
                "id": "screw_thread_engagement",
                "body_pair": ["bit_shaft", "workbench"],
                "region_owner_body": "bit_shaft",
                "shape": "cylinder",
                "axis_origin_source_m": mm([BLOCK_X0, 0.0, 0.0]),
                "axis_direction_source": [1.0, 0.0, 0.0],
                "radius_m": 0.0036,
                "axial_interval_m": [0.0, (BLOCK_X1 - 5.0 - BLOCK_X0) / 1000.0],
                "source_refs": [{"path": "model.py", "locator": "screw() shank / workpiece_block() tapped hole"}],
            }
        ],
        "elements": [
            {
                "id": "pawl_compression_spring",
                "kind": "linear_spring",
                "body_a": "pawl",
                "body_b": "handle",
                "source_body_ids": ["pawl_spring"],
                "point_a_body_m": point_a,
                "point_b_body_m": point_b,
                "stiffness_n_m": 100.0,
                "rest_length_m": 0.0097,
                "damping_n_s_m": 2.0,
                "working_range_m": [0.0025, 0.0110],
                "parameter_basis": {
                    "method": "declared_nominal",
                    "calibration": "not_calibrated",
                    "rationale": "Music-wire compression spring, wire d=0.5 mm, mean coil D=5.0 mm, 3 active turns: "
                                 "k = G d^4 / (8 D^3 N_a) = 79e9*0.5e-3^4/(8*5e-3^3*3) ~ 1.6e3 N/m for a stiff coil; "
                                 "a lightly wound pawl spring of k=100 N/m (free length 9.7 mm, 6.0 mm assembled "
                                 "compression, 0.60 N seating force plus ~0.15 N pawl weight) is declared so the 15 g "
                                 "pawl re-seats at a few cm/s in the grease-packed head.",
                    "operating_scope": "Pawl travel of at most 1.5 mm about the assembled pose; passive spring only.",
                    "source_refs": [{"path": "model.py", "locator": "pawl_spring() / SPRING_A / SPRING_B"}],
                },
            },
            {
                "id": "screw_thread_friction",
                "kind": "friction_clutch",
                "joint_id": "screw_thread",
                "body_a": "bit_shaft",
                "body_b": "workbench",
                "source_body_ids": ["bit_shaft"],
                "axis_a_body": [1.0, 0.0, 0.0],
                "mu": 0.15,
                "effective_radius_m": 0.0027,
                "normal_stiffness_n_m": 1.0e6,
                "preload_displacement_m": 6.17e-4,
                "parameter_basis": {
                    "method": "declared_nominal",
                    "calibration": "not_calibrated",
                    "rationale": "M6 machine screw partly driven into a tapped steel block: thread pitch radius 2.7 mm, "
                                 "lubricated steel/steel mu=0.15, axial preload 617 N (k=1e6 N/m x 0.617 mm) gives a "
                                 "Coulomb holding torque of 0.25 N m. This is the resistance a real screw offers to being "
                                 "backed out by pawl drag and it is the reaction path for the specified opposing torque; "
                                 "the forward stroke must overcome it as well.",
                    "operating_scope": "Quasi-static screw rotation about +X at hand speeds (< 15 rad/s).",
                    "source_refs": [{"path": "model.py", "locator": "screw() / workpiece_block() / joint screw_thread"}],
                },
            },
        ],
    }

    # Development diagnostics only (the BM13 template owns the formal tests).
    # Slim's speed input is semi-implicit (gain/(1+gain*dt/I)); gain 0.3 here
    # gives an effective ~0.08 N m s/rad, close to the explicit template gain 0.1.
    phase, speed, torque, gain = 0.35, 6.0, 1.2, 0.3
    n = 3
    duration = 2 * n * phase

    def dev_test(test_id, purpose, loaded):
        inputs, assertions = [], []
        for i in range(n):
            a, b, c = 2 * i * phase, (2 * i + 1) * phase, (2 * i + 2) * phase
            inputs += [
                {"joint": "hand_grip", "mode": "speed", "value": speed, "max_effort": torque, "gain": gain,
                 "start_s": a, "end_s": b},
                {"joint": "hand_grip", "mode": "speed", "value": -speed, "max_effort": torque, "gain": gain,
                 "start_s": b, "end_s": c},
            ]
            w = 0.002
            assertions += [
                {"id": f"advance_{i}", "purpose": "each forward handle stroke turns the bit in the working direction",
                 "expression": f"first(window(signal('bit_shaft.angle.x_rad'),{b - w},{b}))"
                               f"-first(window(signal('bit_shaft.angle.x_rad'),{a},{a + w})) >= 0.25"},
                {"id": f"no_return_drive_{i}", "purpose": "the return stroke does not undo the bit rotation",
                 "expression": f"first(window(signal('bit_shaft.angle.x_rad'),{b - w},{b}))"
                               f"-min(window(signal('bit_shaft.angle.x_rad'),{b},{c})) <= 0.05"},
                {"id": f"handle_reversed_{i}", "purpose": "the handle really swings back",
                 "expression": f"first(window(signal('handle.angle.x_rad'),{b - w},{b}))"
                               f"-first(window(signal('handle.angle.x_rad'),{c - w},{c})) > 0"},
            ]
        loads = []
        if loaded:
            loads.append({"id": "bit_resistance", "body": "bit_shaft", "torque_nm": [-0.08, 0.0, 0.0],
                          "start_s": 0.0, "end_s": duration})
        return {"id": test_id, "purpose": purpose, "duration_s": duration, "step_s": 0.001,
                "inputs": inputs, "loads": loads, "assertions": assertions}

    tests = [
        dev_test("dev_ratchet_free", "Back-and-forth handle motion advances the bit one way with no external load", False),
        dev_test("dev_ratchet_loaded", "Same motion while an opposing 0.08 N m torque acts on the bit", True),
    ]

    return Asset(
        parts=parts,
        units="mm",
        joints=joints,
        tests=tests,
        gravity_m_s2=[0.0, -9.81, 0.0],
        description="One-way ratcheting screwdriver: sliding-pawl ratchet head on a grip handle, "
                    "driving a 1/4 inch hex bit seated in an M6 screw held by a fixed workpiece block.",
        equivalent_elasticity=equivalent_elasticity,
    )


if __name__ == "__main__":
    asset = build()
    print(f"{len(asset.parts)} parts, NOSE_E={NOSE_E}, NOSE_F={NOSE_F}")
