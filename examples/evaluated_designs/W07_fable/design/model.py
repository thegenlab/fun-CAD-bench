"""Reduction hand winch with ratchet reverse lock and a lever-operated release.

Rebuildable modeling source for the Slim asset builder (build123d, millimetres).
World frame: Z up, gravity [0, 0, -9.81] m/s^2 (the Harness hanging-cable load
fixture requires a Z-up scene). All shaft axes are parallel to +Y.

Layout (see README.md for the operating instructions):
  * frame  (fixed) : two side cheeks with the pressed-in ball bearing outer rings,
                     a back plate bolted to a vertical post, and the pawl pivot
                     stud (one welded steel frame, one fixed body).
  * drum   (dynamic): rope drum (barrel + flanges), drum shaft, 68-tooth spur gear.
  * input  (dynamic): input shaft, 17-tooth pinion, 24-tooth ratchet wheel,
                     crank arm and grip.
  * pawl   (dynamic): gravity-seated ratchet pawl whose upper tail is the
                     release lever (push the knob toward +X to release).

Reduction: 68 / 17 = 4.0 (input turns / drum turns). The drum winds the rope
when it rotates positively about +Y (right-hand rule); the rope leaves the
barrel on the -X side and hangs straight down.

The rope and the hanging load are not rigid bodies. They are supplied by the
Harness test fixture (benchmark_templates.fixtures.add_hanging_cable_load), a
finite tension-only cable acting at the documented rope pitch radius. The
external spur pair is declared through the Harness `spur_gears` equivalent
tooth model (finite tooth stiffness); the ratchet/pawl lock is simulated with
the original source geometry contact.
"""
from __future__ import annotations

import math

from build123d import (Cylinder, Polyline, Pos, Vector, extrude, make_face)

from simulation_ready_cad_workflow.validation_pipeline.slim_harness.asset import Asset, Part

# --------------------------------------------------------------------------
# Design parameters (millimetres unless stated). Chosen by the author; the
# task does not specify them. Sources: standard 20 deg spur gear proportions,
# common hand-winch proportions, nominal steel density 7800 kg/m^3.
# --------------------------------------------------------------------------
MODULE = 2.0                 # spur module, mm
TEETH_PINION = 17            # minimum standard unshifted count accepted by the Harness
TEETH_GEAR = 68              # 68/17 = 4.0 reduction
PRESSURE_ANGLE_DEG = 20.0
FACE_WIDTH = 12.0            # both gears, mm
BACKLASH_PER_TOOTH = 0.10    # tooth thinning at the pitch circle, mm (0.2 mm circumferential backlash)
ROOT_EXTRA = 0.10            # root radius margin over the standard 1.25*m dedendum, mm
GEAR_Y = 80.0                # gear mid-plane Y, mm (both gears share the band [74, 86])
GEAR_HUB_R = 15.0            # drum gear hub radius, mm

CENTER_DISTANCE = MODULE * (TEETH_PINION + TEETH_GEAR) / 2.0   # 85 mm
INPUT_ANGLE_DEG = 60.0       # direction from the drum axis to the input axis (XZ plane)
XI = CENTER_DISTANCE * math.cos(math.radians(INPUT_ANGLE_DEG))  # input axis X
ZI = CENTER_DISTANCE * math.sin(math.radians(INPUT_ANGLE_DEG))  # input axis Z

DRUM_SHAFT_R = 8.0
INPUT_SHAFT_R = 6.0
# Deep-groove ball bearings (rings only). The rolling elements are not modelled;
# the Harness revolute joint is the equivalent of the rolling contact and carries
# the radial/axial load. Inner rings are pressed on the shafts (dynamic bodies),
# outer rings are pressed into the cheeks (frame). The ball space between the rings
# is also what keeps the native shaft/frame collision meshes apart.
# input: 6001 (12 x 28 x 8). drum: 16 x 35 x 10 (6202/16 variant), protruding 1 mm.
DRUM_BEARING = {"bore_r": DRUM_SHAFT_R, "inner_od_r": 11.0, "outer_id_r": 14.5, "od_r": 17.5, "width": 10.0}
INPUT_BEARING = {"bore_r": INPUT_SHAFT_R, "inner_od_r": 8.5, "outer_id_r": 11.5, "od_r": 14.0, "width": 8.0}
BARREL_R = 30.0
BARREL_HALF_LEN = 39.0       # 78 mm barrel (about 19 turns of 4 mm rope per layer)
FLANGE_R = 48.0
FLANGE_T = 6.0
ROPE_DIAMETER = 4.0
ROPE_PITCH_RADIUS = BARREL_R + ROPE_DIAMETER / 2.0   # 32 mm, first rope layer

CHEEK_T = 8.0
CHEEK_Y_IN = 60.0            # inner faces at Y = +-60
CHEEK_X = (-45.0, 100.0)
CHEEK_Z = (-50.0, 128.0)
BACK_PLATE_X = (100.0, 108.0)

# Ratchet wheel (on the input shaft, -Y side)
RATCHET_TEETH = 24           # fine pitch (0.26 rad): short free travel before the lock engages
RATCHET_TIP_R = 22.0         # small radius keeps the tooth surface speed (and lock impact speed) low
RATCHET_ROOT_R = 19.0        # 3.0 mm tooth height
RATCHET_RAKE_DEG = 10.0      # locking face tilt from radial (positive rake, no overhang)
RATCHET_LAND_DEG = 0.0       # sharp sawtooth: the ramp runs straight to the tip, so the pawl apex
                             # rides the ramp to the tip circle and drops; a tip land would create a
                             # corner event where native contact briefly loses the sliding apex
RATCHET_Y = (-80.0, -72.0)
# The pawl is 1 mm wider than the ratchet wheel on each side. Mechanically this keeps the
# whole tooth face inside the pawl face; numerically it removes coplanar end faces and
# coincident parallel edge ends between the two contacting solids, so every native
# contact is an interior vertex-face or crossing edge-edge pair with a defined normal.
PAWL_Y = (RATCHET_Y[0] - 1.0, RATCHET_Y[1] + 1.0)
PAWL_PIN_R = 4.0
PAWL_BORE_R = 4.25
PAWL_FACE_CLEARANCE = 0.30   # nose to locking face at the assembled pose, mm
PAWL_RAMP_CLEARANCE = 0.30   # nose apex to ramp, mm
PAWL_HEEL_RELIEF_DEG = 0.0   # heel face parallel to the tooth ramp (see pawl_geometry)
PAWL_NOSE_R = 0.8            # pawl nose tip radius, mm
# Revision 2 (motion audit r01: input/pawl overlap 4.5e-3 mm^3 at the first lock impact).
# The nose face was parallel to the tooth locking face, so the few-micrometre native
# contact penetration at the impact was spread over an 8 mm x 3 mm near-coplanar patch.
# Two real pawl details confine the contact to a point: the nose face is relieved
# (tilted away from the locking face) so only the rounded tip touches, and the nose is
# crowned across its width (two 5.7 deg chamfers meeting at a mid-width ridge) so the
# tooth face bears on the ridge, not on the full 8 mm width. Clearances at mid-width and
# the pivot/force-line geometry are unchanged.
PAWL_FACE_RELIEF = 0.40      # extra offset of the face-top end of the nose face from the locking face, mm
PAWL_CROWN_SLOPE = 0.30      # crown chamfer slope (recession per mm of half-width), 1.5 mm at the pawl side faces.
                             # Revision 3: raised from 0.10. With 0.10 the audited hold-phase overlap at the
                             # ridge was 1.1e-3 mm^3 (just above the 1e-3 mm^3 boolean round-off floor); the
                             # contact volume for a given native penetration scales about 1/slope, so the
                             # steeper crown confines the tooth-face contact to a narrower ridge. At the ratchet
                             # edges (|y| = 4 mm) the nose recedes 1.2 mm, the ridge still engages the full 3 mm tooth.
PAWL_CROWN_BOX = (-3.0, 9.0, -4.0, 9.0)   # crown cut region around the nose apex: (n_min, n_max, f_min, f_max) mm
PAWL_ARM_LENGTH = 40.0       # nose reference point to pivot along the face normal
PAWL_PIVOT_OFFSET = 0.5      # pivot offset above the tooth-force line, mm. Small positive value:
                             # the load still seats the nose (moment e*N), but the release torque
                             # under load is N*(e + mu*L) = N*12.5 mm instead of N*14 mm with 2 mm,
                             # so the lever can lift the pawl while the crank is pushed back.
PAWL_HOOK_CLEARANCE = 1.5    # hook underside radius over the tooth tips

CRANK_RADIUS = 110.0
CRANK_Y = (92.0, 100.0)
GRIP_R = 10.0
GRIP_LEN = 78.0

STEEL = 7800.0
ALUMINIUM = 2700.0


# --------------------------------------------------------------------------
# 2-D helpers (profiles are drawn in the world XZ plane and extruded along +Y)
# --------------------------------------------------------------------------
def prism_xz(points_xz, y0, y1):
    """Closed polygon in the XZ plane extruded from Y=y0 to Y=y1."""
    pts = [Vector(x, y0, z) for x, z in points_xz]
    return extrude(make_face(Polyline(*pts, close=True)), amount=y1 - y0, dir=(0, 1, 0))


def cyl_y(radius, y0, y1, x=0.0, z=0.0):
    """Cylinder with its axis parallel to Y spanning [y0, y1]."""
    return Pos(x, 0.5 * (y0 + y1), z) * Cylinder(radius, y1 - y0, rotation=(90, 0, 0))


def polar(cx, cz, r, phi):
    return (cx + r * math.cos(phi), cz + r * math.sin(phi))


def involute_gear_points(teeth, module, alpha_deg, cx, cz, phase, backlash=BACKLASH_PER_TOOTH,
                         root_extra=ROOT_EXTRA, flank_divisions=2, root_divisions=1):
    """Polygon of a standard external involute spur gear (tip = m(N/2+1), root = m(N/2-1.25)+root_extra).

    `phase` is the polar angle (XZ plane, from +X toward +Z) of the centre of tooth 0.
    Flanks are true involutes sampled at `flank_divisions`; tip and root arcs are
    polylines whose vertices lie exactly on the tip / root circles.
    """
    alpha = math.radians(alpha_deg)
    rp = module * teeth / 2.0
    ra = rp + module
    rr = rp - 1.25 * module + root_extra
    rb = rp * math.cos(alpha)
    half_thickness_angle_p = (math.pi * module / 2.0 - backlash) / (2.0 * rp)

    def inv(a):
        return math.tan(a) - a

    def half_angle(r):
        return half_thickness_angle_p + inv(alpha) - inv(math.acos(rb / r))

    r_start = max(rb, rr)
    radii = [r_start + (ra - r_start) * i / flank_divisions for i in range(flank_divisions + 1)]
    pitch = 2.0 * math.pi / teeth
    pts = []
    for k in range(teeth):
        tc = phase + k * pitch
        if rr < rb:
            pts.append((rr, tc - half_angle(rb)))
        for r in radii:
            pts.append((r, tc - half_angle(r)))
        pts.append((ra, tc))
        for r in reversed(radii):
            pts.append((r, tc + half_angle(r)))
        if rr < rb:
            pts.append((rr, tc + half_angle(rb)))
        # root arc to the next tooth
        a0 = tc + half_angle(r_start)
        a1 = tc + pitch - half_angle(r_start)
        for i in range(1, root_divisions):
            pts.append((rr, a0 + (a1 - a0) * i / root_divisions))
    return [polar(cx, cz, r, a) for r, a in pts]


def ratchet_geometry(cx, cz):
    """Sawtooth ratchet profile plus the tooth-0 locking face used to place the pawl.

    Reverse (blocked) rotation of the input is +omega about +Y, which moves the wheel
    surface toward decreasing polar angle phi. Each tooth therefore has its steep
    locking face at its low-phi edge and a ramp descending toward high phi.
    Tooth 0 has its root corner exactly at phi = 90 deg (top of the wheel).
    """
    pitch = 2.0 * math.pi / RATCHET_TEETH
    rake = math.radians(RATCHET_RAKE_DEG)
    land = math.radians(RATCHET_LAND_DEG)
    rr, rt = RATCHET_ROOT_R, RATCHET_TIP_R
    # face length h with |A + h f| = rt, f tilted by `rake` from radial toward +phi
    h = -rr * math.cos(rake) + math.sqrt(rr * rr * math.cos(rake) ** 2 - rr * rr + rt * rt)
    pts = []
    faces = []
    for k in range(RATCHET_TEETH):
        th = math.pi / 2.0 + k * pitch
        rhat = (math.cos(th), math.sin(th))
        phat = (-math.sin(th), math.cos(th))
        f = (math.cos(rake) * rhat[0] + math.sin(rake) * phat[0],
             math.cos(rake) * rhat[1] + math.sin(rake) * phat[1])
        A = (cx + rr * rhat[0], cz + rr * rhat[1])
        B = (A[0] + h * f[0], A[1] + h * f[1])
        phi_B = math.atan2(B[1] - cz, B[0] - cx)
        Bland = polar(cx, cz, rt, phi_B + land)
        pts += [A, B] + ([Bland] if RATCHET_LAND_DEG > 0 else [])
        faces.append({"A": A, "B": B, "f": f, "h": h, "Bland": Bland})
    return pts, faces


def pawl_geometry(cx, cz):
    """Pawl polygon (XZ, assembled pose), pivot point and geometric checks.

    The nose is a wedge matching the tooth space of tooth 0 with explicit clearances.
    The pivot P lies on the tooth-force line (face normal through the nose reference
    point) offset by PAWL_PIVOT_OFFSET toward the tooth tip so that the locking force
    produces a small self-seating moment while the release rotation lifts the nose
    almost parallel to the locking face.
    """
    _, faces = ratchet_geometry(cx, cz)
    face0 = faces[0]
    prev = faces[-1]
    A, f, h = face0["A"], face0["f"], face0["h"]
    n = (f[1], -f[0])  # face outward normal (toward -phi side, where the nose sits)
    # ramp of the previous tooth: from its land end down to A
    g = (A[0] - prev["Bland"][0], A[1] - prev["Bland"][1])
    gl = math.hypot(*g)
    g = (g[0] / gl, g[1] / gl)
    m = (-g[1], g[0])
    if m[0] * (A[0] - cx) + m[1] * (A[1] - cz) < 0:
        m = (-m[0], -m[1])  # outward normal of the ramp (away from the wheel centre)
    c, c2 = PAWL_FACE_CLEARANCE, PAWL_RAMP_CLEARANCE

    def P_(base, s_n, s_f):
        return (base[0] + s_n * n[0] + s_f * f[0], base[1] + s_n * n[1] + s_f * f[1])

    apex = (A[0] + c * n[0] + c2 * m[0], A[1] + c * n[1] + c2 * m[1])
    # Relieved nose face: the face-top end sits PAWL_FACE_RELIEF further from the locking
    # face than the rounded tip, so the tooth face contacts the tip arc, never a coplanar patch.
    face_top = P_(A, c + PAWL_FACE_RELIEF, h - 0.5)
    nose_top = P_(A, c + PAWL_FACE_RELIEF + 0.6, h + 4.0)
    R = P_(A, c, 0.5 * h)  # nose reference point (mid-face)
    L, e = PAWL_ARM_LENGTH, PAWL_PIVOT_OFFSET
    P = (R[0] + L * n[0] + e * f[0], R[1] + L * n[1] + e * f[1])
    boss_r = 9.0
    # hook underside: arc concentric with the wheel at rt + clearance
    r_hook = RATCHET_TIP_R + PAWL_HOOK_CLEARANCE
    phi_P = math.atan2(P[1] - cz, P[0] - cx)
    # heel: from the apex outward along the ramp direction, relieved by PAWL_HEEL_RELIEF
    # away from the ramp. While the wheel ratchets forward the pawl rotates about its
    # pivot and the heel line tilts toward the ramp; the relief keeps the nose apex (not
    # the heel corner) as the point that rides up the tooth ramp, so the apex reaches
    # the tip circle exactly when the tooth tip passes under it.
    relief = math.tan(math.radians(PAWL_HEEL_RELIEF_DEG))
    heel_dir = (-g[0] + relief * m[0], -g[1] + relief * m[1])
    hl = math.hypot(*heel_dir)
    heel_dir = (heel_dir[0] / hl, heel_dir[1] / hl)
    # solve |apex + t*heel_dir - C| = r_hook
    ax, az = apex[0] - cx, apex[1] - cz
    b = 2 * (ax * heel_dir[0] + az * heel_dir[1])
    cc = ax * ax + az * az - r_hook * r_hook
    t = (-b + math.sqrt(b * b - 4 * cc)) / 2
    heel_top = (apex[0] + t * heel_dir[0], apex[1] + t * heel_dir[1])
    phi_heel = math.atan2(heel_top[1] - cz, heel_top[0] - cx)
    arc = [polar(cx, cz, r_hook, phi_P + (phi_heel - phi_P) * i / 12) for i in range(0, 13)]
    top_pt = (P[0] + 0.8 * boss_r * f[0], P[1] + 0.8 * boss_r * f[1])
    bottom_pt = (P[0] - 0.8 * boss_r * f[0], P[1] - 0.8 * boss_r * f[1])
    # Rounded nose tip (radius PAWL_NOSE_R, tangent to the locking-face side and to the
    # heel face). A real pawl nose is never a sharp corner; for the native contact it
    # also gives a well-defined normal while the nose rides over the sharp tooth tip.
    u1 = (face_top[0] - apex[0], face_top[1] - apex[1])
    u2 = (heel_top[0] - apex[0], heel_top[1] - apex[1])
    u1 = (u1[0] / math.hypot(*u1), u1[1] / math.hypot(*u1))
    u2 = (u2[0] / math.hypot(*u2), u2[1] / math.hypot(*u2))
    half = 0.5 * math.acos(max(-1.0, min(1.0, u1[0] * u2[0] + u1[1] * u2[1])))
    bis = (u1[0] + u2[0], u1[1] + u2[1])
    bl = math.hypot(*bis)
    rho = PAWL_NOSE_R
    centre = (apex[0] + bis[0] / bl * rho / math.sin(half), apex[1] + bis[1] / bl * rho / math.sin(half))
    tl_ = rho / math.tan(half)
    t1 = (apex[0] + u1[0] * tl_, apex[1] + u1[1] * tl_)
    t2 = (apex[0] + u2[0] * tl_, apex[1] + u2[1] * tl_)
    a1 = math.atan2(t1[1] - centre[1], t1[0] - centre[0])
    a2 = math.atan2(t2[1] - centre[1], t2[0] - centre[0])
    while a2 - a1 > math.pi:
        a2 -= 2 * math.pi
    while a1 - a2 > math.pi:
        a2 += 2 * math.pi
    nose_arc = [(centre[0] + rho * math.cos(a2 + (a1 - a2) * i / 4), centre[1] + rho * math.sin(a2 + (a1 - a2) * i / 4))
                for i in range(0, 5)]  # from the heel-side tangent point to the face-side tangent point
    polygon = nose_arc + [face_top, nose_top, top_pt, bottom_pt] + arc[:-1] + [heel_top]
    # release lever (tail) direction and knob
    tail_dir = (-0.15, 1.0)
    tl = math.hypot(*tail_dir)
    tail_dir = (tail_dir[0] / tl, tail_dir[1] / tl)
    knob = (P[0] + 50.0 * tail_dir[0], P[1] + 50.0 * tail_dir[1])
    return {"polygon": polygon, "pivot": P, "boss_r": boss_r, "nose_ref": R, "normal": n, "face_dir": f,
            "knob": knob, "tail_dir": tail_dir, "apex": apex, "face_top": face_top, "heel_top": heel_top,
            "face_length": h}


# --------------------------------------------------------------------------
# Solids
# --------------------------------------------------------------------------
def bearing_span(y0, y1, brg):
    """Axial extent of a bearing centred on the cheek [y0, y1]."""
    yc = 0.5 * (y0 + y1)
    return yc - brg["width"] / 2, yc + brg["width"] / 2


def inner_ring(brg, y0, y1, x, z):
    """Bearing inner ring centred on the cheek [y0, y1], pressed on the shaft."""
    ya, yb = bearing_span(y0, y1, brg)
    return cyl_y(brg["inner_od_r"], ya, yb, x, z) - cyl_y(brg["bore_r"], ya - 1, yb + 1, x, z)


CHEEKS = (("a", (-CHEEK_Y_IN - CHEEK_T, -CHEEK_Y_IN)), ("b", (CHEEK_Y_IN, CHEEK_Y_IN + CHEEK_T)))


def build_frame():
    parts = {}
    cheek_pts = [(CHEEK_X[0], CHEEK_Z[0]), (CHEEK_X[1], CHEEK_Z[0]), (CHEEK_X[1], CHEEK_Z[1]),
                 (CHEEK_X[0] + 30.0, CHEEK_Z[1]), (CHEEK_X[0], CHEEK_Z[1] - 60.0)]
    for side, (y0, y1) in CHEEKS:
        cheek = prism_xz(cheek_pts, y0, y1)
        cheek -= cyl_y(DRUM_BEARING["od_r"], y0 - 1, y1 + 1, 0.0, 0.0)
        cheek -= cyl_y(INPUT_BEARING["od_r"], y0 - 1, y1 + 1, XI, ZI)
        parts["cheek_" + side] = Part(cheek, "frame", "fixed", STEEL, [0.55, 0.57, 0.60, 1.0])
        # Ball bearing outer rings pressed into the cheek bores (frame side).
        for shaft, brg, x, z in (("drum", DRUM_BEARING, 0.0, 0.0), ("input", INPUT_BEARING, XI, ZI)):
            ya, yb = bearing_span(y0, y1, brg)
            outer = cyl_y(brg["od_r"], ya, yb, x, z) - cyl_y(brg["outer_id_r"], ya - 1, yb + 1, x, z)
            parts[f"bearing_{shaft}_outer_{side}"] = Part(outer, "frame", "fixed", STEEL, [0.72, 0.50, 0.25, 1.0])
    plate = prism_xz([(BACK_PLATE_X[0], CHEEK_Z[0]), (BACK_PLATE_X[1], CHEEK_Z[0]),
                      (BACK_PLATE_X[1], CHEEK_Z[1]), (BACK_PLATE_X[0], CHEEK_Z[1])],
                     -CHEEK_Y_IN - CHEEK_T, CHEEK_Y_IN + CHEEK_T)
    for y in (-50.0, 50.0):
        for z in (-35.0, 113.0):
            hole = Pos(0.5 * (BACK_PLATE_X[0] + BACK_PLATE_X[1]), y, z) * Cylinder(4.5, 12.0, rotation=(0, 90, 0))
            plate -= hole
    parts["back_plate"] = Part(plate, "frame", "fixed", STEEL, [0.55, 0.57, 0.60, 1.0])
    pawl = pawl_geometry(XI, ZI)
    px, pz = pawl["pivot"]
    # Pawl pivot stud welded to cheek A: shoulder against the cheek, 9 mm journal for the
    # 8 mm pawl bushing (0.5 mm axial float each side) and a retaining head. The short
    # journal also keeps the native pin/bushing collision triangles local.
    y_cheek = -CHEEK_Y_IN - CHEEK_T
    j0, j1 = PAWL_Y[0] - 0.5, PAWL_Y[1] + 0.5
    pin = cyl_y(PAWL_PIN_R, j0, j1, px, pz) + cyl_y(5.5, j1, y_cheek, px, pz) + cyl_y(7.0, j0 - 2.5, j0, px, pz)
    parts["pawl_pin"] = Part(pin, "frame", "fixed", STEEL, [0.75, 0.75, 0.78, 1.0])
    return parts


def build_drum():
    parts = {}
    # Drum weldment: shaft, barrel and both flanges as one welded steel part.
    # 16 mm shaft from 1 mm outside bearing A to 4 mm short of the crank arm plane
    # (Y = 92), with the two press-fitted bearing inner rings modelled as part of the
    # same solid (they never move relative to the shaft). Keeping the shaft one plain
    # cylinder and the rings fused keeps the native collision triangle count low.
    ring_a = bearing_span(*CHEEKS[0][1], DRUM_BEARING)
    weldment = cyl_y(DRUM_SHAFT_R, ring_a[0] - 1.0, CRANK_Y[0] - 4.0)
    for side, (y0, y1) in CHEEKS:
        weldment += inner_ring(DRUM_BEARING, y0, y1, 0.0, 0.0)
    weldment += cyl_y(BARREL_R, -BARREL_HALF_LEN, BARREL_HALF_LEN)
    weldment += cyl_y(FLANGE_R, -BARREL_HALF_LEN - FLANGE_T, -BARREL_HALF_LEN)
    weldment += cyl_y(FLANGE_R, BARREL_HALF_LEN, BARREL_HALF_LEN + FLANGE_T)
    # rope anchor: radial hole in the barrel near flange B (rope tail is clamped here)
    weldment -= Pos(-BARREL_R + 4.0, 40.0, 0.0) * Cylinder(2.0, 14.0, rotation=(0, 90, 0))
    parts["drum_weldment"] = Part(weldment, "drum", "dynamic", STEEL, [0.35, 0.40, 0.70, 1.0])
    beta = math.radians(INPUT_ANGLE_DEG)
    gear_pts = involute_gear_points(TEETH_GEAR, MODULE, PRESSURE_ANGLE_DEG, 0.0, 0.0,
                                    beta + math.pi / TEETH_GEAR)  # tooth space centred toward the pinion
    # Plain 12 mm disc gear with a hub toward cheek B (hub face 1 mm from bearing B).
    y0, y1 = GEAR_Y - FACE_WIDTH / 2, GEAR_Y + FACE_WIDTH / 2
    hub = cyl_y(GEAR_HUB_R, CHEEK_Y_IN + CHEEK_T + 2.0, y0)
    gear = (prism_xz(gear_pts, y0, y1) + hub) - cyl_y(DRUM_SHAFT_R, CHEEK_Y_IN, y1 + 1)
    parts["drum_gear"] = Part(gear, "drum", "dynamic", STEEL, [0.85, 0.65, 0.20, 1.0])
    # Axial location of the drum: the two ball bearings (press-fitted inner rings on the
    # shaft, outer rings in the cheeks). Flange A (Y=-45) and the gear hub (Y=70) are
    # clear of the cheeks and bearings.
    return parts


def build_input():
    parts = {}
    # 12 mm plain input shaft (ratchet seat, bearing A, bearing B, pinion and crank seat)
    # with the two press-fitted 6001 inner rings modelled as part of the shaft solid.
    shaft = cyl_y(INPUT_SHAFT_R, -84.0, CRANK_Y[1], XI, ZI)
    for side, (y0, y1) in CHEEKS:
        shaft += inner_ring(INPUT_BEARING, y0, y1, XI, ZI)
    parts["input_shaft"] = Part(shaft, "input", "dynamic", STEEL, [0.80, 0.80, 0.82, 1.0])
    beta = math.radians(INPUT_ANGLE_DEG)
    pin_pts = involute_gear_points(TEETH_PINION, MODULE, PRESSURE_ANGLE_DEG, XI, ZI,
                                   beta + math.pi)  # tooth centred toward the drum gear
    pinion = prism_xz(pin_pts, GEAR_Y - FACE_WIDTH / 2, GEAR_Y + FACE_WIDTH / 2)
    pinion -= cyl_y(INPUT_SHAFT_R, GEAR_Y - FACE_WIDTH / 2 - 1, GEAR_Y + FACE_WIDTH / 2 + 1, XI, ZI)
    parts["pinion"] = Part(pinion, "input", "dynamic", STEEL, [0.85, 0.65, 0.20, 1.0])
    rat_pts, _ = ratchet_geometry(XI, ZI)
    # plain 8 mm steel disc with 20 sawteeth, bored for the shaft
    ratchet = prism_xz(rat_pts, RATCHET_Y[0], RATCHET_Y[1]) - cyl_y(INPUT_SHAFT_R, RATCHET_Y[0] - 1, RATCHET_Y[1] + 1, XI, ZI)
    parts["ratchet_wheel"] = Part(ratchet, "input", "dynamic", STEEL, [0.70, 0.30, 0.25, 1.0])
    # Axial location of the input shaft: the two ball bearings (press-fitted inner rings).
    # Ratchet (Y=-72) and pinion (Y=74) faces are clear of the cheeks.
    # crank: hub + arm (one solid) pointing along -Z at the assembled pose
    arm_pts = [(XI - 8.0, ZI), (XI + 8.0, ZI), (XI + 6.0, ZI - CRANK_RADIUS), (XI - 6.0, ZI - CRANK_RADIUS)]
    crank = prism_xz(arm_pts, CRANK_Y[0], CRANK_Y[1]) + cyl_y(13.0, CRANK_Y[0], CRANK_Y[1], XI, ZI)
    crank -= cyl_y(INPUT_SHAFT_R, CRANK_Y[0] - 1, CRANK_Y[1] + 1, XI, ZI)
    parts["crank_arm"] = Part(crank, "input", "dynamic", STEEL, [0.20, 0.20, 0.22, 1.0])
    # grip: steel handle sleeve on the crank stud, modelled rigid with the crank (its free
    # spin is not function-critical; one rigid body keeps one density in the asset builder)
    grip = cyl_y(GRIP_R, CRANK_Y[1], CRANK_Y[1] + GRIP_LEN, XI, ZI - CRANK_RADIUS)
    parts["grip"] = Part(grip, "input", "dynamic", STEEL, [0.10, 0.10, 0.10, 1.0])
    return parts


def build_pawl():
    geo = pawl_geometry(XI, ZI)
    px, pz = geo["pivot"]
    body = prism_xz(geo["polygon"], PAWL_Y[0], PAWL_Y[1])
    body += cyl_y(geo["boss_r"], PAWL_Y[0], PAWL_Y[1], px, pz)
    kx, kz = geo["knob"]
    tx, tz = geo["tail_dir"]
    nx, nz = -tz, tx  # perpendicular to the tail
    w = 5.0
    tail = prism_xz([(px + nx * w, pz + nz * w), (kx + nx * w, kz + nz * w),
                     (kx - nx * w, kz - nz * w), (px - nx * w, pz - nz * w)], PAWL_Y[0], PAWL_Y[1])
    body += tail
    body += cyl_y(8.0, PAWL_Y[0] - 2.0, PAWL_Y[1] + 2.0, kx, kz)
    body -= cyl_y(PAWL_BORE_R, PAWL_Y[0] - 1, PAWL_Y[1] + 1, px, pz)
    body -= nose_crown_cut(geo)
    return {"pawl": Part(body, "pawl", "dynamic", STEEL, [0.20, 0.55, 0.25, 1.0])}


def nose_crown_cut(geo):
    """Material removed to crown the pawl nose across its width (two planar chamfers).

    In the nose frame (u along the face normal n from the apex toward the pivot, y across
    the width from the mid-plane, s along the locking-face direction f) the nose keeps only
    u >= PAWL_CROWN_SLOPE * |y| inside the PAWL_CROWN_BOX region, i.e. the tooth-facing
    profile recedes linearly toward both side faces and the full profile survives only on
    the mid-width ridge. Real pawls are crowned the same way to avoid edge loading.
    """
    n = geo["normal"]
    f = geo["face_dir"]
    # u = 0 at the profile point nearest the locking face (the rounded tip, not the sharp
    # theoretical apex), so the mid-width ridge keeps the complete original profile.
    ax, az = min(geo["polygon"], key=lambda q: q[0] * n[0] + q[1] * n[1])
    n3 = Vector(n[0], 0.0, n[1])
    f3 = Vector(f[0], 0.0, f[1])
    y_mid = 0.5 * (PAWL_Y[0] + PAWL_Y[1])
    half_w = 0.5 * (PAWL_Y[1] - PAWL_Y[0]) + 1.0
    u_min, u_max, s_min, s_max = PAWL_CROWN_BOX
    origin = Vector(ax, y_mid, az) + f3 * s_min
    cut = None
    for sign in (1.0, -1.0):
        # wedge in the (u, y) plane: everything below the chamfer plane u = slope*|y| on one side
        corners = [(u_min, 0.0), (0.0, 0.0), (PAWL_CROWN_SLOPE * half_w, sign * half_w), (u_min, sign * half_w)]
        pts = [origin + n3 * u + Vector(0.0, y, 0.0) for u, y in corners]
        wedge = extrude(make_face(Polyline(*pts, close=True)), amount=s_max - s_min, dir=(f3.X, f3.Y, f3.Z))
        cut = wedge if cut is None else cut + wedge
    return cut


# --------------------------------------------------------------------------
# Scene declarations
# --------------------------------------------------------------------------
def joints():
    geo = pawl_geometry(XI, ZI)
    px, pz = geo["pivot"]
    yb0, yb1 = CHEEK_Y_IN, CHEEK_Y_IN + CHEEK_T
    return [
        {"id": "drum_bearing", "type": "revolute", "body_a": "drum", "body_b": "frame",
         "anchor": [0.0, 0.5 * (yb0 + yb1), 0.0], "axis": [0.0, 1.0, 0.0],
         "region_a": {"points": [[0.0, yb0, 0.0], [0.0, yb1, 0.0]], "radius": DRUM_SHAFT_R + 0.5},
         "region_b": {"points": [[0.0, yb0, 0.0], [0.0, yb1, 0.0]], "radius": DRUM_BEARING["outer_id_r"] + 0.5},
         "description": "Drum shaft in the +Y cheek ball bearing (rings modelled, rolling elements replaced by this "
                        "revolute); the -Y cheek bearing is the second support of the same axis."},
        {"id": "input_bearing", "type": "revolute", "body_a": "input", "body_b": "frame",
         "anchor": [XI, 0.5 * (yb0 + yb1), ZI], "axis": [0.0, 1.0, 0.0],
         "region_a": {"points": [[XI, yb0, ZI], [XI, yb1, ZI]], "radius": INPUT_SHAFT_R + 0.5},
         "region_b": {"points": [[XI, yb0, ZI], [XI, yb1, ZI]], "radius": INPUT_BEARING["outer_id_r"] + 0.5},
         "description": "Input shaft in the +Y cheek ball bearing (6001 rings modelled, rolling elements replaced by "
                        "this revolute); the -Y cheek bearing is the second support."},
        {"id": "pawl_pivot", "type": "revolute", "body_a": "pawl", "body_b": "frame",
         "anchor": [px, 0.5 * (PAWL_Y[0] + PAWL_Y[1]), pz], "axis": [0.0, 1.0, 0.0],
         "region_a": {"points": [[px, PAWL_Y[0], pz], [px, PAWL_Y[1], pz]], "radius": PAWL_BORE_R + 0.5},
         "region_b": {"points": [[px, PAWL_Y[0], pz], [px, PAWL_Y[1], pz]], "radius": PAWL_PIN_R + 0.5},
         "damping": 0.02,
         "description": "Pawl bore on the frame pivot pin (greased plain pivot, 0.02 N m s/rad viscous damping so "
                        "the gravity-seated pawl drops into the tooth root without bouncing). Positive rotation "
                        "about +Y lifts the nose (release)."},
    ]


def spur_gears():
    """Harness equivalent external spur pair declaration (SI units)."""
    return [{
        "id": "reduction_mesh",
        "body_a": "input", "body_b": "drum",
        "joint_a": "input_bearing", "joint_b": "drum_bearing",
        "teeth_a": TEETH_PINION, "teeth_b": TEETH_GEAR,
        "module_m": MODULE * 1e-3, "face_width_m": FACE_WIDTH * 1e-3,
        "pressure_angle_rad": math.radians(PRESSURE_ANGLE_DEG),
        "center_a_m": [XI * 1e-3, GEAR_Y * 1e-3, ZI * 1e-3],
        "center_b_m": [0.0, GEAR_Y * 1e-3, 0.0],
        "axis_abs": [0.0, 1.0, 0.0],
        "stiffness_n_m": 2.0e7, "damping_n_s_m": 2000.0,
        "center_tolerance_m": 0.0005, "axis_tolerance_rad": 0.01,
        "parameter_basis": {
            "method": "declared_nominal",
            "calibration": "not_calibrated",
            "rationale": "Nominal single-pair mesh stiffness of steel spur teeth of module 2 mm and 12 mm face width "
                         "(order 1e7 N/m from ISO 6336 c' ~ 14 N/(mm*um) times the face width); damping gives a "
                         "well-damped tooth mode for the reflected inertia of this winch. The equivalent model "
                         "transmits the 4:1 ratio and finite tooth forces; it does not resolve tooth impact, backlash "
                         "(0.2 mm circumferential in the source geometry) or stress.",
            "operating_scope": "Ratio 68/17 external involute pair at the standard centre distance of 85 mm; "
                               "tooth loads up to about 100 N; original tooth geometry remains in the motion audit.",
            "source_refs": [{"path": "model.py", "locator": "involute_gear_points / build_drum / build_input / spur_gears"}],
        },
    }]


def description():
    return ("W07 reduction hand winch: 17/68 spur reduction (4.0:1), rope drum of 30 mm barrel radius "
            "(32 mm rope pitch radius), 24-tooth ratchet on the input shaft with a gravity-seated pawl whose tail "
            "is the release lever. Z up, gravity -Z. Winding = drum +rotation about +Y; rope hangs from x = -32 mm.")


def build() -> Asset:
    parts = {}
    parts.update(build_frame())
    parts.update(build_drum())
    parts.update(build_input())
    parts.update(build_pawl())
    return Asset(parts=parts, units="mm", joints=joints(), tests=[], gravity_m_s2=[0.0, 0.0, -9.81],
                 description=description(), dependencies=[])


if __name__ == "__main__":
    asset = build()
    for name, part in sorted(asset.parts.items()):
        bb = part.shape.bounding_box()
        print(f"{name:16s} body={part.body:6s} solids={len(part.shape.solids())} volume_mm3={part.shape.volume:12.1f} "
              f"bbox=({bb.min.X:.1f},{bb.min.Y:.1f},{bb.min.Z:.1f})-({bb.max.X:.1f},{bb.max.Y:.1f},{bb.max.Z:.1f})")
