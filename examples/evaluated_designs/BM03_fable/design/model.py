"""Four-bar crank-rocker windshield wiper for the Slim named-part interface.

CAD coordinates are millimetres in the assembled world pose. The linkage plane
is XY, every pivot axis is +Z and gravity is -Y, i.e. the windshield is viewed
from the front with the wiper arm standing upright. Run the Slim ``build``
command on this file to produce body STEP files, ``scene.json`` and
``parts.json``. Running the file directly prints the kinematic report used to
choose the link lengths (sweep, transmission angle, layer clearances).

Rebuild source: ``cad-python model.py`` (report) or the Slim ``build`` tool.
Twelve named parts, five rigid bodies, four ideal revolute joints.
"""
from math import acos, atan2, cos, degrees, hypot, pi, radians, sin, sqrt
from pathlib import Path

from build123d import Box, Compound, Cylinder, Pos, Rot, export_step
from simulation_ready_cad_workflow.validation_pipeline.slim_harness.asset import Asset, Part

# ---------------------------------------------------------------------------
# Linkage (mm).  A = crank pivot (input shaft), D = wiper pivot, B = crank pin,
# C = coupler pin on the rocker.  Grashof crank-rocker: AB + BC <= AD + DC.
# ---------------------------------------------------------------------------
A = (0.0, 0.0)
D = (100.0, 0.0)
CRANK_R = 30.0      # AB
COUPLER_L = 100.0   # BC
ROCKER_K = 50.0     # DC (drive side of the wiper rocker)
ARM_LENGTH = 170.0  # D to blade centre, collinear with DC
BLADE_LENGTH = 90.0
RADIAL_CLEARANCE = 0.3  # bore radius minus shaft/pin radius, every pivot

SHAFT_R = 5.0   # input shaft and wiper pivot shaft
PIN_R = 4.0     # crank pin and coupler pin
BORE_R = SHAFT_R + RADIAL_CLEARANCE
HOLE_R = PIN_R + RADIAL_CLEARANCE

# Z layers (mm).  Each moving link lives in its own layer; pins bridge layers.
PLATE_Z = (-8.0, 0.0)
CRANK_BOSS_Z = (0.0, 12.0)
MOTOR_Z = (-40.0, -8.0)
INPUT_SHAFT_Z = (-46.0, 14.0)
CRANK_Z = (14.0, 20.0)
CRANK_PIN_Z = (20.0, 29.0)
CRANK_PIN_HEAD_Z = (29.0, 31.0)
COUPLER_Z = (22.0, 28.0)
COUPLER_PIN_HEAD_Z = (19.0, 21.0)
COUPLER_PIN_Z = (21.0, 32.0)
TOWER_Z = (0.0, 30.0)
ROCKER_Z = (32.0, 38.0)
PIVOT_SHAFT_Z = (-9.0, 38.0)
PIVOT_HEAD_Z = (-12.5, -9.0)
HOLDER_Z = (28.0, 32.0)
RUBBER_Z = (24.0, 28.0)
GLASS_Z = (18.0, 22.0)  # 2 mm running clearance under the rubber blade

DENSITY_STEEL = 7800.0     # input shaft and crank (steel motor output train)
DENSITY_ALUMINIUM = 2700.0  # bracket, coupler and wiper rocker assembly
DENSITY_GLASS = 2500.0


def box(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(x1 - x0, y1 - y0, z1 - z0)


def cz(x, y, radius, z0, z1):
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(radius, z1 - z0)


def bar(p0, p1, width, z0, z1):
    """Rectangular bar in the XY plane from p0 to p1."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    return (Pos((p0[0] + p1[0]) / 2, (p0[1] + p1[1]) / 2, (z0 + z1) / 2)
            * Rot(0, 0, degrees(atan2(dy, dx))) * Box(hypot(dx, dy), width, z1 - z0))


def along(p, direction, distance):
    return (p[0] + direction[0] * distance, p[1] + direction[1] * distance)


# ---------------------------------------------------------------------------
# Kinematics used for the assembled pose and the design report.
# ---------------------------------------------------------------------------
def solve_pose(crank_deg):
    """Return B, C, rocker angle (deg) and transmission angle (deg) at a crank angle.

    The rocker stays on the +Y side of the ground line AD (the open branch).
    """
    phi = radians(crank_deg)
    b = (A[0] + CRANK_R * cos(phi), A[1] + CRANK_R * sin(phi))
    dx, dy = D[0] - b[0], D[1] - b[1]
    bd = hypot(dx, dy)
    # Triangle B-C-D: BC = COUPLER_L, DC = ROCKER_K.
    cos_at_b = (COUPLER_L ** 2 + bd ** 2 - ROCKER_K ** 2) / (2 * COUPLER_L * bd)
    if not -1.0 <= cos_at_b <= 1.0:
        raise ValueError(f"linkage cannot assemble at crank angle {crank_deg}")
    alpha = acos(cos_at_b)
    base = atan2(dy, dx)
    candidates = []
    for sign in (1, -1):
        ang = base + sign * alpha
        c = (b[0] + COUPLER_L * cos(ang), b[1] + COUPLER_L * sin(ang))
        candidates.append(c)
    c = max(candidates, key=lambda p: p[1])  # open branch: C above AD
    rocker = degrees(atan2(c[1] - D[1], c[0] - D[0]))
    ux, uy = (c[0] - b[0]) / COUPLER_L, (c[1] - b[1]) / COUPLER_L
    vx, vy = (c[0] - D[0]) / ROCKER_K, (c[1] - D[1]) / ROCKER_K
    transmission = degrees(acos(max(-1.0, min(1.0, ux * vx + uy * vy))))
    if transmission > 90.0:
        transmission = 180.0 - transmission
    return b, c, rocker, transmission


def extreme_crank_angle():
    """Crank angle where crank and coupler are folded outward (AC = AB + BC).

    The rocker is at one end of its sweep there, which gives the delivered
    scene a well defined reference position at the start of every cycle.
    """
    ac = CRANK_R + COUPLER_L
    ad = D[0] - A[0]
    x = (ac ** 2 - ROCKER_K ** 2 + ad ** 2) / (2 * ad)
    y = sqrt(ac ** 2 - x ** 2)
    return degrees(atan2(y, x))


def kinematic_report(samples=720):
    rows = [solve_pose(360.0 * i / samples) for i in range(samples)]
    rockers = [r[2] for r in rows]
    trans = [r[3] for r in rows]
    return {
        "grashof_crank_rocker": CRANK_R + COUPLER_L <= (D[0] - A[0]) + ROCKER_K,
        "rocker_min_deg": min(rockers),
        "rocker_max_deg": max(rockers),
        "sweep_deg": max(rockers) - min(rockers),
        "min_transmission_deg": min(trans),
        "start_crank_deg": extreme_crank_angle(),
        "start_rocker_deg": solve_pose(extreme_crank_angle())[2],
    }


CRANK0_DEG = extreme_crank_angle()
B0, C0, ROCKER0_DEG, _ = solve_pose(CRANK0_DEG)
U = ((C0[0] - D[0]) / ROCKER_K, (C0[1] - D[1]) / ROCKER_K)  # along the arm
V = (-U[1], U[0])                                              # across the arm
TIP = along(D, U, ARM_LENGTH)


# ---------------------------------------------------------------------------
# Parts.  Every part is one closed solid.  Parts of one body touch on shared
# faces (pressed shaft / pin shoulders) and are documented in OPERATING.md.
# ---------------------------------------------------------------------------
def shapes():
    s = {}

    # Fixed cowl bracket: plate, crank bearing boss, wiper pivot tower, bores,
    # four mounting holes.  Represents the vehicle-mounted wiper bracket.
    plate = box(-45, 150, -50, 60, *PLATE_Z)
    plate += cz(*A, 12, *CRANK_BOSS_Z)
    plate += cz(*D, 12, *TOWER_Z)
    plate -= cz(*A, BORE_R, PLATE_Z[0] - 1, CRANK_BOSS_Z[1] + 1)
    plate -= cz(*D, BORE_R, PLATE_Z[0] - 1, TOWER_Z[1] + 1)
    for x in (-35, 140):
        for y in (-40, 50):
            plate -= cz(x, y, 3.5, PLATE_Z[0] - 1, PLATE_Z[1] + 1)
    s["cowl_bracket"] = plate

    # Motor / gearbox housing bolted under the bracket; the input shaft passes
    # through its bore.  The motor's electromagnetics are not modelled: the
    # test drives the input shaft with a bounded torque.
    motor = cz(*A, 18, *MOTOR_Z) - cz(*A, BORE_R, MOTOR_Z[0] - 1, MOTOR_Z[1] + 1)
    s["drive_motor_housing"] = motor

    # Windshield glass pane the blade sweeps over (2 mm running clearance).
    s["windshield_glass"] = box(-110, 230, 65, 230, *GLASS_Z)

    # Input shaft: through the motor bore and bracket bore into the crank hub.
    # The lower end carries a flat (D-cut) as the motor coupling feature.
    shaft = cz(*A, SHAFT_R, *INPUT_SHAFT_Z)
    shaft -= box(A[0] + 3.0, A[0] + 6.0, A[1] - 6.0, A[1] + 6.0, INPUT_SHAFT_Z[0] - 1, MOTOR_Z[0] - 0.5)
    s["input_shaft"] = shaft

    # Crank arm: hub, straight arm, pin boss.
    crank = cz(*A, 14, *CRANK_Z) + bar(A, B0, 14, *CRANK_Z) + cz(*B0, 8, *CRANK_Z)
    s["crank_arm"] = crank

    # Crank pin with retaining head above the coupler eye.
    s["crank_pin"] = cz(*B0, PIN_R, *CRANK_PIN_Z) + cz(*B0, 6.5, *CRANK_PIN_HEAD_Z)

    # Coupler: two eyes and a straight web, both eyes bored for pins.
    coupler = cz(*B0, 8, *COUPLER_Z) + cz(*C0, 8, *COUPLER_Z) + bar(B0, C0, 12, *COUPLER_Z)
    coupler -= cz(*B0, HOLE_R, COUPLER_Z[0] - 1, COUPLER_Z[1] + 1)
    coupler -= cz(*C0, HOLE_R, COUPLER_Z[0] - 1, COUPLER_Z[1] + 1)
    s["coupler_link"] = coupler

    # Wiper pivot shaft: through the tower bore into the rocker hub, retained
    # below the plate by a head (axial retention of the whole wiper).
    s["wiper_pivot_shaft"] = cz(*D, SHAFT_R, *PIVOT_SHAFT_Z) + cz(*D, 7.5, *PIVOT_HEAD_Z)

    # Wiper rocker arm: hub at D, drive eye at C, arm to the blade centre.
    rocker = cz(*D, 14, *ROCKER_Z) + bar(D, TIP, 14, *ROCKER_Z) + cz(*C0, 8, *ROCKER_Z)
    s["wiper_rocker_arm"] = rocker

    # Coupler pin fixed in the rocker, head under the coupler eye.
    s["coupler_pin"] = cz(*C0, PIN_R, *COUPLER_PIN_Z) + cz(*C0, 6.5, *COUPLER_PIN_HEAD_Z)

    # Blade holder across the arm tip and the rubber blade under it.
    half = BLADE_LENGTH / 2
    s["wiper_blade_holder"] = bar(along(TIP, V, -half), along(TIP, V, half), 8, *HOLDER_Z)
    s["wiper_blade_rubber"] = bar(along(TIP, V, -half), along(TIP, V, half), 4, *RUBBER_Z)

    for name, shape in s.items():
        shape.label = name
        assert len(shape.solids()) == 1, (name, len(shape.solids()))
        assert shape.is_valid and shape.volume > 0, name
    return s


BODY_OF = {
    "cowl_bracket": "base_frame",
    "drive_motor_housing": "base_frame",
    "windshield_glass": "windshield_glass",
    "input_shaft": "drive_crank",
    "crank_arm": "drive_crank",
    "crank_pin": "drive_crank",
    "coupler_link": "coupler_link",
    "wiper_pivot_shaft": "wiper_rocker",
    "wiper_rocker_arm": "wiper_rocker",
    "coupler_pin": "wiper_rocker",
    "wiper_blade_holder": "wiper_rocker",
    "wiper_blade_rubber": "wiper_rocker",
}
BODY_ROLE = {"base_frame": "fixed", "windshield_glass": "fixed",
             "drive_crank": "dynamic", "coupler_link": "dynamic", "wiper_rocker": "dynamic"}
BODY_DENSITY = {"base_frame": DENSITY_ALUMINIUM, "windshield_glass": DENSITY_GLASS,
                "drive_crank": DENSITY_STEEL, "coupler_link": DENSITY_ALUMINIUM,
                "wiper_rocker": DENSITY_ALUMINIUM}
BODY_COLOR = {"base_frame": [0.30, 0.34, 0.38], "windshield_glass": [0.62, 0.80, 0.90],
              "drive_crank": [0.85, 0.35, 0.12], "coupler_link": [0.83, 0.74, 0.30],
              "wiper_rocker": [0.16, 0.50, 0.72]}


# ---------------------------------------------------------------------------
# Joints.  Regions are short capsules along the real pin/shaft overlap.
# ---------------------------------------------------------------------------
def region(p, z0, z1, radius):
    return {"points": [[p[0], p[1], z0], [p[0], p[1], z1]], "radius": radius}


def revolute(jid, body_a, body_b, p, z0, z1, shaft_body, bore_body, shaft_radius):
    center = [p[0], p[1], (z0 + z1) / 2]
    reg = region(p, z0, z1, shaft_radius + RADIAL_CLEARANCE + 0.3)
    return {
        "id": jid, "type": "revolute", "body_a": body_a, "body_b": body_b,
        "anchor": center, "axis": [0, 0, 1], "region_a": reg, "region_b": reg,
        "support": {
            "shaft": {"body": shaft_body, "center": center, "axis": [0, 0, 1],
                      "radius": shaft_radius, "length": z1 - z0},
            "bore": {"body": bore_body, "center": center, "axis": [0, 0, 1],
                     "radius": shaft_radius + RADIAL_CLEARANCE, "length": z1 - z0},
            "max_clearance": RADIAL_CLEARANCE,
        },
    }


def joint_definitions():
    # body_a is the driven/moving side: the native controller applies +torque
    # to body_a and measures omega_a - omega_b.
    return [
        revolute("crank_bearing", "drive_crank", "base_frame", A, PLATE_Z[0], CRANK_BOSS_Z[1],
                 "drive_crank", "base_frame", SHAFT_R),
        revolute("crank_pin_joint", "drive_crank", "coupler_link", B0, COUPLER_Z[0], COUPLER_Z[1],
                 "drive_crank", "coupler_link", PIN_R),
        revolute("coupler_pin_joint", "wiper_rocker", "coupler_link", C0, COUPLER_Z[0], COUPLER_Z[1],
                 "wiper_rocker", "coupler_link", PIN_R),
        revolute("wiper_pivot_bearing", "wiper_rocker", "base_frame", D, PLATE_Z[0], TOWER_Z[1],
                 "wiper_rocker", "base_frame", SHAFT_R),
    ]


# ---------------------------------------------------------------------------
# Construction diagnostic test.  In benchmark mode the BM03 family template
# owns the functional tests; this scene test only mirrors its continuous_wiping
# trial so the constructor can inspect native physics before delivery.
# ---------------------------------------------------------------------------
INPUT_SPEED_RAD_S = 1.5 * pi  # 45 rpm low-speed wiping, 1.333 s kinematic period
INPUT_TORQUE_NM = 0.3         # finite drive torque bound
INPUT_GAIN = 0.05             # speed-loop gain, N m s/rad
PROTOCOL_PERIOD_S = 1.6       # kinematic period + 20 % startup/ripple margin
REPEATS = 3
SWEEP_THRESHOLD_RAD = radians(70.0)
RETURN_TOLERANCE_RAD = radians(3.0)
MIN_INPUT_TURN_RAD = 2 * pi - 0.05


def diagnostic_tests():
    duration = REPEATS * PROTOCOL_PERIOD_S

    def assertion(aid, purpose, expression):
        return {"id": aid, "criterion_ids": ["task"], "purpose": purpose, "expression": expression}

    assertions = [
        assertion("complete_sweeps",
                  "At least three complete back-and-forth wipe cycles: both legs >= 70 deg "
                  "and each cycle returning within 3 deg of its start.",
                  f"cycles(signal('wiper_rocker.angle.z_rad'), {SWEEP_THRESHOLD_RAD}, {RETURN_TOLERANCE_RAD}) >= {REPEATS}"),
        assertion("input_progress",
                  "The input shaft advances at least three near-full turns under the finite torque (no jamming).",
                  f"span(signal('crank_bearing.coordinate')) >= {REPEATS} * {MIN_INPUT_TURN_RAD}"),
        assertion("finite_input_effort",
                  "Only the input shaft is driven and its torque never exceeds the declared bound.",
                  f"max(abs(signal('input.crank_bearing.effort'))) <= {INPUT_TORQUE_NM} + 1e-9"),
    ]
    for joint in ("crank_bearing", "crank_pin_joint", "coupler_pin_joint", "wiper_pivot_bearing"):
        assertions.append(assertion(joint + "_engaged",
                                    "The finite pivot connection stays engaged for the whole run.",
                                    f"min(signal('{joint}.active')) >= 1"))
    return [{
        "id": "continuous_wiping_dev",
        "purpose": ("Construction diagnostic mirroring the BM03 continuous_wiping trial: bounded-torque "
                    "speed drive on the input shaft for three protocol periods from the delivered park "
                    "pose; count complete wipe cycles, joint engagement and input progress. "
                    "Not a template result and not a certificate."),
        "duration_s": duration,
        "step_s": 0.001,
        "inputs": [{"joint": "crank_bearing", "mode": "speed", "value": INPUT_SPEED_RAD_S,
                    "max_effort": INPUT_TORQUE_NM, "gain": INPUT_GAIN, "start_s": 0, "end_s": duration}],
        "loads": [],
        "assertions": assertions,
    }]


def build():
    s = shapes()
    # Complete assembly STEP beside the per-body files produced by the tool.
    export_step(Compound(label="four_bar_wiper", children=list(s.values())),
                Path(__file__).with_name("assembly.step"))
    parts = {}
    for name, shape in s.items():
        body = BODY_OF[name]
        parts[name] = Part(shape, body=body, role=BODY_ROLE[body],
                           density_kg_m3=BODY_DENSITY[body], color=BODY_COLOR[body])
    return Asset(
        parts=parts,
        joints=joint_definitions(),
        tests=diagnostic_tests(),  # construction diagnostics only; BM03 template owns the functional tests
        gravity_m_s2=[0, -9.81, 0],
        description=("Crank-rocker windshield wiper: 30 mm crank, 100 mm coupler, 50 mm rocker "
                     "on a 100 mm ground link; 170 mm wiper arm with 90 mm blade; "
                     "four ideal revolute pivots with 0.3 mm radial source clearance."),
        dependencies=["OPERATING.md", "assembly.step", "construction_plan.json",
                      "template_adjustment.json", "DEVELOPMENT_EVIDENCE.md"],
    )


if __name__ == "__main__":
    import json
    print(json.dumps(kinematic_report(), indent=2))
    print("B0", B0, "C0", C0, "TIP", TIP)
