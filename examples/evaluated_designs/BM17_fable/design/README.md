# BM17 dry piston-pump mechanism (single-cylinder crank-slider)

A complete, recognizable dry piston-pump drive: a flywheel-fitted crankshaft in two
pillow-block bearings turns a connecting rod that reciprocates a trunk piston inside
a cylinder block closed by a ported head, all on one base plate. The task covers only
the reciprocating mechanism; there is no fluid, valve or pressure model.

## Files

| File | Content |
| --- | --- |
| `model.py` | Rebuildable build123d source (fixed CAD Python). `build()` returns the Slim `Asset`: parts, rigid bodies, joints, development tests. |
| `body-001.step` .. `body-004.step` | One STEP per rigid body (connecting_rod, crankshaft, frame, piston), assembled world coordinates, millimetres. Together they are the complete STEP assembly. |
| `scene.json` | Slim scene (`slim_scene_v1`, units mm): bodies, four joints with connection regions and shaft/bore support evidence, gravity, development tests. |
| `parts.json` | Source-bound part inventory: named parts -> rigid body -> STEP solid members. |
| `template_adjustment.json` | Constructor's BM17 template parameter decisions with their basis. |
| `construction_plan.json` | Core functions, abstractions, development results, plan history, unimplemented items. |

Rebuild: `python -m simulation_ready_cad_workflow.validation_pipeline.slim_harness build model.py --output <dir>`
(fixed CAD Python, workspace on `PYTHONPATH`).

## Layout and coordinates

* World Y is up, gravity `[0, -9.81, 0]` m/s^2. The base plate underside is `y = 0`.
* Piston axis and crank axis are both at `y = 90 mm`, `z = 0`; the piston axis runs along +X
  (toward the cylinder head at `x = 126..136`), the crank axis is parallel to +Z at `x = 0`.
* Delivered pose: crank angle 0 (crank pin on +X), piston at the head-side dead centre
  (wrist pin `x = 100`, crown face `x = 124`).

## Kinematics and main dimensions (mm unless noted)

| Item | Value | Basis |
| --- | --- | --- |
| Crank radius `CRANK_R` | 20 | chosen -> stroke 40 |
| Rod centre distance `ROD_L` | 80 | L/R = 4, keeps rod obliquity <= 14.5 deg |
| Nominal stroke | 40.0 | 2 x crank radius; measured 40.00 in both development runs |
| Piston | dia 30 x 36 long, aluminium (2700 kg/m^3) | trunk piston, 8 mm crown, 3 mm skirt, two 2 mm ring grooves |
| Cylinder bore | dia 30.6, length 82 (x 44..126) | 0.3 mm radial dry running clearance |
| Wrist pin / small-end bore | dia 8 / 8.6, 8 wide | 0.3 mm radial clearance, bosses hold the rod axially (0.5 mm each side) |
| Crank pin / big-end bore | dia 10 / 10.6, 8 wide | 0.3 mm radial clearance, webs hold the rod axially (0.5 mm each side) |
| Main journal / pedestal bore | dia 12 / 12.6, 12 wide, at z = +/-24 | 0.3 mm radial clearance; thrust collar and hub limit axial float to 1 mm |
| Flywheel | rim dia 150 x 16, web 8 thick, steel | I_zz(crankshaft) = 5.0e-3 kg m^2 (from the STEP); smooths the pulsating load and stabilises the template's explicit speed controller (gain*dt/I = 0.8 at 1 ms, gain 4) |
| Masses (from STEP, program-derived) | frame 4.20 kg, crankshaft 1.69 kg, connecting rod 0.034 kg, piston 0.040 kg | densities: cast iron 7200, steel 7800, aluminium 2700 kg/m^3 |

Clearance was verified by the author over a full crank revolution (24 poses, exact BRep
intersections): the minimum body-to-body distance is the designed 0.3 mm at each bearing/bore,
2.05 mm between rod and cylinder mouth, and no pair ever overlaps.

## Connections (scene.json joints)

| Joint | Type | body_a -> body_b | Axis / anchor | Region basis |
| --- | --- | --- | --- | --- |
| `crank_bearing` | revolute | crankshaft -> frame | +Z through (0, 90, -24) | short capsule over the left pedestal journal (z -30..-18, r 7). Support evidence: shaft r6 / bore r6.3, checked by the Harness. Right pedestal is the second radial support. |
| `crank_pin` | revolute | connecting_rod -> crankshaft | +Z through (20, 90, 0) | capsule over the 8 mm big end; shaft r5 / bore r5.3 checked |
| `wrist_pin` | revolute | piston -> connecting_rod | +Z through (100, 90, 0) | capsule over the 8 mm small end; shaft r4 / bore r4.3 checked |
| `piston_guide` | prismatic | piston -> frame | +X through (100, 90, 0) | finite rail: bore length x 44..126 (frame) vs skirt length x 88..124 (piston), r 16; passive damping 2 N s/m (ring drag, not the task load) |

Joint coordinates are `body_a` relative to `body_b`: `crank_bearing.coordinate` is the crank
angle in rad (positive = counter-clockwise seen from +Z), `piston_guide.coordinate` is the
piston travel in m along +X from the delivered pose.

## Operating instructions

1. **Control:** the only input is the crankshaft. Turn it about +Z at the `crank_bearing`
   joint (hand knob on the flywheel web at radius 50 mm, or a motor on the right-hand
   journal end). Normal speed 60 rpm = `2*pi` rad/s; torque limit 2 N m unloaded,
   4 N m against the 30 N piston load.
2. **Sequence:** from the delivered dead centre, positive rotation first draws the piston
   toward the crank (suction stroke, -X, 40 mm), then pushes it toward the head
   (delivery stroke, +X). One revolution = one full reciprocation; the piston returns to
   `x_pin = 100 mm` at every 2*pi of crank angle.
3. **Load (BM17-F04):** apply the specified resistance to the piston body along -X
   (toward the crank). Proposed 30 N constant force = ~42 kPa discharge pressure on the
   7.07 cm^2 piston face; it resists the delivery stroke and assists the return.
4. **Observable states:** `piston.position.x_m` (stroke, cycles, return), joint `.active`
   flags (retention), `crank_bearing.coordinate` (revolutions), `input.crank_bearing.effort`
   (drive torque), `contact.count` (should stay 0: only the declared connections carry load).

## Development evidence (not certificates)

Both development tests declared in `scene.json` passed the Slim native physics
(`DEVELOPMENT_PHYSICS_PASSED`), 4 s simulated each, 1 ms step, ~90 s wall:

| Test | Piston span | Cycles after 1 s | Mean crank speed | Drive torque | Contacts | Joints |
| --- | --- | --- | --- | --- | --- | --- |
| `unloaded_cycles` | 0.04000 m | 3 | 6.282 rad/s | peak 2.0 N m at start, rms 0.014 | 0 | all active |
| `loaded_cycles` (-30 N on piston) | 0.04000 m | 3 | 6.276 rad/s | peak 4.0 N m at start, steady -0.61..+0.61 | 0 | all active |

The saved-motion original-geometry audit of the loaded trace (41 poses at 10 Hz) found no
interpenetration. Evidence paths are listed in `construction_plan.json`.

## Assumptions and unimplemented features

* Dry mechanism only: no fluid, valves or pressure dynamics. Head port bosses are cosmetic
  blind passages.
* Bearings and piston rings are ideal (no friction); the 2 N s/m guide damping is a small
  stand-in for ring drag. Piston/bore contact is never exercised because the ideal
  prismatic joint keeps the piston coaxial; the 0.3 mm clearance geometry is real.
* Frame parts are one fixed body representing a bench-mounted base with bolted pedestals,
  block and head; bolts, keys, rings and seals are not modelled as separate solids.
* The BM17 functional tests are owned by the Harness template and bound by its reviewer;
  the numbers in `template_adjustment.json` are the constructor's proposed targets.
