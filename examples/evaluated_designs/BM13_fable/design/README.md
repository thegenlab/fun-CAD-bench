# BM13 - One-way ratcheting screwdriver

Rebuildable source: `model.py` (build123d, fixed CAD Python). Build with the Slim
author tools (`build model.py`) to regenerate `scene.json`, `parts.json` and the
STEP bodies `body-001.step` … `body-005.step` (one STEP per rigid body, assembled
world coordinates, millimetres).

## Layout (world frame, mm)

* Tool axis = **X**. Working (tightening) rotation = **+X right-hand**. **Y** is up, gravity -Y.
* Handle body (`handle`, aluminium 2700 kg/m³): fluted grip Ø34 × 98 (X -150…-52), cone, ratchet
  head Ø66 × 36 (X -40…-4) with a rectangular guide slot on top of the internal cavity.
* Bit shaft body (`bit_shaft`, steel): 24-tooth saw-tooth ratchet wheel Ø30 (R_tip 15,
  R_root 14.2, 3° crest land) on a Ø10 shank (X -46…40), 1/4" hex bit (6.35 AF, X 30…79)
  and an M6 screw head/shank already seated in the workpiece.
* Pawl (`pawl`, steel, 15 g): 16 × 12 × 10 mm plunger sliding in the head slot along **+Y**
  (prismatic joint `pawl_slide`, 60 N s/m grease damping). Its nose carries a 45° faceted drive
  ridge (bears on the radial tooth flank), a 3° tilted underside and a 30° back chamfer.
* Pawl spring (`pawl_spring`): coil reference part; force from equivalent `linear_spring`
  (k = 100 N/m, 6.0 mm assembled compression → 0.6 N seating force).
* Workbench (`workbench`, fixed): base plate, handle support bearing at X -134, tapped
  workpiece block (X 80.2…110.2) holding the screw.

Joints: `hand_grip` (handle ↔ workbench, revolute about X), `screw_thread` (bit_shaft ↔
workbench, revolute about X, with `friction_clutch` 0.25 N m holding torque),
`pawl_slide` (pawl ↔ handle, prismatic +Y), `spring_seat` (pawl_spring ↔ handle, fixed).

## Controls and operation

1. The only control is the **handle**: torque about +X applied at joint `hand_grip`.
   Positive torque / rotation = working direction (drives the screw in).
2. Forward stroke (+X): the pawl ridge pushes the tooth flank, wheel + shank + bit + screw
   turn with the handle (bit angle follows handle angle 1:1).
3. Return stroke (-X): the flank moves away from the nose; the nose rear edge rides up the
   next tooth ramp (0.8 mm lift over 12°), crosses the 0.8 mm crest land and drops into the
   next pocket (one click per 15° = 0.262 rad of relative rotation). The screw-thread friction
   (0.25 N m) holds the bit; measured back-slide 0.0000 rad.
4. Repeat. Each 0.35 s stroke at 6 rad/s command (torque-limited to 1.2 N m → ≈3 rad/s under
   load) advances the bit ≈1.0 rad. Opposing load: constant -X torque on `bit_shaft`
   (0.08 N m in the loaded test).

## Observable states and units

* `handle.angle.x_rad` / `bit_shaft.angle.x_rad` – rotation about X, rad (the template's
  `handle.angle_rad`, `bit.angle_rad`).
* `pawl_slide.coordinate` – pawl lift, m (0 = seated, ≈0.8 mm at the crest).
* `equivalent.screw_thread_friction.normal_force_n` – clutch preload (617 N).
* `input.hand_grip.effort` – handle torque, N m (limit 1.2).

## Assumptions / not implemented

* Screw does not translate (thread = revolute + Coulomb clutch); no axial feed.
* No forward/reverse selector; single-direction ratchet.
* Spring stiffness is a declared design value (100 N/m), not derived from the drawn coil.
* Hand modelled as fixed bearing + torque actuator; no wrist compliance.

Development diagnostics (`dev_ratchet_free`, `dev_ratchet_loaded` in `scene.json`) are not
certification; the formal BM13 template with the parameters in `template_adjustment.json`
owns the functional tests. See `construction_plan.json` for evidence paths and abstractions.
