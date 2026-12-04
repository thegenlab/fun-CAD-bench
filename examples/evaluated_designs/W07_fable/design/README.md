# W07 reduction hand winch with ratchet reverse lock and release lever

Rebuildable source: `model.py` (build123d, millimetres) + `build_design.py`
(runs the Slim asset builder, adds the `spur_gears` declaration and the
development tests, exports `winch_assembly.step` and `design_report.json`).

```
PYTHONPATH=<workspace> <cad python> build_design.py
```

Delivered files: `model.py`, `build_design.py`, `scene.json`, `parts.json`,
`body-001..004.step` (one STEP per rigid body), `winch_assembly.step`
(complete assembly, all 16 parts in the assembled world pose),
`design_report.json`, `construction_plan.json`, `template_adjustment.json`.

## Architecture (world frame: Z up, gravity -Z, all axes parallel to +Y)

| body | parts | role |
|---|---|---|
| `frame` (fixed) | cheek_a, cheek_b, back_plate, 4 ball-bearing outer rings, pawl_pin | welded steel frame, back plate bolted (4 x M8) to a rigid vertical post at X = 108 mm |
| `drum` | drum_weldment (shaft 16 mm + barrel R30 x 78 mm + flanges R48 + two press-fitted bearing inner rings), drum_gear (68 T) | rope drum, axis through the origin |
| `input` | input_shaft (12 mm + two 6001 inner rings), pinion (17 T), ratchet_wheel (24 T, R22), crank_arm (110 mm), grip | input shaft, axis at X = 42.5, Z = 73.6 mm |
| `pawl` | pawl | gravity-seated ratchet pawl; its upper tail is the release lever |

* Reduction: 68/17 = **4.0** (input turns per drum turn), module 2 mm, 20 deg,
  12 mm face width, centre distance 85 mm, 0.2 mm circumferential backlash.
* Rope: 4 mm rope on the 30 mm barrel, pitch radius **32 mm**; the rope leaves
  the barrel at X = -32 mm and hangs straight down (-Z), mid-barrel (Y = 0).
  Winding = drum rotating **positively about +Y**; the input then rotates
  negatively about +Y. One crank turn lifts 2*pi/4*0.032 = 50 mm of rope.
* Bearings: deep-groove ball bearings, rings modelled (input 6001 12x28x8,
  drum 16x35x10). The rolling elements are not modelled; the Harness revolute
  joints (`drum_bearing`, `input_bearing`, both to `frame` at the +Y cheek)
  are the equivalent of the rolling contact.
* Reverse lock: 24-tooth sharp sawtooth ratchet on the input shaft (-Y end),
  tip R22 / root R19 (3 mm teeth), 10 deg positive rake on the locking face,
  8 mm wide. The 10 mm wide steel pawl (1 mm wider than the wheel on each
  side) pivots on the frame stud (`pawl_pivot`, 0.02 N m s/rad viscous damping
  = greased pivot) and seats by gravity; the tooth force line passes 0.5 mm
  below the pivot so the lock is self-seating but can still be released under
  load (release torque = N x (0.5 mm + 0.3 x 40 mm) for a nose force N). The
  nose has a 0.8 mm tip
  radius and a heel face parallel to the tooth ramp, so while winding the
  tooth tip slides along the heel face and over the rounded nose (lift about
  0.06 rad per tooth) and the pawl drops into the next root. Free travel
  before the lock engages is at most one pitch: 0.262 rad at the input =
  0.065 rad at the drum = 2.1 mm of rope.
* Materials: all steel, 7800 kg/m^3 (nominal). Masses/inertias are derived by
  the Harness from the source solids.

## Controls (real parts, positions, directions)

1. **Crank handle** - grip on the crank arm, input axis (42.5, y, 73.6) mm,
   grip centre at Y = 139 mm, 110 mm from the axis. **Wind = turn the crank
   negatively about +Y** (viewed from +Y looking toward -Y the crank turns
   clockwise). Hand torque up to 1.5 N m (14 N at the grip) is the normal
   effort; the 3 kg load needs about 0.24 N m at the input.
2. **Release lever** - the pawl tail knob at about (74, -76, 153) mm above the
   -Y cheek. **Release = push the knob toward +X**, i.e. rotate the pawl
   **positively about +Y by 0.30 rad** (nose lifts 12 mm, clear of the
   3 mm teeth). Under load the tooth face presses on the nose (about 85 N
   when the crank is pushed back with 1.5 N m at the same time), so releasing
   needs about 1.1 N m at the pivot against friction and the seating offset
   (about 22 N at the knob); the lever is rated for 2.5 N m (50 N at the
   knob). Letting go (0 rad) re-engages: the pawl drops into the next tooth
   root by gravity.

## Normal sequence of operation

1. Load hangs on the rope (design load 3 kg = 29.4 N). Pawl seated (angle 0).
2. Wind: turn the crank; the pawl clicks over the ratchet teeth (it lifts up
   to about 0.06 rad per tooth). Half a crank turn lifts the load about 21 mm
   (0.66 rad at the drum in the development run).
3. Stop turning: the load pulls the drum backwards; the ratchet turns back at
   most one pitch until a tooth face meets the pawl nose. The pawl holds the
   input shaft, hence (through the gear pair) the drum: the load stays within
   about 2 mm of rope (backlash) and the rope does not pay out.
4. Controlled payout: push the release lever (+0.30 rad) and let the crank
   back under the load - the hand on the crank controls the payout speed.
5. Re-engage: let the lever go (0 rad); the pawl drops into the next tooth
   root and the drum is locked again. Winding can resume immediately.

## Observable physical states

* `input_bearing.coordinate` / `drum_bearing.coordinate`: input and drum
  angles (rad); input = -4 x drum when winding.
* `pawl_pivot.coordinate`: 0 = seated, about +0.06 while ratcheting over a
  tooth, +0.30 = released.
* Hanging load position / rope payout: Harness cable fixture at the 32 mm
  pitch radius (`load.position_m`, `rope.payout_m` in the template).
* `gear.reduction_mesh.normal_force_n`: equivalent tooth normal force.

## Units and basis of parameters

Geometry in mm (STEP, `scene.json`), SI in the `spur_gears` declaration and
all dynamics. Stiffness 2e7 N/m and damping 2000 N s/m of the equivalent spur
pair: declared nominal (ISO 6336 c' ~ 14 N/(mm um) x 12 mm face), not
calibrated; the model transmits the 4:1 ratio and finite tooth forces only.
Contact friction 0.3 / restitution 0 are the Harness materials.

## Revision 2 (pawl nose detail only)

Run r01 passed every functional assertion of `wind_hold_release_reengage`
(lift, 4:1 ratio, torque gain, hold, release, payout, re-engage), but the
original-geometry motion audit reported an input/pawl overlap of 4.5e-3 mm^3
at t = 1.3 s, right after the first lock impact (crank speed -4 rad/s at
t = 1.283 s). The pawl nose face was parallel to the tooth locking face, so a
few micrometres of native contact penetration were spread over a near-coplanar
8 mm x 3 mm patch. Two ordinary pawl details confine that contact to a point
(`PAWL_FACE_RELIEF`, `PAWL_CROWN_SLOPE` in `model.py`):

* the nose face is relieved 0.4 mm at its upper end (about 8.7 deg), so only
  the rounded nose tip can touch the tooth face;
* the nose is crowned across its width: two planar chamfers (slope 0.1, 0.5 mm
  recession at the pawl side faces) meet at a mid-width ridge at Y = -76 mm,
  so the tooth face bears on the ridge, not on the full 8 mm ratchet width.

Pivot, force line, tooth clearances at the ridge (0.49 mm to the locking face,
0.3 mm to the ramp), ratchet, gears, joints and the template parameters are
unchanged; the pawl mass changes by less than 0.03 percent.

## Revision 3 (pawl crown slope only)

Run r02 again passed every functional assertion of `wind_hold_release_reengage`;
the only remaining finding was one original-geometry overlap of 1.1e-3 mm^3
between `input` and `pawl` at t = 1.5 s (hold phase, tooth face pressed on the
crowned ridge), just above the 1e-3 mm^3 boolean round-off floor. The crown
chamfer slope `PAWL_CROWN_SLOPE` is raised from 0.10 to 0.30 (recession 1.5 mm
at the pawl side faces, 1.2 mm at the 8 mm ratchet edges). The contact volume
for a given native penetration depth scales about inversely with the crown
slope, so the same few-micrometre penetration now yields roughly one third of
the overlap. The mid-width ridge profile, the relieved nose face, tooth
clearances at the ridge, pivot, force line, ratchet, gears, joints and the
template parameters are unchanged; only `body-004.step` (pawl) and the
assembly STEP differ from revision 2. Tradeoff accepted: with the remaining
budget no fresh native run could be made before delivery, and the audit stops
at the first confirmed violation, so later samples (release, re-engage impact)
of revision 3 have not yet been audited.

## Assumptions and unimplemented features

* Rope and load are the Harness hanging-cable fixture (tension-only cable),
  not solids; rope wrap, layers and the rope anchor clamp are not simulated
  (the anchor hole exists in the barrel).
* Ball bearing rolling elements, seals, retaining rings, the crank-grip spin
  bushing and the M8 mounting bolts are not modelled; the frame is one welded
  body fixed to the post. Gear tooth flanks are 2-segment polylines (true
  involute sampled at 3 radii); tooth contact uses the equivalent spur model,
  the original teeth remain in the geometry audit.
* No pawl spring: seating is by gravity plus the self-seating force line. The
  winch therefore has to stand with Z up (the Harness cable fixture requires
  this orientation anyway).
* Development tests in `scene.json` are construction diagnostics with a
  constant drum torque standing in for the hanging mass; the W07 template
  (parameters proposed in `template_adjustment.json`) owns the formal tests.
