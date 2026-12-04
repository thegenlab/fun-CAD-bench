# Four-bar windshield wiper — operating instructions and design notes

## What it is

A crank-rocker four-bar linkage driving a single wiper arm. A motor turns the
input shaft continuously; the crank converts that rotation into the oscillation
of the wiper rocker through a coupler. The rocker carries the wiper arm and
blade, which sweeps over a windshield pane with 2 mm running clearance.

Units: CAD source and `scene.json` are millimetres; simulation signals are SI
(rad, m, N·m, s). The linkage plane is XY, all pivot axes are +Z, gravity is
−Y (windshield viewed from the front; the arm stands upright).

## Bodies and named parts (`parts.json`)

| Body (rigid) | Role | Density kg/m³ | Parts |
|---|---|---|---|
| `base_frame` | fixed | 2700 | `cowl_bracket`, `drive_motor_housing` |
| `windshield_glass` | fixed | 2500 | `windshield_glass` |
| `drive_crank` | dynamic | 7800 | `input_shaft`, `crank_arm`, `crank_pin` |
| `coupler_link` | dynamic | 2700 | `coupler_link` |
| `wiper_rocker` | dynamic | 2700 | `wiper_pivot_shaft`, `wiper_rocker_arm`, `coupler_pin`, `wiper_blade_holder`, `wiper_blade_rubber` |

Parts of one body share faces (shaft pressed into the crank hub, pin shoulders
seated on link faces, blade holder under the arm tip). They are grouped as one
rigid body because in the real part they are pressed/riveted; the STEP keeps
them as separate solids so the inventory stays honest. The Slim tool requires
one density per body, so the rubber blade and the steel pivot shaft use the
aluminium density of the rocker assembly (mass error < 15 g, no strength claim).

The fixed `base_frame` stands for the vehicle-mounted wiper bracket and the
motor housing; the fixed `windshield_glass` stands for the vehicle glass. Both
are declared external mountings; no hidden fixation of any moving link exists.

## Linkage dimensions (mm, from `model.py`)

| Link | Symbol | Length |
|---|---|---|
| ground: crank pivot A (0,0) to wiper pivot D (100,0) | AD | 100 |
| crank | AB | 30 |
| coupler | BC | 100 |
| rocker drive arm | DC | 50 |
| wiper arm, D to blade centre, collinear with DC | — | 170 |
| blade | — | 90 |

Grashof crank-rocker: AB + BC = 130 ≤ AD + DC = 150. Computed by
`kinematic_report()` in `model.py`: rocker angle 63.90° … 139.46°, geometric
sweep **75.57°**, minimum transmission angle **40.5°** (no jamming position;
the crank can always drive the rocker). Every pivot has 0.3 mm radial source
clearance: Ø10 shafts in Ø10.6 bores, Ø8 pins in Ø8.6 eyes.

Layers along Z (mm): bracket plate −8…0, crank boss 0…12, crank 14…20,
coupler 22…28, wiper pivot tower 0…30, rocker/arm 32…38, blade holder 28…32,
rubber 24…28, glass 18…22. Pins bridge layers with retaining heads (crank pin
head above the coupler, coupler pin head below it, wiper pivot head below the
plate) so every link is axially retained by real material, not only by the
ideal joint.

## Controls

- **Input shaft** (`input_shaft`, part of body `drive_crank`): the Ø10 shaft
  on the crank axis at A = (0,0), running from the motor housing under the
  bracket (D-cut coupling end at z = −46 mm) up into the crank hub.
- **Direction**: continuous rotation about +Z. Positive (counter-clockwise when
  viewed from +Z, i.e. from in front of the windshield) is the normal
  direction; the crank-rocker works in either direction.
- **Nominal operation**: 45 rpm = 1.5π rad/s (one wipe cycle per 1.333 s, a
  realistic low-speed wiper setting), bounded drive torque 0.3 N·m, speed-loop
  gain 0.05 N·m·s/rad.
- Nothing else is actuated. The wiper arm, blade and coupler are passive.

## Normal sequence of operation

1. Start from the delivered assembled pose: crank angle 20.21°, rocker at its
   right-hand limit (63.90°). This is the reference (park) position.
2. Drive the input shaft continuously at the nominal speed with the finite
   torque. The wiper arm swings to the left limit (139.46°) after half a turn
   and returns to the reference position after one full turn of the input.
3. Keep driving: each full input turn produces one complete wipe cycle and the
   arm returns to the same reference angle (kinematic closure, no drift).
4. Stop the drive to park; the arm stops wherever the crank stops.

## Observable physical states

- `drive_crank` angle about +Z relative to `base_frame` (input angle).
- `wiper_rocker` angle about +Z relative to `base_frame` (wiper angle).
  Expected: oscillation of 75.57° geometric amplitude about the start value.
- Joint engagement / pin separation at the four pivots
  (`crank_bearing`, `crank_pin_joint`, `coupler_pin_joint`,
  `wiper_pivot_bearing`).
- Drive torque and speed on the input shaft.

## Parameter basis and limits

| Quantity | Value | Basis |
|---|---|---|
| input speed | 1.5π rad/s | realistic low-speed wiper setting, 45 rpm |
| drive torque bound | 0.3 N·m | ≈10× the estimated peak crank load (rocker inertia ≈8e-4 kg·m² plus ≈0.03 N·m gravity torque of the upright arm reflected through the linkage) |
| speed gain | 0.05 N·m·s/rad | reflected inertia ≈4e-4 kg·m² → ≈8 ms speed-loop time constant; startup torque 0.236 N·m stays inside the bound |
| protocol period | 1.6 s per turn | 1.333 s kinematic period + 20 % margin for controller startup and gravity-induced speed ripple; 3 repeats = 4.8 s trial |
| sweep threshold | 70° (1.2217 rad) | geometric sweep 75.57° minus margin for discrete sampling of the extrema |
| return tolerance | 3° | observation tolerance; the kinematic closure is exact |
| joint separation bound | 0.5 mm | diagnostic; less than the 0.3 mm radial clearance plus pin retention geometry |
| densities | 7800 / 2700 / 2500 | nominal steel / aluminium / glass, no strength claim |

## Modeling representation, assumptions and unimplemented features

- All four pivots are ideal rigid revolute joints from the Slim `joints`
  interface, each with a `support` declaration binding the joint to the real
  shaft/bore material. Bearing friction, pin clearance dynamics, elastic
  deformation and wear are not simulated. Joint regions are short capsules on
  the actual shaft/pin overlap; if a region separates the joint releases.
- Contacts between all original solids remain active (Harness friction 0.3).
  The design keeps ≥1 mm axial and ≥0.3 mm radial clearance between different
  bodies so no contact is expected during the cycle.
- The rubber blade hovers 2 mm above the glass: blade-to-glass pressure,
  rubber friction drag and wet/dry behaviour are **not implemented**. The
  wiper therefore runs unloaded except for gravity and inertia; the drive
  torque bound is sized for that condition.
- The motor is represented by its housing and the bounded torque/speed drive
  on the input shaft; electromagnetics, gearbox and park switch are not
  modelled.
- A single arm is built; a second (passenger) arm and its connecting link
  are not included.
- No equivalent-elasticity, spur-gear or flexible-joint models are used.

## Rebuild and exported files

- `model.py` — build123d source; `build()` returns the Slim `Asset`.
  `cad-python model.py` prints the kinematic report.
- `assembly.step` — complete 12-part assembly compound in the assembled pose.
- `body-00N.step` — one STEP per rigid body, `scene.json`, `parts.json` —
  produced by the Slim `build` tool.
- `construction_plan.json` — mandatory functions, test plan and abstractions.
- `template_adjustment.json` — the constructor's BM03 parameter decisions for
  the Harness reviewer to implement.
- `DEVELOPMENT_EVIDENCE.md` — draft build/check/probe/simulate/audit results
  and exported-file inspection from this author turn (diagnostics only).
- `scene.tests` contains one construction diagnostic (`continuous_wiping_dev`)
  mirroring the template trial; it is not the formal test.
