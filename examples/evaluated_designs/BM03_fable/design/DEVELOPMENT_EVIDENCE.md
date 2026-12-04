# Development evidence (author turn t002, revision r01)

All items below are construction diagnostics produced with the Slim author
tools on the HPC case workspace. None of them is a certificate; the BM03
family template filled by the Harness reviewer owns the formal tests.
Attempt directories are under `<workspace>/.runtime_runs/author_tools/`.

## Build / check / preview

| Attempt | Result |
|---|---|
| `build-180ptr1g` | first build, 12 parts / 5 bodies, `BUILT` |
| `check-ilmd72a1` | `CHECKED`; initial source-geometry audit passed, 0 intersecting body pairs |
| `preview-esq3_567` | four original-shape views (`preview.png`), mechanism recognizable |
| `build-39g6hlvu` | rebuild adding the diagnostic scene test (30 rpm protocol) |
| `build-x7md6gcc` | rebuild with the 45 rpm / 1.6 s protocol (geometry unchanged) |
| final `build` | adds this file to `authoring_sources`; geometry source unchanged |

## Cost probes (diagnostic only, no acceptance value)

| Attempt | Result |
|---|---|
| `probe-w1vehlxm` | `BOUNDED_SUBPROCESS_START_FAILED`: the tool's default Chrono interpreter does not exist on this host. Re-run with `--chrono-python /user/cad-physics-e06/bin/chrono-python`. Not a design failure; preserved. |
| `probe-1308ljzx` | 0.1 s prefix in 2.95 s wall (native step 1.69 s / 100 steps); extrapolated 212 s for the 7.2 s 30 rpm trial. Decision: use the realistic 45 rpm low-speed setting with a 1.6 s protocol period (4.8 s trial) instead of shortening the geometry or the test semantics. |

## Full development simulation `simulate-51324tcq` (test `continuous_wiping_dev`)

Status `DEVELOPMENT_PHYSICS_PASSED`, 4.8 s at 1 ms steps, 106.9 s wall
(native stepping 95.1 s, setup 0.44 s), PSOR 160 iterations, 4802 samples.

| Assertion | Observed | Threshold | Result |
|---|---|---|---|
| `complete_sweeps` — cycles(wiper angle, 70°, 3°) | 3 | ≥ 3 | pass |
| `input_progress` — input travel | 21.75 rad | ≥ 18.70 rad | pass |
| `finite_input_effort` — max drive torque | 0.066 N·m | ≤ 0.3 N·m | pass |
| `*_engaged` — four pivots active | 1 throughout | ≥ 1 | pass |

Trace observations (decoded from the recorded signals, not from expectations):

- Wiper rocker turning points (t, angle from start): 0.666 s / 75.57°,
  1.401 s / 0.00°, 2.067 s / 75.57°, 2.80 s / 0.00°, 3.466 s / 75.57°,
  4.201 s / 0.00°. The recorded sweep equals the geometric 75.57°.
- Wiper angle at each completed input turn (t = 1.402, 2.801, 4.201 s):
  −0.001°, −0.001°, −0.001° from the reference — no accumulated drift.
- `contact.count` = 0 and `contact.max_penetration_m` = 0 for the whole run:
  no link touches another body; all motion is carried by the four pivots.
- Input speed ripples between 0 and 6.71 rad/s around the 4.71 rad/s target
  (bounded-torque speed controller against the arm's gravity/inertia load);
  the mean over the run including startup is 4.53 rad/s. All BM03 checks are
  phase-based (input turns), so this ripple does not affect them.

## Saved-motion geometry audit `dev-motion-audit.json`

Run with the `audit` command on the simulate request/trace: passed, 49 of 4802
solver samples checked at uniform 10 Hz plus endpoints, 0 intersecting body
pairs, exact original STEP BRep clearance policy. No claim between samples.

## Exported file inspection (build123d `import_step`)

| File | Content | Valid |
|---|---|---|
| `assembly.step` | compound `four_bar_wiper`, 12 named solids, bbox x −110…230, y −50…230, z −46…38 mm | yes |
| `body-001.step` | `base_frame`: `cowl_bracket`, `drive_motor_housing` | yes |
| `body-002.step` | `coupler_link` | yes |
| `body-003.step` | `drive_crank`: `crank_arm`, `crank_pin`, `input_shaft` | yes |
| `body-004.step` | `windshield_glass` | yes |
| `body-005.step` | `wiper_rocker`: `coupler_pin`, `wiper_blade_holder`, `wiper_blade_rubber`, `wiper_pivot_shaft`, `wiper_rocker_arm` | yes |

Total source volume 483.7 cm³, of which glass 224.4 cm³ and bracket 184.3 cm³.

## Known limits carried into formal validation

- The template `continuous_wiping` trial with the parameters in
  `template_adjustment.json` should cost about 110–130 s of the 300 s limit
  on this host (22 ms per 1 ms step measured). If the reviewer chooses more
  repeats or a longer period, the cost scales linearly.
- Blade-to-glass contact is intentionally absent (2 mm clearance); the wiper
  runs unloaded except gravity and inertia. See OPERATING.md.
