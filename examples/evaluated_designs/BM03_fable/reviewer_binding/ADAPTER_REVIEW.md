# Independent BM03 binding review

The binding is ready for the fixed Harness trial. This is an interface review, not a functional PASS or certificate.

All nine constructor parameter decisions are implemented exactly; parameter_sources.json records each resolved value and its basis. The supplied prepared.json is loaded directly with build_native. All five bodies and four source joints remain present. The original before_step and commit_inputs are untouched; the public cycle observer retains and calls the original after_step before reading observations.

Input is finite motor torque on drive_crank about +Z relative to base_frame, with the reaction applied to the housing. No output body is actuated. Body quaternion angles measure real relative rotation, continuously unwrapped in radians from the delivered assembly orientation. The public cycle observer samples output return at actual input crossings of 2*pi, not at assumed clock times. Separation is the maximum Euclidean distance in metres between each joint's initially coincident anchors transformed by the actual body poses. This diagnostic measures constraint closure, not wear, bearing stress, or a new contact model.

The fixed template retains all five checks and its 4.8 s trial. The interface audit in interface_audit_v2 constructed the template, found no missing actuators or signals, and completed both a two-step native action probe and a two-step original-prefix run at 0.001 s per step. The source moved under actual torque. Full rotations and full wiping cycles were not reached, so these diagnostics establish no functional result. The original failed audit is preserved in interface_audit; its binding-only error (ports instead of actuators) was repaired. Audit wall times were 0.747 s before repair and 0.753 s after repair; these are audit measurements, not total authoring time.

Source limitations remain explicit in design/OPERATING.md: the blade is 2 mm clear of glass, so glass pressure, rubber drag, and water removal are not modeled. The fixed BM03 checks assess angular wiping, progress, return and linkage separation. Ideal revolute support does not independently establish physical axial retention or durability. Such physical review remains separate from this instance fill.

Advice only: OPERATING.md calls the 0.5 mm separation bound less than the 0.3 mm radial clearance; numerically it is larger. The requested 0.5 mm value is retained without modification. Nominal motor sizing and controller time constant are constructor estimates, not measured results.

Rebuildable CAD source, assembly STEP, scene, parts inventory and operating instructions remain the supplied design artifacts. No source, prepared model, fixed template, solver, or existing physical result was edited. Binding dependencies are public Harness APIs; no additional authored dependency exists outside this binding directory.
