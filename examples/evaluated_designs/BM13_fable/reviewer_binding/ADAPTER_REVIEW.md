# BM13 binding review

The binding loads the supplied read-only `../prepared/prepared.json` through
`benchmark_templates.cad_native.build_native`. All five source bodies, four
connections, contact geometry, gravity, equivalent elasticity and source callbacks
are retained. No mechanics or motion constraints are added by the binding.

Both observations are continuous native body angles relative to the fixed source
workbench about +X, in radians. The handle port applies external torque about +X
at the handle's revolute degree of freedom (`hand_grip`, anchor X = -0.134 m).
The bit-load port applies external torque about -X at the bit-shaft degree of
freedom (`screw_thread`, anchor X = 0.090 m). Positive template load therefore
opposes useful rotation. Neither external actuator adds a reaction to another
moving part. The source callbacks are returned unchanged.

All eight protocol values implement the constructor's requested decisions.
`parameter_sources.json` records units and provenance. Advice: 0.05 rad is about
19% of the 24-tooth pitch, rather than one third. The requested threshold remains
0.05 rad. Development performance estimates are source claims, not measurements
made by this review.

Operation: alternate +6 and -6 rad/s handle commands for 0.35 s each, limited to
1.2 N m with gain 0.1 N m s/rad, for three cycles. The loaded trial also applies a
constant 0.08 N m opposing bit torque. Observe actual handle reversal, bit advance,
and worst return-stroke backslide through the fixed template checks.

The source represents screw-thread holding by a 0.25 N m friction clutch and a
revolute joint, without axial screw travel. Its spring uses declared equivalent
stiffness; the drawn coil is a reference body. These source representations are
preserved, not independently calibrated here. There is no direction selector.

Verification: construction and one native 0.001 s step succeeded with both
external torque ports active. `binding_smoke.json` contains the actual signals,
body identities, callback availability and prepared-file hash. This limited probe
does not establish full-cycle functional performance. The supplied STEP body
exports are loaded through the prepared assembly; this review creates no replacement
CAD or exported geometry. Full template execution remains the Harness's task.
