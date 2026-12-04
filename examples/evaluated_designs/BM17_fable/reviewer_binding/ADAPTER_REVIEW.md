# BM17 binding review

The binding loads the supplied prepared.json unchanged through cad_native.build_native.
All four source bodies, four joints, gravity, internal damping, collision geometry,
before_step and commit_inputs remain intact. The observation wrapper calls the original
after_step before reading physical state. No pose, velocity, constraint or source force
is overwritten. The assigned template is unchanged.

The crank port applies external torque about world +Z to the crankshaft. It represents
motor operation on the right journal, at the shaft axis x=0, y=90 mm. Positive rotation
is counterclockwise viewed from +Z. The normal request is 60 rpm, with 2 N m unloaded
or 4 N m loaded torque limits. From the delivered head-side dead centre, rotation first
retracts the piston toward -X and then advances it toward +X. The resistance port applies
world -X force at the piston centre of mass, matching the source body load. At 30 N it
resists delivery and assists return. This is an external equivalent force, not fluid flow.

Piston position and speed are actual world-X centre-of-mass observations, in m and m/s.
The nominal endpoints are the initial centre-of-mass X coordinate and that value minus
40 mm. These static geometry limits only define the stall exclusion neighborhoods;
they do not generate motion or cycle observations. Stall time accumulates after startup
when measured speed is below threshold and the piston is outside both endpoint
neighborhoods. It resets on motion or entry into a neighborhood.

Separation is the maximum measured three-dimensional mismatch between matching local
revolute anchors, perpendicular displacement of the guide anchors, and distance between
the source finite guide centreline segments. Free axial travel within the bore does not
count as separation. Joint active flags are also recorded as diagnostic signals. Force
reads the native actuator's applied-effort accumulator; power is that effort times actual
piston velocity. No requested trajectory or source development success label is used.

All requested constructor parameters are implemented exactly. parameter_sources.json
records their resolved values and bases. Source bearing constraints are ideal and do
not establish wear, friction, clearance dynamics or structural strength. The source
frame represents a bench-fixed assembly; separate fasteners, rings, seals, valves and
fluid effects are not implemented. These source assumptions remain unchanged.

Verification: verify_binding.py checks template coverage, provenance values, body
preservation and STEP hashes and file framing. All four exported STEP files match the
prepared source hashes (eight solids across four body exports). Native loading inspected
the prepared meshes and mass properties. probe/report.json and probe/motion.csv record
a 10 ms loaded native run at 1 ms steps; the solver advanced, load reached -30 N and all
four connections remained active. binding_review.json records the interface review.
These are binding checks, not full-cycle functional acceptance. Full loaded and unloaded
trials belong to the unchanged Harness template.
