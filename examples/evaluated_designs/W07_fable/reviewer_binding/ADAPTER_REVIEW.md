# W07 binding review

The binding is ready for the assigned Harness trial. All 23 protocol values match the constructor's current `design/template_adjustment.json` and the prior reviewed protocol. No source, template, prepared model, solver, or existing result was edited. `verification.json` records four successful short native interface probes and inspection of the existing STEP exports; this is not a full functional verdict.

`build_model` loads the supplied `../prepared/prepared.json` through `build_native`. It keeps the four original bodies, three joints, compliant spur model, native contact, gravity, and callback chain. The public hanging-cable fixture wraps and calls the original `before_step`; `after_step` and `commit_inputs` remain untouched. Dependencies are public Harness modules; the binding introduces no replacement mechanical law.

## Real controls and observations

The handle port applies a tangential point force at the input grip, initially (42.5, 139, -36.388) mm. Positive template winding rotates this shaft about -Y. The drum winds about +Y. The release port applies tangential force to the 50 mm pawl tail at approximately (74.420, -76, 151.046) mm, around the current source pivot (81.837, -76, 101.599) mm. Positive +Y rotation lifts the nose. Its open target is 0.30 rad; its closed target is the assembled zero. Ports have the requested torque caps as well as corresponding physical force caps. The drum reverse port applies external test torque about +Y with a negative effort.

Angles and speeds come from native body poses and velocities relative to the fixed frame. Handle torque is the actual point-force generalized moment, not the requested controller value. Drum torque is the actual resisting cable tension times the 0.032 m rope pitch radius: it is delivered load torque, not a separately inferred gear-tooth torque. Load force is the finite cable's tension, and load displacement/speed come from the real payload body. Payout is unwound drum length, -0.032 times measured drum rotation relative to its initial value; elastic stretch can make it differ from load descent.

Pawl engagement is measured geometrically: the original pawl mesh vertices are transformed by its live pose, and the minimum radial clearance inside the ratchet's axial band is compared with the real 22 mm tooth-tip radius. Nonpositive clearance means that the nose occupies the tooth envelope and is available to engage. It does not assert that a locking contact carries load. The separate load and rope hold checks test actual reverse locking. `pawl.tip_clearance_m` exposes this raw clearance. The fixed shaft axes and axial constraints make the source world-Y band applicable here. This observer does not apply forces or consult operation times or targets.

## Fixture and limits

The 3 kg payload starts at (-0.032, 0, -0.25) m, below the source drum. It uses the public fixture's ideal vertical guide, 30000 N/m tension-only cable stiffness, damping ratio 0.2 and gravity-balanced initial extension (0.981 mm). These are explicit nominal test-fixture choices, not extra winch parts or calibrated rope properties. The fixture takes support reactions on the existing fixed frame. It does not establish free swinging, rope wrapping, multilayer winding, strength, or local rope force at bearings.

Current source geometry uses a 0.30 pawl crown slope. Geometric gear ratio remains 68/17, with 2 mm module, 85 mm shaft spacing, 12 mm face width, and 32 mm rope pitch radius. Gear compliance is the source's uncalibrated equivalent law; its backlash is not explicitly represented. The source README describes bearing rolling elements, grip free spin, retaining hardware and mounting bolts as omitted or represented by rigid groups and ideal joints. This binding adds none of these. Full motion/contact audit and functional evaluation remain Harness responsibilities.

## Operation

With Z upward and the payload hanging, turn the crank in the winding direction. Stop and let the pawl take the reverse load. Hold the crank while pushing the pawl-tail knob toward +X to release; control descent with the crank. Return the release to zero to restore engagement, then wind again. The fixed template exercises this sequence over seven 1.25 s phases, including 0.5 N m reverse-torque hold tests.

To repeat interface verification, run `verify_binding.py` using the supplied Chrono Python environment with the workspace on `PYTHONPATH`. Probes start from the assembled state and run only four 0.5 ms steps each; they do not prove that release or re-engagement completes under operating load.
