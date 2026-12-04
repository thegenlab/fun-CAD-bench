"""BM07 Bicycle: fixed test procedure; physical stepping, recording and judging are all handled by the common executor."""

from benchmark_templates.runtime import (
    Parameter,
    Action,
    Check,
    Trial,
    Template,
    run_cli,
)

# Parameters without default values must first be filled in and frozen by the protocol, and the adapter must not lower thresholds according to results.
PARAMETERS = (
    Parameter(
        "structure",
        "Fix the two-wheel or three-wheel structure before the test; the functional tasks are not reduced by this",
        "1",
        choices=("two_wheel", "three_wheel"),
    ),
    Parameter(
        "drive_kind",
        "Verify the same transmission connection integrity goal according to the original source chain drive or shaft-gear drive",
        "1",
        choices=("chain", "shaft"),
        default="chain",
    ),
    Parameter(
        "max_drive_mesh_gap_m",
        "Actual material spacing allowed at the shaft-gear source transmission interface, frozen according to the original geometry / test",
        "m",
        minimum=0.0,
    ),
    Parameter(
        "cargo_mode",
        "The test load is provided by an external force or the real source cargo body; gravity is not added twice",
        "1",
        choices=("external_force", "source_payload"),
        default="external_force",
    ),
    Parameter("cargo_mass_kg", "Specified test mass of the real source cargo body", "kg", minimum=1e-6),
    Parameter("cargo_mass_tol_kg", "Allowed deviation of the cargo mass reading", "kg", minimum=0.0),
    Parameter("phase_s", "Durations of the pedaling-start, steering and bell operation phases", "s", minimum=0.0),
    Parameter("settle_s", "Sampling start after the start-up contact is established", "s", minimum=0.0),
    Parameter("pedal_speed_rad_s", "Target angular velocity of normal pedaling", "rad/s", minimum=0.0),
    Parameter("pedal_torque_nm", "Upper limit of the pedaling torque", "N m", minimum=0.0),
    Parameter("pedal_gain", "Pedal speed control gain", "N m s/rad", minimum=0.0),
    Parameter("steer_rad", "Required front wheel steering angle", "rad", minimum=0.0),
    Parameter("steer_torque_nm", "Upper limit of the normal handlebar torque", "N m", minimum=0.0),
    Parameter("steer_gain", "Handlebar position control gain", "N m/rad", minimum=0.0),
    Parameter("bell_effort_n", "Bell trigger input force", "N", minimum=0.0),
    Parameter("min_bell_impulse_ns", "Effective striking impulse between the specified bell hammer and bell body", "N s", minimum=0.0),
    Parameter("min_distance_m", "Required travel forward on the ground", "m", minimum=0.0),
    Parameter("wheel_to_pedal_ratio", "Rear wheel speed ratio relative to the crank", "1", minimum=0.0),
    Parameter("ratio_tolerance", "Transmission ratio error", "1", minimum=0.0),
    Parameter("speed_floor_rad_s", "Minimum positive pedal speed for the transmission ratio window", "rad/s", minimum=1e-12),
    Parameter("steer_tolerance_rad", "Steering angle error", "rad", minimum=0.0),
    Parameter("max_tilt_rad", "Maximum tilt of the body relative to gravity vertical", "rad", minimum=0.0),
    Parameter("max_slip_m_s", "Upper limit of the longitudinal slip speed at the wheel contact points", "m/s", minimum=0.0),
    Parameter("min_ground_force_n", "Lower limit of the total ground normal force of the loaded wheels", "N", minimum=0.0),
    Parameter(
        "min_chain_engagement_m", "Measured minimum engagement margin in the chain-tooth engagement region", "m", minimum=0.0
    ),
    Parameter("max_joint_separation_m", "Maximum separation of the wheel-frame connections", "m", minimum=0.0),
    Parameter("cargo_force_n", "Vertical downward force corresponding to the specified load weight", "N", minimum=0.0),
    Parameter("max_cargo_deflection_m", "Allowed deflection/displacement at the cargo position", "m", minimum=0.0),
)


def build(p):
    # Two-wheel/three-wheel only changes the structure binding; the pedaling, steering, bell and cargo tasks are all kept.
    t, s = p["phase_s"], p["settle_s"]
    if not 0 < s < t:
        raise ValueError("settle_s must lie within the start-up phase")
    drive_kind = p.get("drive_kind", "chain")
    if drive_kind not in ("chain", "shaft"):
        raise ValueError("unknown transmission structure")
    cargo_mode = p.get("cargo_mode", "external_force")
    if cargo_mode not in ("external_force", "source_payload"):
        raise ValueError("unknown cargo preparation method")
    if cargo_mode == "source_payload":
        cargo_mass, cargo_mass_tol = p["cargo_mass_kg"], p["cargo_mass_tol_kg"]
        if cargo_mass_tol >= cargo_mass:
            raise ValueError("mass tolerance must not mask an unloaded state")
    trials = []
    for loaded in (False, True):
        task = "BM07-F05" if loaded else "BM07-F01"
        actions = [
            Action(
                "pedal",
                0,
                3 * t,
                "speed",
                p["pedal_speed_rad_s"],
                p["pedal_torque_nm"],
                gain=p["pedal_gain"],
            ),
            Action(
                "steering",
                t,
                3 * t,
                "position",
                p["steer_rad"],
                p["steer_torque_nm"],
                gain=p["steer_gain"],
            ),
        ]
        if loaded:
            if cargo_mode == "external_force":
                actions.append(
                    Action(
                        "cargo",
                        0,
                        3 * t,
                        "effort",
                        p["cargo_force_n"],
                        p["cargo_force_n"],
                    )
                )
        else:
            actions.append(
                Action(
                    "bell",
                    2 * t,
                    3 * t,
                    "effort",
                    p["bell_effort_n"],
                    p["bell_effort_n"],
                )
            )
        checks = [
            Check(
                "forward",
                (task,),
                f"last(signal('frame.distance_m'))-first(signal('frame.distance_m')) >= {p['min_distance_m']}",
                "The body actually moves forward; wheel spin in the air does not substitute for riding",
            ),
            Check(
                "upright",
                (task,),
                f"max(abs(signal('frame.tilt_rad'))) <= {p['max_tilt_rad']}",
                "No noticeable instability while riding",
            ),
            Check(
                "rolling",
                (task,),
                f"max(window(signal('wheel.max_slip_m_s'), {s}, {3*t})) <= {p['max_slip_m_s']}",
                "Load-bearing wheel contact points show no noticeable slipping",
            ),
            Check(
                "ground",
                (task,),
                f"min(window(signal('wheel.ground_force_n'), {s}, {3*t})) >= {p['min_ground_force_n']}",
                "Actual load-bearing wheel-ground contact",
            ),
            Check(
                "attached",
                (task,),
                f"max(signal('joint.max_separation_m')) <= {p['max_joint_separation_m']}",
                "Wheel-frame connections do not come apart",
            ),
            Check(
                "steered",
                (task if loaded else "BM07-F03",),
                f"max(abs(window(signal('front.steer_rad'), {2*t}, {3*t})-{p['steer_rad']})) <= {p['steer_tolerance_rad']}",
                "The required steering is reached and maintained while moving",
            ),
        ]
        if loaded:
            if cargo_mode == "source_payload":
                checks.append(
                    Check(
                        "cargo_mass",
                        (task,),
                        f"max(abs(signal('cargo.mass_kg')-{cargo_mass})) <= {cargo_mass_tol}",
                        "The real source cargo body has the specified mass; weight and inertia are provided by the same native body",
                    )
                )
            else:
                checks.append(
                    Check(
                        "cargo_force",
                        (task,),
                        f"min(window(signal('cargo.force_n'), {s}, {3*t})) >= {p['cargo_force_n']}",
                        "The specified downward load is indeed applied at the original cargo position",
                    )
                )
            checks.append(
                Check(
                    "cargo_supported",
                    (task,),
                    f"max(abs(signal('cargo.deflection_m'))) <= {p['max_cargo_deflection_m']}",
                    "The specified cargo position still holds up under load",
                )
            )
        else:
            checks += [
                Check(
                    "pedal_active",
                    ("BM07-F01",),
                    f"min(window(signal('pedal.speed_rad_s'), {s}, {3*t})) >= {p['speed_floor_rad_s']}",
                    "Real pedaling occurs during the ratio measurement, to prevent misjudgment from a static quantity",
                ),
                # Cross-multiplication equivalent for non-zero inputs; pedal_active separately rejects inputs that do not rotate.
                Check(
                    "ratio",
                    ("BM07-F01",),
                    f"max(abs(window(signal('rear.speed_rad_s'), {s}, {3*t})-{p['wheel_to_pedal_ratio']}*window(signal('pedal.speed_rad_s'), {s}, {3*t}))-{p['ratio_tolerance']}*abs(window(signal('pedal.speed_rad_s'), {s}, {3*t}))) <= 0",
                    "Check the transmission ratio with the actual wheel speed and crank speed",
                ),
                *(
                    [
                        Check(
                            "chain",
                            ("BM07-F01",),
                            f"min(signal('chain.min_engagement_m')) >= {p['min_chain_engagement_m']}",
                            "The chain does not disengage from the teeth",
                        )
                    ]
                    if drive_kind == "chain"
                    else [
                        Check(
                            "shaft_material_connection",
                            ("BM07-F01",),
                            f"max(signal('drive.max_mesh_gap_m')) <= {p['max_drive_mesh_gap_m']}",
                            "The actual material connection of the original shaft-gear transmission interface is not noticeably disengaged",
                        ),
                        Check(
                            "shaft_support",
                            ("BM07-F01",),
                            f"max(signal('drive.max_support_separation_m')) <= {p['max_joint_separation_m']}",
                            "The original shaft and the crank/rear wheel supports stay connected",
                        ),
                    ]
                ),
                Check(
                    "bell_strike",
                    ("BM07-F04",),
                    f"integral(window(signal('bell.contact_force_n'), {2*t}, {3*t})) >= {p['min_bell_impulse_ns']}",
                    "Evidence of the real bell hammer striking the bell; whether the sound is loud enough acoustically requires a separate protocol definition",
                ),
                Check(
                    "audible_bell",
                    ("BM07-F04",),
                    "",
                    "The original task requires the bell to be audible, so physical listening evidence must be added; contact impulse only verifies mechanical striking",
                    evidence="manual",
                ),
            ]
        trials.append(
            Trial(
                "loaded_ride" if loaded else "ride_steer_ring",
                3 * t,
                tuple(actions),
                tuple(checks),
                description="Start from a new instance of the complete bicycle, pedal and steer continuously; the cargo test keeps the specified loading position",
                required_signals=(
                    (
                        "cargo.deflection_m",
                        (
                            "cargo.mass_kg"
                            if cargo_mode == "source_payload"
                            else "cargo.force_n"
                        ),
                    )
                    if loaded
                    else (
                        "pedal.speed_rad_s",
                        "rear.speed_rad_s",
                        *(
                            ("chain.min_engagement_m",)
                            if drive_kind == "chain"
                            else (
                                "drive.max_mesh_gap_m",
                                "drive.max_support_separation_m",
                            )
                        ),
                        "bell.contact_force_n",
                    )
                ),
                sample_times=(s, t, 2 * t, 3 * t),
            )
        )
    # The original F03 does not require measurement while riding. A standalone bench steering test keeps the other whole-bicycle/bell/cargo tests, and a missing bell does not block this legitimate task.
    trials.insert(
        0,
        Trial(
            "steer_at_rest",
            2 * t,
            (
                Action(
                    "steering",
                    0,
                    2 * t,
                    "position",
                    p["steer_rad"],
                    p["steer_torque_nm"],
                    gain=p["steer_gain"],
                ),
            ),
            (
                Check(
                    "front_wheel_steers",
                    ("BM07-F03",),
                    f"max(abs(window(signal('front.steer_rad'),{t},{2*t})-{p['steer_rad']})) <= {p['steer_tolerance_rad']}",
                    "After normally turning the handlebar on the static bench, the front wheel actually reaches the required angle",
                ),
            ),
            description="The standalone normal steering test of the original F03; does not represent riding or cargo success",
            required_signals=("front.steer_rad",),
            sample_times=(t, 2 * t),
        ),
    )
    return Template(
        "BM07",
        ("BM07-F01", "BM07-F03", "BM07-F04", "BM07-F05"),
        (),
        tuple(trials),
        description="Whole-bicycle ground dynamics; cargo is an independent loaded repeat test",
        variant=p["structure"],
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
