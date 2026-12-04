"""BM15 Equal-arm balance: fixed test procedure; physical stepping, recording and judging are all handled by the common executor."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

# Parameters without default values must first be filled in and frozen by the protocol, and the adapter must not lower thresholds according to results.
PARAMETERS = (
    Parameter(
        "gravity_axis",
        "Fix the gravity direction in the original source coordinates, do not rotate the model wrongly",
        "1",
        choices=("negative_z", "negative_y"),
        default="negative_z",
    ),
    Parameter("phase_s", "Common phase length for load establishment, stable observation and steady-state tail", "s", minimum=0.0),
    Parameter("base_mass_g", "Reference load mass on each side", "g", minimum=0.0),
    Parameter("difference_g", "Absolute value of the known left-minus-right mass difference x", "g", minimum=0.0),
    Parameter("gravity_m_s2", "Test gravity magnitude", "m/s^2", minimum=0.0),
    Parameter("balance_tolerance_rad", "Allowed beam tilt angle under equal weights", "rad", minimum=0.0),
    Parameter("min_imbalance_rad", "Minimum signed tilt angle expected under unequal weights", "rad", minimum=0.0),
    Parameter("max_stable_span_rad", "Allowed angle fluctuation range after the tail segment settles", "rad", minimum=0.0),
    Parameter("max_stable_speed_rad_s", "Allowed absolute angular velocity after the tail segment settles", "rad/s", minimum=0.0),
    Parameter("max_pan_tilt_rad", "Maximum tilt of the freely hanging pan relative to the gravity-level plane", "rad", minimum=0.0),
    Parameter("mass_readout_tolerance_g", "Pointer mass-difference reading error", "g", minimum=0.0),
    Parameter("initial_settle_s", "Short time from after loading to the start of checking the pan attitude", "s", minimum=0.0),
)


def build(p):
    # Three real load combinations verify equal weight, left heavy and right heavy respectively; each starts from a new instance of the same original model.
    t, s = p["phase_s"], p["initial_settle_s"]
    if t <= 0 or not 0 < s < t or min(p["base_mass_g"], p["difference_g"], p["gravity_m_s2"]) <= 0:
        raise ValueError("the load, gravity and stability window must be valid")
    trials = []
    for name, sign in [("equal", 0), ("left_heavy", 1), ("right_heavy", -1)]:
        left = p["base_mass_g"] + (p["difference_g"] if sign == 1 else 0)
        right = p["base_mass_g"] + (p["difference_g"] if sign == -1 else 0)
        lf, rf = left * p["gravity_m_s2"] / 1000, right * p["gravity_m_s2"] / 1000
        end = 6 * t if sign else 3 * t
        actions = [
            Action("left_load", 0, 3 * t, "effort", lf, lf),
            Action("right_load", 0, 3 * t, "effort", rf, rf),
        ]
        task = "BM15-F01" if sign == 0 else "BM15-F02"
        checks = [
            Check(
                "settled_amplitude",
                (task,),
                f"span(window(signal('beam.angle_rad'),{2*t},{3*t})) <= {p['max_stable_span_rad']}",
                "Angle fluctuation in the tail segment is small and sustained; a momentary zero crossing does not pass as stable",
            ),
            Check(
                "settled_speed",
                (task,),
                f"max(abs(window(signal('beam.speed_rad_s'),{2*t},{3*t}))) <= {p['max_stable_speed_rad_s']}",
                "Actual angular velocity in the tail segment is also small",
            ),
        ]
        if sign == 0:
            checks.append(
                Check(
                    "balanced",
                    ("BM15-F01",),
                    f"max(abs(window(signal('beam.angle_rad'),{2*t},{3*t}))) <= {p['balance_tolerance_rad']}",
                    "Settles close to balance after equal weights on both sides",
                )
            )
        else:
            checks += [
                Check(
                    "heavier_side_down",
                    ("BM15-F02",),
                    f"min({sign}*window(signal('beam.angle_rad'),{2*t},{3*t})) >= {p['min_imbalance_rad']}",
                    "The beam tilts toward the side that is actually heavier",
                ),
                Check(
                    "left_pan_horizontal",
                    ("BM15-F02",),
                    f"max(abs(window(signal('left_pan.tilt_rad'),{s},{end}))) <= {p['max_pan_tilt_rad']}",
                    "The left pan stays essentially level during the unbalanced load and recovery",
                ),
                Check(
                    "right_pan_horizontal",
                    ("BM15-F02",),
                    f"max(abs(window(signal('right_pan.tilt_rad'),{s},{end}))) <= {p['max_pan_tilt_rad']}",
                    "The right pan stays essentially level during the unbalanced load and recovery",
                ),
            ]
            # The same balance removes the weight difference and keeps the reference weights on both sides; a newly built equal test cannot replace this recovery.
            base_force = p["base_mass_g"] * p["gravity_m_s2"] / 1000
            actions += [
                Action("left_load", 3 * t, end, "effort", base_force, base_force),
                Action("right_load", 3 * t, end, "effort", base_force, base_force),
            ]
            checks += [
                Check(
                    "restored_balance",
                    ("BM15-F02",),
                    f"max(abs(window(signal('beam.angle_rad'),{5*t},{end}))) <= {p['balance_tolerance_rad']}",
                    "After the added weight is removed, the same instance actually returns to level",
                ),
                Check(
                    "restored_amplitude",
                    ("BM15-F02",),
                    f"span(window(signal('beam.angle_rad'),{5*t},{end})) <= {p['max_stable_span_rad']}",
                    "After returning to level it does not continue to swing widely",
                ),
                Check(
                    "restored_speed",
                    ("BM15-F02",),
                    f"max(abs(window(signal('beam.speed_rad_s'),{5*t},{end}))) <= {p['max_stable_speed_rad_s']}",
                    "Actual velocity in the recovery tail segment is stable",
                ),
            ]
        if sign == 1:
            checks.append(
                Check(
                    "read_mass_difference",
                    ("BM15-F06",),
                    f"max(abs(window(signal('pointer.mass_difference_g'),{2*t},{3*t})-{p['difference_g']})) <= {p['mass_readout_tolerance_g']}",
                    "The measured pointer, read by the pre-set scale calibration, shows the left side heavier by x grams",
                )
            )
        trials.append(
            Trial(
                name,
                end,
                tuple(actions),
                tuple(checks),
                gravity=(
                    (0, -p["gravity_m_s2"], 0)
                    if p["gravity_axis"] == "negative_y"
                    else (0, 0, -p["gravity_m_s2"])
                ),
                required_signals=(("left_pan.tilt_rad", "right_pan.tilt_rad") if sign else ())
                + (("pointer.mass_difference_g",) if sign == 1 else ()),
                sample_times=(s, 2 * t, 3 * t, 5 * t, end) if sign else (s, 2 * t, 3 * t),
            )
        )
    return Template(
        "BM15",
        ("BM15-F01", "BM15-F02", "BM15-F06"),
        ("beam.angle_rad", "beam.speed_rad_s"),
        tuple(trials),
        description="Balance, deflection direction, hanging pan posture and original scale reading for known left-right mass differences",
        variant=p["gravity_axis"],
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
