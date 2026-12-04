"""BM09 Purely mechanical alarm clock: fixed test procedure; physical stepping, recording and judging are all handled by the common executor."""

from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

# Parameters without default values must first be filled in and frozen by the protocol, and the adapter must not lower thresholds according to results.
PARAMETERS = (
    Parameter(
        "alarm_charge_mode",
        "Whether the source needs a separate alarm charging operation; select if there is no such operation none",
        "enum",
        default="none",
        choices=("none", "rotary_position", "rotary_effort", "linear_position", "linear_effort"),
    ),
    Parameter(
        "alarm_charge_timing",
        "Normal source timing of the separate charging and the main charging",
        "enum",
        default="concurrent",
        choices=("concurrent", "after_main"),
    ),
    Parameter("alarm_charge_s", "Normal finite operation duration of the separate alarm charging", "s", minimum=0.0),
    Parameter("alarm_charge_target_rad", "Source end point of the separate rotary charging; in effort mode it stops upon arrival", "rad"),
    Parameter("alarm_charge_torque_nm", "Maximum hand torque of the separate rotary charging", "N m", minimum=0.0),
    Parameter("alarm_charge_effort_nm", "Normal forward hand torque of the separate rotary charging", "N m", minimum=0.0),
    Parameter("alarm_charge_gain_nm_rad", "Position gain of the separate rotary charging", "N m/rad", minimum=0.0),
    Parameter(
        "alarm_charge_damping_nm_s_rad",
        "Normal speed damping of the separate rotary charging",
        "N m s/rad",
        minimum=0.0,
        default=0.0,
    ),
    Parameter("alarm_charge_target_m", "Source end point of the separate linear charging; in effort mode it stops upon arrival", "m"),
    Parameter("alarm_charge_force_n", "Maximum hand force of the separate linear charging", "N", minimum=0.0),
    Parameter("alarm_charge_effort_n", "Normal forward hand force of the separate linear charging", "N", minimum=0.0),
    Parameter("alarm_charge_gain_n_m", "Position gain of the separate linear charging", "N/m", minimum=0.0),
    Parameter(
        "alarm_charge_damping_ns_m", "Normal speed damping of the separate linear charging", "N s/m", minimum=0.0, default=0.0
    ),
    Parameter(
        "alarm_enable_mode",
        "Normal enabling after setting the alarm; if there is no separate ON operation, choose none",
        "enum",
        default="none",
        choices=("none", "rotary_position", "rotary_effort", "linear_position", "linear_effort"),
    ),
    Parameter("alarm_enable_s", "Normal finite operation duration of enabling after setting the alarm", "s", minimum=0.0),
    Parameter("alarm_enable_target_rad", "Normal ON target coordinate of the rotary enabling part", "rad"),
    Parameter("alarm_enable_torque_nm", "Upper limit of the normal hand torque of the rotary enabling", "N m", minimum=0.0),
    Parameter("alarm_enable_gain_nm_rad", "Position gain of the rotary enabling", "N m/rad", minimum=0.0),
    Parameter("alarm_enable_effort_nm", "Signed normal hand torque of the rotary enabling", "N m"),
    Parameter(
        "alarm_enable_damping_nm_s_rad", "Normal damping of the rotary enabling", "N m s/rad", minimum=0.0, default=0.0
    ),
    Parameter("alarm_enable_target_m", "Normal ON target coordinate of the linear enabling part", "m"),
    Parameter("alarm_enable_force_n", "Upper limit of the normal hand force of the linear enabling", "N", minimum=0.0),
    Parameter("alarm_enable_gain_n_m", "Position gain of the linear enabling", "N/m", minimum=0.0),
    Parameter("alarm_enable_effort_n", "Signed normal hand force of the linear enabling", "N"),
    Parameter("alarm_enable_damping_ns_m", "Normal damping of the linear enabling", "N s/m", minimum=0.0, default=0.0),
    Parameter(
        "charge_control",
        "Original charging operation law: position, or one-way winding torque with speed damping",
        "enum",
        default="position",
        choices=("position", "effort_with_speed_damping"),
    ),
    Parameter("wind_effort_nm", "Source normal winding hand torque", "N m", minimum=0.0),
    Parameter(
        "wind_speed_damping_nm_s_rad", "Coefficient by which the source winding hand force decreases with the actual rotation speed", "N m s/rad", minimum=0.0
    ),
    Parameter(
        "charge_variant",
        "Normal charging entry: rotary winding or linear weight lifting",
        "enum",
        choices=("rotary_winding", "linear_lift"),
    ),
    Parameter("lift_target_m", "Position target of the original input point at the end of the weight-lifting operation", "m"),
    Parameter("lift_force_n", "Upper limit of the finite weight-lifting force", "N", minimum=0.0),
    Parameter("lift_gain_n_m", "Weight-lifting position gain", "N/m", minimum=0.0),
    Parameter(
        "time_setting_mode",
        "Whether the original linear clutch operation is needed before time setting",
        "enum",
        default="direct",
        choices=("direct", "linear_clutch"),
    ),
    Parameter("selector_s", "Lead time of the original time-setting clutch action", "s", minimum=0.0),
    Parameter("selector_target_m", "Engagement position of the original time-setting clutch", "m"),
    Parameter("selector_force_n", "Upper limit of the normal operating force of the original time-setting clutch", "N", minimum=0.0),
    Parameter("selector_gain_n_m", "Time-setting clutch position gain", "N/m", minimum=0.0),
    Parameter("selector_damping_ns_m", "Time-setting clutch operation damping", "N s/m", minimum=0.0),
    Parameter("wind_s", "Finite charging operation duration (winding or weight lifting)", "s", minimum=0.0),
    Parameter("wind_torque_nm", "Upper limit of normal input torque for winding", "N m", minimum=0.0),
    Parameter("wind_angle_rad", "Original target rotation angle of the winding shaft", "rad", minimum=0.0),
    Parameter("wind_gain", "Winding position control gain", "N m/rad", minimum=0.0),
    Parameter("observe_s", "Full running-time observation duration after the charging operation is removed", "s", minimum=0.0),
    Parameter("set_s", "Duration of the time-setting and alarm-setting operations", "s", minimum=0.0),
    Parameter("setting_torque_nm", "Finite operating torque for time setting and alarm setting", "N m", minimum=0.0),
    Parameter("setting_gain", "Control gain for time setting and alarm setting", "N m/rad", minimum=0.0),
    Parameter("time_knob_target_rad", "Original target angle of the time-setting knob", "rad"),
    Parameter("target_minute_rad", "Target unfolded angle of the minute hand when time setting completes", "rad"),
    Parameter("target_hour_rad", "Target unfolded angle of the hour hand when time setting completes", "rad"),
    Parameter("alarm_knob_target_rad", "Source coordinate target of the alarm-setting knob", "rad"),
    Parameter("alarm_dial_target_rad", "Target angle of the alarm time indicator", "rad"),
    Parameter("setting_tolerance_rad", "Allowed angle error of each setting reading", "rad", minimum=0.0),
    Parameter("minute_tolerance_rad", "Minute-hand timekeeping error in the observation segment", "rad", minimum=0.0),
    Parameter("hour_tolerance_rad", "Hour-hand timekeeping error in the observation segment", "rad", minimum=0.0),
    Parameter(
        "min_mean_running_speed_rad_s", "Minimum actual mean angular velocity of the minute hand within the specified window", "rad/s", minimum=0.0
    ),
    Parameter("alarm_due_s", "Simulation time at which triggering should occur, derived from the initial real time and the alarm time setting", "s", minimum=0.0),
    Parameter("early_tolerance_s", "Allowed time tolerance for early triggering", "s", minimum=0.0),
    Parameter("ring_s", "Observation length during which triggering and sustained striking are allowed after the time is reached", "s", minimum=0.0),
    Parameter("min_ring_impulse_ns", "Cumulative striking impulse required of the specified bell hammer and bell body contact pair", "N s", minimum=0.0),
    Parameter("max_quiet_impulse_ns", "Upper limit of contact impulse noise allowed in the window where no striking should occur", "N s", minimum=0.0),
    Parameter("stop_s", "Duration of the normal alarm-stop operation", "s", minimum=0.0),
    Parameter("stop_force_n", "Normal input force on the alarm-stop part", "N", minimum=0.0),
    Parameter("stop_settle_s", "Duration of the short transient after alarm stop", "s", minimum=0.0),
    Parameter("post_stop_s", "Observation length of continued timekeeping after alarm stop", "s", minimum=0.0),
)


def build(p):
    # Only effective striking is observed; real volume is outside the simulation judgment scope authorized by the user for this round.
    import math

    w, o, s = p["wind_s"], p["observe_s"], p["set_s"]
    due, ring, stop = p["alarm_due_s"], p["ring_s"], p["stop_s"]
    quiet_end = due - p["early_tolerance_s"]
    stop_start = due + ring
    stop_end = stop_start + stop
    post_start = stop_end + p["stop_settle_s"]
    end = post_start + p["post_stop_s"]
    if min(w, o, s, ring, stop, p["post_stop_s"]) <= 0 or quiet_end <= w + s or due <= quiet_end:
        raise ValueError("Timekeeping, setting, early-strike prohibition and the due-time window must be ordered per the protocol")
    charge_variant = p["charge_variant"]
    if charge_variant not in ("rotary_winding", "linear_lift"):
        raise ValueError("unknown charging entry variant")
    charge_control = p.get("charge_control", "position")
    if charge_control not in ("position", "effort_with_speed_damping"):
        raise ValueError("unknown winding operation law")
    if charge_variant == "linear_lift" and charge_control != "position":
        raise ValueError("linear_lift Accepts only position operation in real meters/newtons, not the rotary winding torque law")

    def winding():
        # charge Connects only the original charging input; position and force are parsed by the selected real dimension, and are not converted into a fake rotation angle.
        if charge_variant == "linear_lift":
            return Action(
                "charge",
                0,
                w,
                "position",
                p["lift_target_m"],
                p["lift_force_n"],
                gain=p["lift_gain_n_m"],
            )
        if charge_control == "effort_with_speed_damping":
            return Action(
                "charge",
                0,
                w,
                "effort",
                p["wind_effort_nm"],
                p["wind_torque_nm"],
                damping=p["wind_speed_damping_nm_s_rad"],
                min_effort=0.0,
                stop_at=p["wind_angle_rad"],
                stop_direction=1,
            )
        return Action(
            "charge",
            0,
            w,
            "position",
            p["wind_angle_rad"],
            p["wind_torque_nm"],
            gain=p["wind_gain"],
        )

    setting_mode = p["time_setting_mode"]
    if setting_mode not in ("direct", "linear_clutch"):
        raise ValueError("unknown time-setting operation mode")
    selectors = ()
    setting_start = w
    if setting_mode == "linear_clutch":
        if p["selector_s"] <= 0:
            raise ValueError("the clutch lead action must have a positive duration")
        setting_start = w + p["selector_s"]
        selectors = (
            Action(
                "time_mode_selector",
                w,
                setting_start,
                "position",
                p["selector_target_m"],
                p["selector_force_n"],
                gain=p["selector_gain_n_m"],
                damping=p["selector_damping_ns_m"],
            ),
        )
    setting_end = setting_start + s
    # The per-second running rate of the physical clock is a fixed physical relation and is not re-calibrated by the judge from measured results.
    checks = [
        Check(
            "minute_elapsed",
            ("BM09-F01",),
            f"abs(last(signal('minute.angle_rad'))-first(window(signal('minute.angle_rad'),{w},{w}))-{2*math.pi*o/3600}) <= {p['minute_tolerance_rad']}",
            "The minute hand turns through an angle consistent with the real simulation time",
        ),
        Check(
            "hour_elapsed",
            ("BM09-F01",),
            f"abs(last(signal('hour.angle_rad'))-first(window(signal('hour.angle_rad'),{w},{w}))-{2*math.pi*o/43200}) <= {p['hour_tolerance_rad']}",
            "The hour hand is independently observed and satisfies one revolution per 12 hours",
        ),
        Check(
            "runs_after_release",
            ("BM09-F01",),
            f"mean(window(signal('minute.speed_rad_s'),{w},{w+o})) >= {p['min_mean_running_speed_rad_s']}",
            "After releasing the winding, the original stored energy keeps the clock running",
        ),
    ]
    trials = [
        Trial("wind_release_run", w + o, (winding(),), tuple(checks), sample_times=(w, w + o))
    ]
    trials.append(
        Trial(
            "manual_time_set",
            setting_end,
            (winding(),)
            + selectors
            + (
                Action(
                    "time_setting",
                    setting_start,
                    setting_end,
                    "position",
                    p["time_knob_target_rad"],
                    p["setting_torque_nm"],
                    gain=p["setting_gain"],
                ),
            ),
            (
                Check(
                    "minute_set",
                    ("BM09-F06",),
                    f"abs(last(signal('minute.angle_rad'))-{p['target_minute_rad']}) <= {p['setting_tolerance_rad']}",
                    "Minute hand display target after the original knob is turned",
                ),
                Check(
                    "hour_set",
                    ("BM09-F06",),
                    f"abs(last(signal('hour.angle_rad'))-{p['target_hour_rad']}) <= {p['setting_tolerance_rad']}",
                    "Hour hand display target for the same time-setting operation",
                ),
            ),
            sample_times=(w, setting_start, setting_end),
        )
    )
    # Only the source preparation needed for the ringing use process: first complete the declared charging, then OFF alarm setting, then normal ON.
    # Both modes default to none, and the original action/window verbatim semantics of old designs are unchanged; no state is set secretly in the binding.
    alarm_charge_mode = p.get("alarm_charge_mode", "none")
    alarm_enable_mode = p.get("alarm_enable_mode", "none")
    prep_actions = []
    alarm_setting_start = w

    def preparation_action(port, mode, start, finish):
        if mode not in ("rotary_position", "rotary_effort", "linear_position", "linear_effort"):
            raise ValueError("unknown source alarm preparation operation type")
        rotary = mode.startswith("rotary_")
        position = mode.endswith("_position")
        limit = p[port + ("_torque_nm" if rotary else "_force_n")]
        damping = p[port + ("_damping_nm_s_rad" if rotary else "_damping_ns_m")]
        if position:
            return Action(
                port,
                start,
                finish,
                "position",
                p[port + ("_target_rad" if rotary else "_target_m")],
                limit,
                gain=p[port + ("_gain_nm_rad" if rotary else "_gain_n_m")],
                damping=damping,
            )
        effort = p[port + ("_effort_nm" if rotary else "_effort_n")]
        # The charging coordinate is defined as positive by the judge along the source normal charging direction; physical meters are not disguised as rotation angles.
        return Action(
            port,
            start,
            finish,
            "effort",
            effort,
            limit,
            damping=damping,
            min_effort=0.0 if port == "alarm_charge" else None,
            stop_at=(
                p[port + ("_target_rad" if rotary else "_target_m")]
                if port == "alarm_charge"
                else None
            ),
        )

    if alarm_charge_mode != "none":
        charge_start = 0.0 if p.get("alarm_charge_timing", "concurrent") == "concurrent" else w
        charge_end = charge_start + p["alarm_charge_s"]
        if charge_end <= charge_start:
            raise ValueError("the separate alarm charging operation must have a positive duration")
        prep_actions.append(
            preparation_action("alarm_charge", alarm_charge_mode, charge_start, charge_end)
        )
        alarm_setting_start = max(w, charge_end)
    alarm_setting_end = alarm_setting_start + s
    alarm_ready = alarm_setting_end
    enable_actions = []
    if alarm_enable_mode != "none":
        alarm_ready += p["alarm_enable_s"]
        if alarm_ready <= alarm_setting_end:
            raise ValueError("the alarm enabling operation must have a positive duration")
        enable_actions.append(
            preparation_action("alarm_enable", alarm_enable_mode, alarm_setting_end, alarm_ready)
        )
    if quiet_end <= alarm_ready:
        raise ValueError("The early-strike prohibition window must come after the real charging/alarm setting/enabling phases; the timing cannot be reordered according to failed results")
    alarm_checks = [
        Check(
            "alarm_setting_retained",
            ("BM09-F07",),
            f"max(abs(window(signal('alarm.dial_rad'),{alarm_setting_end},{end})-{p['alarm_dial_target_rad']})) <= {p['setting_tolerance_rad']}",
            "The alarm setting actually takes effect and is retained",
        ),
        Check(
            "clock_during_alarm_set",
            ("BM09-F07",),
            f"mean(window(signal('minute.speed_rad_s'),{alarm_setting_start},{alarm_setting_end})) >= {p['min_mean_running_speed_rad_s']}",
            "Normal timekeeping does not stop while the alarm is being set",
        ),
        Check(
            "no_early_strike",
            ("BM09-F09",),
            f"integral(window(signal('bell.contact_force_n'),{alarm_setting_end},{quiet_end})) <= {p['max_quiet_impulse_ns']}",
            "No effective strike before the protocol allowed early tolerance",
        ),
        Check(
            "strike_at_due",
            ("BM09-F09",),
            f"integral(window(signal('bell.contact_force_n'),{quiet_end},{due+ring})) >= {p['min_ring_impulse_ns']}",
            "The mechanism runs through the set time by itself and actually strikes the bell; the template does not strike the bell directly",
        ),
        Check(
            "time_during_ring",
            ("BM09-F09",),
            f"mean(window(signal('minute.speed_rad_s'),{due},{due+ring})) >= {p['min_mean_running_speed_rad_s']}",
            "The average minute hand running rate stays normal within the full ringing observation window; the protocol window must span a normal escapement cycle",
        ),
        Check(
            "hour_during_ring",
            ("BM09-F09",),
            f"abs(last(window(signal('hour.angle_rad'),{due},{due+ring}))-first(window(signal('hour.angle_rad'),{due},{due+ring}))-{2*math.pi*ring/43200}) <= {p['hour_tolerance_rad']}",
            "Cumulative hour hand running time during the actual ringing matches real time",
        ),
        Check(
            "stop_striking",
            ("BM09-F09",),
            f"integral(window(signal('bell.contact_force_n'),{post_start},{end})) <= {p['max_quiet_impulse_ns']}",
            "No more effective strikes after the normal alarm stop operation",
        ),
        Check(
            "time_keeps_running",
            ("BM09-F09",),
            f"mean(window(signal('minute.speed_rad_s'),{stop_start},{end})) >= {p['min_mean_running_speed_rad_s']}",
            "Timekeeping does not stop during or after the alarm stop operation",
        ),
        Check(
            "hour_after_stop",
            ("BM09-F09",),
            f"abs(last(signal('hour.angle_rad'))-first(window(signal('hour.angle_rad'),{post_start},{post_start}))-{2*math.pi*p['post_stop_s']/43200}) <= {p['hour_tolerance_rad']}",
            "The hour hand keeps advancing in real time after the alarm is stopped",
        ),
    ]
    trials.append(
        Trial(
            "set_alarm_trigger_stop",
            end,
            (
                winding(),
                Action(
                    "alarm_setting",
                    alarm_setting_start,
                    alarm_setting_end,
                    "position",
                    p["alarm_knob_target_rad"],
                    p["setting_torque_nm"],
                    gain=p["setting_gain"],
                ),
                Action(
                    "alarm_stop",
                    stop_start,
                    stop_end,
                    "effort",
                    p["stop_force_n"],
                    p["stop_force_n"],
                ),
            )
            + tuple(prep_actions)
            + tuple(enable_actions),
            tuple(alarm_checks),
            required_signals=("alarm.dial_rad", "bell.contact_force_n"),
            sample_times=tuple(
                sorted(
                    {
                        w,
                        alarm_setting_start,
                        alarm_setting_end,
                        alarm_ready,
                        quiet_end,
                        due,
                        stop_start,
                        stop_end,
                        post_start,
                        end,
                    }
                )
            ),
        )
    )
    return Template(
        "BM09",
        ("BM09-F01", "BM09-F06", "BM09-F07", "BM09-F09"),
        ("minute.angle_rad", "hour.angle_rad", "minute.speed_rad_s"),
        tuple(trials),
        description="Complete mechanical alarm clock winding, time setting, alarm setting, due-time striking and separate alarm stop",
        optional_signals=("second.angle_rad",),
        variant=charge_variant
        + "__"
        + charge_control
        + "__"
        + setting_mode
        + (
            ""
            if alarm_charge_mode == alarm_enable_mode == "none"
            else "__alarm_charge_" + alarm_charge_mode + "__alarm_enable_" + alarm_enable_mode
        ),
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
