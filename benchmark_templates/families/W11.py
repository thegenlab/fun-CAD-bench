"""Coin sorting and counting machine: continuous handling of mixed coins, pause to take out coins, and resumed counting. All values are frozen by the instance protocol; diagnostic examples do not represent family thresholds."""

from benchmark_templates.runtime import (
    Parameter,
    Action,
    Check,
    Trial,
    Template,
    run_cli,
)

PARAMETERS = (
    Parameter(
        "feed_motion",
        "Motion/control type of the original feed input",
        "1",
        choices=("rotary_speed", "linear_gate", "rotary_gate_position"),
        default="rotary_speed",
    ),
    Parameter("feed_open_m", "Open coordinate of the linear feed door", "m"),
    Parameter("feed_closed_m", "Closed coordinate of the linear feed door", "m"),
    Parameter("feed_force_limit_n", "Normal operation force upper limit of the linear feed door", "N", minimum=1e-06),
    Parameter("feed_position_gain_n_m", "Position gain of the linear feed door", "N/m", minimum=1e-06),
    Parameter("feed_position_damping_n_s_m", "Operation damping of the linear feed door", "N s/m", minimum=0),
    Parameter("feed_open_rad", "Open coordinate of the rotary feed door", "rad"),
    Parameter("feed_closed_rad", "Closed coordinate of the rotary feed door", "rad"),
    Parameter(
        "feed_gate_torque_limit_nm", "Operation torque upper limit of the rotary feed door", "N m", minimum=1e-06
    ),
    Parameter("feed_gate_gain_nm_rad", "Position gain of the rotary feed door", "N m/rad", minimum=1e-06),
    Parameter(
        "feed_gate_damping_nm_s_rad", "Operation damping of the rotary feed door", "N m s/rad", minimum=0
    ),
    Parameter(
        "phase_s", "Duration of one operation/observation phase; frozen per normal operation before the run", "s", minimum=0.01
    ),
    Parameter("coin_count", "Total number of pre-loaded mixed coins, integer at least 2", "1", minimum=2),
    Parameter(
        "coin_kind_count", "Number of mixed coin types; at least one coin of each type, integer at least 2", "1", minimum=2
    ),
    Parameter("feed_speed_rad_s", "Normal feed drive speed", "rad/s", minimum=1e-06),
    Parameter("collection_out_m", "Normal removal coordinate of the collection container", "m", minimum=1e-06),
    Parameter("collection_home_m", "Return coordinate of the collection container", "m"),
    Parameter("collection_tol_m", "In-position tolerance of the collection container", "m", minimum=0),
    Parameter(
        "feed_effort_limit", "Normal operation upper limit: real feed mechanical input", "N m", minimum=1e-06
    ),
    Parameter(
        "feed_gain", "Velocity control gain: real feed mechanical input", "N m s/rad", minimum=1e-06
    ),
    Parameter("feed_damping", "Velocity damping: real feed mechanical input", "N m s/rad", minimum=0),
    Parameter(
        "collection_effort_limit",
        "Normal operation upper limit: normally removable collection container",
        "N",
        minimum=1e-06,
    ),
    Parameter(
        "collection_gain", "Position control gain: normally removable collection container", "N/m", minimum=1e-06
    ),
    Parameter(
        "collection_damping", "Velocity damping: normally removable collection container", "N s/m", minimum=0
    ),
)


def build(values):
    # A missing parameter raises an error immediately; the judge only binds objects and source observations and does not decide the pass threshold.
    motion = PARAMETERS[0].resolve(values)
    speed_fields = {
        "feed_speed_rad_s",
        "feed_effort_limit",
        "feed_gain",
        "feed_damping",
    }
    linear_fields = {
        "feed_open_m",
        "feed_closed_m",
        "feed_force_limit_n",
        "feed_position_gain_n_m",
        "feed_position_damping_n_s_m",
    }
    gate_fields = {
        "feed_open_rad",
        "feed_closed_rad",
        "feed_gate_torque_limit_nm",
        "feed_gate_gain_nm_rad",
        "feed_gate_damping_nm_s_rad",
    }
    selected = {
        "rotary_speed": speed_fields,
        "linear_gate": linear_fields,
        "rotary_gate_position": gate_fields,
    }[motion]
    unused = (speed_fields | linear_fields | gate_fields) - selected
    p = {
        item.name: item.resolve(values)
        for item in PARAMETERS
        if item.name not in unused
    }
    t = p["phase_s"]

    def drive(port, start, end, target):
        # Finite-force position operation of the real input end; no desired trajectory is set for the output part.
        return Action(
            port,
            start,
            end,
            "position",
            target,
            p[port + "_effort_limit"],
            gain=p[port + "_gain"],
            damping=p[port + "_damping"],
        )

    def w(name, start, end):
        # Fixed numeric times are expanded into the DSL, and the common runner saves the actual samples at the boundaries.
        return f"window(signal('{name}'), {start}, {end})"

    if (
        any(int(p[k]) != p[k] for k in ("coin_count", "coin_kind_count"))
        or p["coin_count"] < p["coin_kind_count"]
    ):
        raise ValueError("The coin count and number of types must be integers, with at least one coin of each type")
    ids = ("W11-F01", "W11-F07")
    if motion == "rotary_speed":
        actions = (
            Action(
                "feed",
                0,
                2 * t,
                "speed",
                p["feed_speed_rad_s"],
                p["feed_effort_limit"],
                gain=p["feed_gain"],
                damping=p["feed_damping"],
            ),
            drive("collection", 3 * t, 4 * t, p["collection_out_m"]),
            drive("collection", 4 * t, 5 * t, p["collection_home_m"]),
            Action(
                "feed",
                5 * t,
                8 * t,
                "speed",
                p["feed_speed_rad_s"],
                p["feed_effort_limit"],
                gain=p["feed_gain"],
                damping=p["feed_damping"],
            ),
        )
    else:
        # Closing the original feed door is the pause operation of this source; it does not directly drive the coins or the counting drum.
        if motion == "linear_gate":
            opened, closed = p["feed_open_m"], p["feed_closed_m"]
            effort, gain, damping = (
                p["feed_force_limit_n"],
                p["feed_position_gain_n_m"],
                p["feed_position_damping_n_s_m"],
            )
        else:
            opened, closed = p["feed_open_rad"], p["feed_closed_rad"]
            effort, gain, damping = (
                p["feed_gate_torque_limit_nm"],
                p["feed_gate_gain_nm_rad"],
                p["feed_gate_damping_nm_s_rad"],
            )
        if opened == closed:
            raise ValueError("The feed door open/closed positions must differ")
        actions = (
            Action(
                "feed", 0, 2 * t, "position", opened, effort, gain=gain, damping=damping
            ),
            Action(
                "feed",
                2 * t,
                5 * t,
                "position",
                closed,
                effort,
                gain=gain,
                damping=damping,
            ),
            drive("collection", 3 * t, 4 * t, p["collection_out_m"]),
            drive("collection", 4 * t, 5 * t, p["collection_home_m"]),
            Action(
                "feed",
                5 * t,
                8 * t,
                "position",
                opened,
                effort,
                gain=gain,
                damping=damping,
            ),
        )
    checks = [
        Check(
            "entered_all",
            ("W11-F01",),
            f"last(signal('coins.entered')) == {p['coin_count']}",
            "All pre-loaded mixed coins actually enter",
        ),
        Check(
            "exited_all",
            ("W11-F01", "W11-F07"),
            f"last(signal('coins.exited')) == {p['coin_count']}",
            "Every coin actually passes through an outlet, with none missed or jammed",
        ),
        Check(
            "no_wrong_route",
            ("W11-F01",),
            "max(signal('coins.wrong_route')) == 0",
            "Each coin enters the correct outlet according to its coin identity",
        ),
        Check(
            "no_duplicate", ids, "max(signal('coins.duplicate')) == 0", "Each coin is counted only once"
        ),
        Check(
            "counter_matches",
            ids,
            "last(signal('counter.total')) == last(signal('coins.exited'))",
            "The number actually coming out matches the native total reading",
        ),
        Check(
            "initial_count",
            ("W11-F01",),
            "first(signal('counter.total')) == 0",
            "Starts from an empty count state",
        ),
        Check(
            "before_pause",
            ("W11-F07",),
            f"last({w('coins.exited',0,2*t)}) > 0",
            "Actually sorted before the pause",
        ),
        Check(
            "pause",
            ("W11-F07",),
            f"span({w('counter.total',2.5*t,3*t)}) == 0",
            "Count is stable after feeding stops",
        ),
        Check(
            "take_out",
            ("W11-F07",),
            f"abs(last({w('collection.position_m',3*t,4*t)})-{p['collection_out_m']}) <= {p['collection_tol_m']}",
            "Remove the container in the normal way",
        ),
        Check(
            "coins_removed",
            ("W11-F07",),
            f"last({w('collection.removed_count',3*t,5*t)}) > 0",
            "Collected coins are actually taken away",
        ),
        Check(
            "put_back",
            ("W11-F07",),
            f"abs(last({w('collection.position_m',4*t,5*t)})-{p['collection_home_m']}) <= {p['collection_tol_m']}",
            "Collection container can be put back and used again",
        ),
        Check(
            "resume",
            ("W11-F07",),
            f"last({w('coins.exited',5*t,8*t)})-first({w('coins.exited',5*t,8*t)}) > 0",
            "Remaining coins are indeed processed after feeding resumes",
        ),
    ]
    for i in range(int(p["coin_kind_count"])):
        checks += [
            Check(
                f"kind_{i}",
                ids,
                f"last(signal('counter.kind_{i}')) == last(signal('coins.kind_{i}.exited'))",
                "Native reading of each coin type matches the number at its real correct outlet",
            ),
            Check(
                f"mixed_{i}",
                ("W11-F01",),
                f"last(signal('coins.kind_{i}.exited')) > 0",
                "All intended coin types are indeed processed",
            ),
        ]
    return Template(
        "W11",
        ids,
        (),
        (Trial("feed_pause_remove_resume", 8 * t, actions, tuple(checks)),),
        description=__doc__,
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
