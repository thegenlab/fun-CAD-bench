# Fixed continuous usage process; each check reads the real state, and the judge may not delete tasks or fill in pass values.
from math import pi
from benchmark_templates.runtime import Parameter, Action, Check, Trial, Template, run_cli

PARAMETERS = (
    Parameter("phase_s", "Operation time per dialing/pull-out/insertion", "s", minimum=0.001),
    Parameter("dial_nm", "Upper limit of normal operating torque for a single combination wheel", "N m", minimum=0.001),
    Parameter("dial_gain", "Dial position gain", "N m/rad", minimum=0.001),
    Parameter("dial_damping", "Dial input damping", "N m s/rad", minimum=0.0),
    Parameter("dial_tol_rad", "Tolerance for combination wheel in-position and drift of unoperated wheels", "rad", minimum=0.0),
    Parameter("wrong_separation_rad", "Minimum source wheel angle gap between a wrong code and the correct code", "rad", minimum=1e-06),
    Parameter("bolt_open_m", "Normal pulled-out coordinate of the lock bolt", "m", minimum=1e-06),
    Parameter("bolt_force_n", "Maximum operating force for normal bolt pull-out", "N", minimum=0.001),
    Parameter("bolt_gain", "Lock bolt position control gain", "N/m", minimum=0.001),
    Parameter("bolt_damping", "Lock bolt input damping", "N s/m", minimum=0.0),
    Parameter("bolt_tol_m", "Tolerance for unlock/insert-back in position", "m", minimum=0.0),
    Parameter("blocked_limit_m", "Allowed lock bolt play under a wrong code", "m", minimum=0.0),
    Parameter("correct_0_rad", "Source actual wheel angle of the correct 1st digit", "rad", minimum=0.0),
    Parameter("wrong_0_rad", "Source actual wheel angle of the explicitly wrong 1st digit", "rad", minimum=0.0),
    Parameter("correct_1_rad", "Source actual wheel angle of the correct 2nd digit", "rad", minimum=0.0),
    Parameter("wrong_1_rad", "Source actual wheel angle of the explicitly wrong 2nd digit", "rad", minimum=0.0),
    Parameter("correct_2_rad", "Source actual wheel angle of the correct 3rd digit", "rad", minimum=0.0),
    Parameter("wrong_2_rad", "Source actual wheel angle of the explicitly wrong 3rd digit", "rad", minimum=0.0),
)


def build(p):
    t = p["phase_s"]
    tasks = ("BM18-F01", "BM18-F04", "BM18-F05")
    correct = [p[f"correct_{i}_rad"] for i in range(3)]
    wrong = [p[f"wrong_{i}_rad"] for i in range(3)]
    for good, bad in zip(correct, wrong):
        d = abs(good - bad) % (2 * pi)
        if min(d, 2 * pi - d) < p["wrong_separation_rad"]:
            raise ValueError("A single wrong code must be a different valid code position on the source code wheel")

    def dial(i, a, b, target):
        return Action(
            f"dial_{i}",
            a,
            b,
            "position",
            target,
            p["dial_nm"],
            gain=p["dial_gain"],
            damping=p["dial_damping"],
        )

    def bolt(a, b, target):
        return Action(
            "bolt",
            a,
            b,
            "position",
            target,
            p["bolt_force_n"],
            gain=p["bolt_gain"],
            damping=p["bolt_damping"],
        )

    actions = [dial(i, 0, t, wrong[i]) for i in range(3)]
    checks = [
        Check(
            "initial_bolt",
            (tasks[1],),
            f"abs(first(signal('bolt.position_m'))) <= {p['bolt_tol_m']}",
            "The source initial latch bolt is at the inserted position",
        )
    ]
    # Starting from three explicit misalignments, set each digit correct one by one and observe that the other two digits cannot follow.
    for i in range(3):
        a = (i + 1) * t
        actions.append(dial(i, a, a + t, correct[i]))
        checks.append(
            Check(
                f"dial_{i}_target",
                (tasks[0],),
                f"abs(last(window(signal('dial_{i}.angle_rad'), {a}, {a+t}))-{correct[i]}) <= {p['dial_tol_rad']}",
                "The operated wheel does reach the correct code position",
            )
        )
        checks.append(
            Check(
                f"dial_{i}_moved",
                (tasks[0],),
                f"span(window(signal('dial_{i}.angle_rad'), {a}, {a+t})) >= {p['wrong_separation_rad']}",
                "Independent adjustment does produce source wheel rotation",
            )
        )
        for j in range(3):
            if j != i:
                checks.append(
                    Check(
                        f"independent_{i}_{j}",
                        (tasks[0],),
                        f"span(window(signal('dial_{j}.angle_rad'), {a}, {a+t})) <= {p['dial_tol_rad']}",
                        "Code wheels not operated do not follow",
                    )
                )
    actions += [bolt(4 * t, 5 * t, p["bolt_open_m"]), bolt(5 * t, 6 * t, 0)]
    actions += [dial(i, 6 * t, 7 * t, wrong[i]) for i in range(3)]
    actions += [bolt(7 * t, 8 * t, p["bolt_open_m"])]
    actions += [dial(i, (8 + i) * t, (9 + i) * t, correct[i]) for i in range(3)]
    actions += [bolt(11 * t, 12 * t, p["bolt_open_m"])]
    checks += [
        Check(
            "first_open",
            (tasks[1],),
            f"abs(last(window(signal('bolt.position_m'), {4*t}, {5*t}))-{p['bolt_open_m']}) <= {p['bolt_tol_m']}",
            "First unlock with the correct code",
        ),
        Check(
            "insert_back",
            (tasks[1],),
            f"abs(last(window(signal('bolt.position_m'), {5*t}, {6*t}))) <= {p['bolt_tol_m']}",
            "Actually insert the latch bolt back",
        ),
        Check(
            "scrambled_locked",
            (tasks[1],),
            f"max(window(signal('bolt.position_m'), {7*t}, {8*t})) <= {p['blocked_limit_m']}",
            "After scrambling the code, normal bolt extraction is still blocked",
        ),
        Check(
            "second_open",
            (tasks[1],),
            f"abs(last(signal('bolt.position_m'))-{p['bolt_open_m']}) <= {p['bolt_tol_m']}",
            "Unlock again after setting the correct code again",
        ),
    ]
    trials = [
        Trial(
            "independence_and_complete_use",
            12 * t,
            tuple(actions),
            tuple(checks),
            "The same lock and state are kept through the whole process, with no rebuilt fake reset",
        )
    ]
    # The three single-wrong-code cases are three fixed mandatory conditions, not chosen by the binding.
    for bad_index in range(3):
        values = correct.copy()
        values[bad_index] = wrong[bad_index]
        a = [dial(i, 0, t, values[i]) for i in range(3)] + [bolt(t, 2 * t, p["bolt_open_m"])]
        c = [
            Check(
                f"code_{i}",
                (tasks[2],),
                f"abs(last(window(signal('dial_{i}.angle_rad'), 0, {t}))-{values[i]}) <= {p['dial_tol_rad']}",
                "The actual code wheels meet the premise that this one digit alone is set wrong",
            )
            for i in range(3)
        ]
        c += [
            Check(
                "initial_inserted",
                (tasks[2],),
                f"abs(first(signal('bolt.position_m'))) <= {p['bolt_tol_m']}",
                "The latch bolt is initially fully inserted",
            ),
            Check(
                "wrong_blocked",
                (tasks[2],),
                f"max(window(signal('bolt.position_m'), {t}, {2*t})) <= {p['blocked_limit_m']}",
                "The same normal unlocking force cannot extract the latch bolt with a wrong code",
            ),
        ]
        trials.append(Trial(f"only_digit_{bad_index+1}_wrong", 2 * t, tuple(a), tuple(c)))
    return Template(
        "BM18",
        tasks,
        ("dial_0.angle_rad", "dial_1.angle_rad", "dial_2.angle_rad", "bolt.position_m"),
        tuple(trials),
        description="Three independent wheel adjustments, a full relock and reopen, and rejection of three single-wrong-code cases",
    )


if __name__ == "__main__":
    run_cli(build, PARAMETERS)
