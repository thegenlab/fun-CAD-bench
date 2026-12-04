"""Evaluate a whole submission: one design and one binding per task.

    SUBMISSION/tasks/task-NN/design/     scene.json, solids, parts inventory, CAD source
    SUBMISSION/tasks/task-NN/binding/    binding.py, parameter_sources.json
    SUBMISSION/metadata.yaml             the leaderboard entry (not read here)

Each task is evaluated in its own process. Running the same command again continues: tasks that already
have a verdict in the output directory are not evaluated again. A verdict there that belongs to another
design or binding is refused, so that it is never reported for this submission.
"""
from __future__ import annotations

from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import random
import subprocess
import sys

from simulation_ready_cad_workflow.validation_pipeline.slim_harness import host_mode

from . import BENCHMARK, VERSION, tasks


def submitted_tasks(submission, count):
    root = Path(submission) / "tasks"
    return [task for task in range(1, count + 1)
            if (root / ("task-%02d" % task) / "design/scene.json").is_file()
            and (root / ("task-%02d" % task) / "binding/binding.py").is_file()]


def command(submission, task, out, *, sandbox, chrono_python, simulation_seconds):
    directory = Path(submission) / "tasks" / ("task-%02d" % task)
    argv = [sys.executable, "-P", "-m", "funcadbench", "eval", "--task", str(task),
            "--design", str(directory / "design"), "--binding", str(directory / "binding"), "-o", str(out)]
    if not sandbox:
        argv.append("--no-sandbox")
    if chrono_python:
        argv += ["--chrono-python", str(chrono_python)]
    if simulation_seconds:
        argv += ["--simulation-timeout", str(simulation_seconds)]
    return argv


def evaluate(submission, out, *, selection="all", sample=None, seed=None, jobs=1, sandbox=True,
             chrono_python=None, simulation_seconds=None, official=False, launch=None, announce=print):
    """Evaluate the selected submitted tasks and write the results file; returns the summary."""
    submission, out = Path(submission).resolve(), Path(out).resolve()
    host_mode.refuse_benchmark(out, sandbox=sandbox)
    count = len(tasks.index())
    present = submitted_tasks(submission, count)
    if not present:
        raise ValueError(f"No task with design/scene.json and binding/binding.py under {submission / 'tasks'}")
    chosen = [task for task in tasks.parse(selection, count) if task in present]
    if sample is not None:
        if seed is None:
            raise ValueError("--sample needs --seed, so that the sample can be stated and repeated")
        chosen = sorted(random.Random(seed).sample(chosen, min(sample, len(chosen))))
    from .evaluation import tree_digest
    other = []
    for task in chosen:
        verdict, directory = out / ("task-%02d.json" % task), submission / "tasks" / ("task-%02d" % task)
        if verdict.is_file():
            record = json.loads(verdict.read_text(encoding="utf-8"))
            if (record.get("design_sha256"), record.get("binding_sha256")) != (
                    tree_digest(directory / "design"), tree_digest(directory / "binding")):
                other.append(task)
    if other:
        raise ValueError(f"{out} already holds verdicts of other designs or bindings for task(s) "
                         + ", ".join(map(str, other)) + ". Evaluate into a new directory")
    out.mkdir(parents=True, exist_ok=True)
    (out / "logs").mkdir(exist_ok=True)
    code_root = Path(__file__).resolve().parent.parent

    def one(task):
        verdict = out / ("task-%02d.json" % task)
        if not verdict.is_file():
            argv = command(submission, task, out, sandbox=sandbox, chrono_python=chrono_python,
                           simulation_seconds=simulation_seconds)
            env = {**os.environ, "PYTHONPATH": os.pathsep.join(
                [str(code_root), *filter(None, [os.environ.get("PYTHONPATH")])])}
            with (out / "logs" / ("task-%02d.log" % task)).open("wb") as log:
                (launch or subprocess.run)(argv, cwd=code_root, env=env, stdin=subprocess.DEVNULL, stdout=log,
                                           stderr=subprocess.STDOUT)
        record = json.loads(verdict.read_text(encoding="utf-8")) if verdict.is_file() else None
        announce("task %2d: %s" % (task, record["status"] + " (" + record["evaluation"] + ")" if record
                                   else "not evaluated, see logs/task-%02d.log" % task))
        return task, record

    with ThreadPoolExecutor(max_workers=max(1, jobs)) as pool:
        records = dict(pool.map(one, chosen))
    evaluated = [task for task in chosen if records[task]]
    failed = [task for task in chosen if not records[task]]
    passed = [task for task in evaluated if records[task]["status"] == "passed"]
    summary = {"benchmark": BENCHMARK, "version": VERSION, "submitted": present, "evaluated": evaluated,
               "not_evaluated": failed, "passed": passed, "execution": "sandbox" if sandbox else "local",
               **({"sample": {"size": sample, "seed": seed}} if sample is not None else {})}
    if official:
        # The maintainers' verdicts for exactly the tasks they evaluated.
        rows = {str(task): {"status": records[task]["status"]} for task in evaluated}
        name = "official.json"
    else:
        # A submitter's results cover every task; a task that was not submitted or not evaluated did not pass.
        rows = {str(task): {"status": "passed" if task in passed else "not_passed"} for task in range(1, count + 1)}
        name = "results.json"
    (out / name).write_text(json.dumps({**summary, "results": rows}, indent=1) + "\n", encoding="utf-8")
    return {**summary, "results_file": str(out / name), "complete": not failed}
