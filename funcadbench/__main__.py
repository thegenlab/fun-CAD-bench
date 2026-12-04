"""Command line of FunCADBench. See the package docstring."""
from __future__ import annotations

import argparse
import json
from pathlib import Path
import shutil
import sys

from simulation_ready_cad_workflow.validation_pipeline.slim_harness import host_mode

from . import tasks


def parser():
    main = argparse.ArgumentParser(prog="funcadbench", description="FunCADBench tasks and evaluation (no model is called)")
    commands = main.add_subparsers(dest="command", required=True)
    commands.add_parser("tasks", help="List the tasks")
    one = commands.add_parser("task", help="Show one task, or copy its files to a directory")
    one.add_argument("task", help="Task number 1-46")
    one.add_argument("--out", type=Path, help="Write request.md, template.py and requirements.json here")

    def evaluation_options(sub):
        sub.add_argument("-o", "--output", type=Path, required=True, help="Output directory")
        sub.add_argument("--no-sandbox", action="store_true",
                         help="Run the design and binding code as ordinary local programs (your own files only)")
        sub.add_argument("--chrono-python", help="PyChrono interpreter; default $SIMREADY_PYCHRONO_EXECUTABLE")
        sub.add_argument("--simulation-timeout", type=float, default=None, help="Seconds per trial; default 3600")

    single = commands.add_parser("eval", help="Evaluate one design and binding for one task")
    single.add_argument("-t", "--task", required=True)
    single.add_argument("--design", type=Path, required=True, help="Directory with scene.json and the solids")
    single.add_argument("--binding", type=Path, required=True, help="Directory with binding.py and parameter_sources.json")
    evaluation_options(single)
    whole = commands.add_parser("evaluate", help="Evaluate a submission: tasks/task-NN/{design,binding}")
    whole.add_argument("submission", type=Path)
    whole.add_argument("-t", "--tasks", default="all", help="Task numbers, e.g. 25 or 1-10,25; default all submitted")
    whole.add_argument("-j", "--jobs", type=int, default=1, help="Tasks in parallel")
    whole.add_argument("--sample", type=int, help="Evaluate a random sample of this many of the selected tasks")
    whole.add_argument("--seed", type=int, help="Seed of the sample")
    whole.add_argument("--official", action="store_true",
                       help="Write official.json (the maintainers' verdicts for the evaluated tasks) instead of results.json")
    evaluation_options(whole)
    # The installation belongs to the evaluation core; these are its two commands under this program's name.
    from simulation_ready_cad_workflow.validation_pipeline.slim_harness import bench_setup
    bench_setup.add_setup_arguments(commands.add_parser("setup", help="Install or complete the environments and the sandbox"))
    bench_setup.add_doctor_arguments(commands.add_parser("doctor", help="Check the installation; calls no model"))
    return main


def main(argv=None):
    args = parser().parse_args(argv)
    try:
        host_mode.refuse_benchmark(getattr(args, "output", None), sandbox=not getattr(args, "no_sandbox", False))
        if args.command in ("setup", "doctor"):
            from simulation_ready_cad_workflow.validation_pipeline.slim_harness import bench_setup
            printed, code = (bench_setup.run_setup if args.command == "setup" else bench_setup.run_doctor)(args)
            print(json.dumps(printed, indent=1))
            return code
        if args.command == "tasks":
            for row in tasks.index():
                print("%2d  %-5s %s" % (row["id"], row["family"], row["name"]))
            return 0
        if args.command == "task":
            task = tasks.resolve(args.task)
            if args.out is None:
                print(task.request)
                return 0
            args.out.mkdir(parents=True, exist_ok=True)
            (args.out / "request.md").write_text(task.request, encoding="utf-8")
            shutil.copyfile(task.template, args.out / "template.py")
            shutil.copyfile(task.requirements, args.out / "requirements.json")
            print(json.dumps({"task": task.id, "name": task.name, "directory": str(args.out)}))
            return 0
        options = {"sandbox": not args.no_sandbox, "chrono_python": args.chrono_python}
        if args.command == "eval":
            from .evaluation import SIMULATION_SECONDS, evaluate
            record = evaluate(args.task, args.design, args.binding, args.output,
                              simulation_seconds=args.simulation_timeout or SIMULATION_SECONDS, **options)
            print(json.dumps({key: record[key] for key in ("task", "status", "evaluation", "execution", "evidence")}))
            return 0 if record["status"] == "passed" else 1
        from .submission import evaluate
        summary = evaluate(args.submission, args.output, selection=args.tasks, sample=args.sample, seed=args.seed,
                           jobs=args.jobs, simulation_seconds=args.simulation_timeout, official=args.official, **options)
        print(json.dumps(summary))
        return 0 if summary["complete"] else 2
    except (ValueError, FileNotFoundError, FileExistsError, host_mode.BenchmarkNeedsSandbox) as error:
        print("funcadbench: " + str(error), file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
