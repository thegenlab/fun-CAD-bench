"""Evaluate one design and one binding for one task. No model is called.

    result = evaluate(25, "my/design", "my/binding", "out")

The design directory holds scene.json, the solids it names and a parts inventory. The binding directory
holds binding.py and parameter_sources.json. Both are untrusted code and data: by default every program
that touches them runs inside the offline compute sandbox, with no network and only these files in view.
`sandbox=False` runs them as ordinary local processes; that is for a submitter's own files on their own
machine, and the result says so.

The output directory is laid out as a Harness workspace, because that is what the sandbox grants files by:

    OUT/task-NN.json                          the verdict of this evaluation
    OUT/.runtime_runs/projects/task-NN/       the copied design, template, binding and all evidence
"""
from __future__ import annotations

from datetime import datetime, timezone
import hashlib
import os
from pathlib import Path
import shutil

from simulation_ready_cad_workflow.validation_pipeline.runtime.bounded_subprocess import run_bounded_subprocess
from simulation_ready_cad_workflow.validation_pipeline.slim_harness import host_mode, template_evaluation as core

from . import BENCHMARK, VERSION, tasks

SIMULATION_SECONDS = 3600          # per trial; the 300 s limit of the Harness track belongs to a run
CONFIG_ENV, CHRONO_ENV = "CADHARNESS_SANDBOX_CONFIG", "SIMREADY_PYCHRONO_EXECUTABLE"
CODE_ROOT = Path(__file__).resolve().parent.parent
IGNORED = shutil.ignore_patterns("__pycache__", ".git", ".runtime_runs")
NO_SANDBOX = ("The offline compute sandbox is not installed or not configured (%s). Install it, or pass "
              "--no-sandbox to run your own design and binding as ordinary local programs")


def tree_digest(directory):
    """One sha256 over the relative paths and contents of a directory's files."""
    digest = hashlib.sha256()
    for path in sorted(p for p in core.retained_files(directory)):
        digest.update(path.relative_to(directory).as_posix().encode() + b"\0")
        digest.update(hashlib.sha256(path.read_bytes()).digest())
    return digest.hexdigest()


def submitted(directory, required, what):
    directory = Path(directory).resolve()
    if not (directory / required).is_file():
        raise ValueError(f"The {what} directory must contain {required}: {directory}")
    links = [str(p) for p in directory.rglob("*") if p.is_symlink()]
    if links:
        raise ValueError(f"The {what} directory must not contain symbolic links: {links[0]}")
    return directory


def sandbox_profile(workspace):
    """Check that the offline compute sandbox can be used; raises ValueError saying why not."""
    try:
        from simulation_ready_cad_workflow.validation_pipeline.benchmark_sandbox import formal_compute
    except ImportError:
        raise ValueError(NO_SANDBOX % "this distribution carries no sandbox") from None
    try:
        return formal_compute._profile(Path(workspace))
    except (OSError, ValueError, KeyError) as error:
        raise ValueError(NO_SANDBOX % f"{CONFIG_ENV}: {error}") from None


class SubmissionHost(core.Host):
    """A submitted binding is delivered once; nothing can be asked of its author during the evaluation."""
    fillings = 1

    def __init__(self, workspace, project, attempt, task, binding, *, sandbox, chrono_python, simulation_seconds):
        super().__init__(project / "runs/r01/design/scene.json", attempt,
                         project / "template_source" / task.template.name, task.request)
        self.workspace, self.project_dir, self.binding, self.sandbox = workspace, project, binding, sandbox
        self.chrono_python, self.physics_timeout_seconds = chrono_python, simulation_seconds

    def compute(self, argv, timeout, request):
        env = {**os.environ, "PYTHONPATH": os.pathsep.join(
            [str(CODE_ROOT), *filter(None, [os.environ.get("PYTHONPATH")])])}
        env.pop("SIMREADY_CONSTRUCTION_PROJECT", None)
        options = {"timeout_seconds": timeout, "max_rss_bytes": "auto", "env": env, "cwd": self.workspace,
                   "experimental_no_timeout": timeout is None}
        if not self.sandbox:
            return run_bounded_subprocess(argv, **options)
        from simulation_ready_cad_workflow.validation_pipeline.benchmark_sandbox.formal_compute import run_compute
        return run_compute(argv, workspace=self.workspace, project=self.project_dir,
                           inputs=[self.source.parent, request], outputs=[self.attempt], **options)

    def frozen_files(self):
        return [self.project_dir / "task.md", self.project_dir / "mode.json"]

    def obtain_binding(self, filling, context, feedback):
        shutil.copytree(self.binding, context["binding_dir"], dirs_exist_ok=True, ignore=IGNORED)
        return {"status": "ready", "provider": "submission",
                "summary": "The submitted binding, unchanged", "binding_sha256": tree_digest(self.binding)}


def evaluate(task, design, binding, out, *, sandbox=True, chrono_python=None, simulation_seconds=SIMULATION_SECONDS):
    """Evaluate a design and a binding for a task into the workspace `out`; returns the verdict record."""
    workspace = Path(out).resolve()
    host_mode.refuse_benchmark(workspace, sandbox=sandbox)
    from simulation_ready_cad_workflow.validation_pipeline.runtime.file_lock import lock_file

    task = task if isinstance(task, tasks.Task) else tasks.resolve(task)
    design = submitted(design, "scene.json", "design")
    binding = submitted(binding, "binding.py", "binding")
    chrono_python = chrono_python or os.environ.get(CHRONO_ENV)
    if not chrono_python or not Path(chrono_python).is_file():
        raise ValueError(f"Name the PyChrono interpreter with --chrono-python or {CHRONO_ENV}")
    name = "task-%02d" % task.id
    project = workspace / ".runtime_runs/projects" / name
    if (workspace / (name + ".json")).is_file():
        raise FileExistsError(f"Task {task.id} was already evaluated in {workspace}; use a new output directory")
    if sandbox:
        sandbox_profile(workspace)
    project.parent.mkdir(parents=True, exist_ok=True)
    with (project.parent / (name + ".lock")).open("w") as lock:
        try:
            lock_file(lock.fileno(), blocking=False)
        except OSError:
            raise FileExistsError(f"Task {task.id} is being evaluated in {workspace} by another process") from None
        # A project without a verdict was left by an evaluation that was interrupted: it starts again.
        shutil.rmtree(project, ignore_errors=True)
        return _evaluate(task, design, binding, workspace, project, sandbox=sandbox,
                         chrono_python=chrono_python, simulation_seconds=simulation_seconds)


def _evaluate(task, design, binding, workspace, project, *, sandbox, chrono_python, simulation_seconds):
    name = project.name
    kind = "none"       # full, shared-proc (a container's /proc shared) or gvisor (formal_compute.sandbox_kind)
    if sandbox:
        from simulation_ready_cad_workflow.validation_pipeline.benchmark_sandbox.formal_compute import sandbox_kind
        kind = sandbox_kind(workspace)
    attempt = project / "runs/r01/template_runs/a001"
    attempt.mkdir(parents=True)
    shutil.copytree(design, project / "runs/r01/design", ignore=IGNORED)
    (project / "template_source").mkdir()
    template = project / "template_source" / task.template.name
    shutil.copy2(task.template, template)
    (project / "task.md").write_text(task.request, encoding="utf-8")
    # The compute sandbox reads these two records to decide which files a program may see.
    core.write_json_atomic(project / "mode.json", {
        "mode": "benchmark", "family": task.family, "template_file": str(template),
        "template_sha256": hashlib.sha256(template.read_bytes()).hexdigest()})
    core.write_json_atomic(project / "workflow.json", {
        "schema_version": "slim_harness_workflow_v1", "revision": 1, "phase": "evaluation",
        "request": {"mode": "benchmark", "evaluator": BENCHMARK + " " + VERSION, "task": task.id}})
    host = SubmissionHost(workspace, project, attempt, task, binding, sandbox=sandbox,
                          chrono_python=str(Path(chrono_python).resolve()), simulation_seconds=simulation_seconds)
    result = core.evaluate(host)
    record = {
        "benchmark": BENCHMARK, "version": VERSION, "task": task.id, "family": task.family,
        "status": "passed" if result["status"] == "PASS" else "not_passed",
        # PASS and NEEDS_REVISION are verdicts on the mechanism. EVIDENCE_REQUIRED means the binding could
        # not be run as delivered; HARNESS_ERROR means the evaluation itself failed. Neither is a pass.
        "evaluation": result["status"], "issues": result["issues"],
        "tests": [{"id": row["test_id"], "execution": row.get("execution_status"),
                   "functional_pass": bool(row.get("physical_pass")),
                   "geometry_pass": row.get("geometry_audit", {}).get("passed") is True} for row in result["tests"]],
        "trials_planned": len(result["tests"]) + len(result["unrun_tests"]),
        "execution": "sandbox" if sandbox else "local", "sandbox": kind,
        "simulation_timeout_seconds": simulation_seconds,
        "design_sha256": tree_digest(design), "binding_sha256": tree_digest(binding),
        "evidence": str(attempt.relative_to(workspace)),
        "evaluated_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
    }
    core.write_json_atomic(workspace / (name + ".json"), record)
    return record

