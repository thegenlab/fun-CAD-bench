"""Offline tests of the benchmark package: no model, no CAD kernel, no simulation, no sandbox."""
from contextlib import redirect_stderr
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from funcadbench import evaluation, submission, tasks
from simulation_ready_cad_workflow.validation_pipeline.slim_harness import host_mode

CORE = "simulation_ready_cad_workflow.validation_pipeline."
HARNESS_ONLY = ("cold_start", "dashboard", "trajectory", "react_loop", "hf_sync", "slim_harness.workflow",
                "slim_harness.template_workflow", "slim_harness.modes", "slim_harness.budget", "slim_harness.cli",
                "slim_harness.construction", "slim_harness.construction_budget", "slim_harness.bench",
                "slim_harness.publication", "slim_harness.rejudge")


def write(path, value):
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    Path(path).write_text(json.dumps(value), encoding="utf-8")


class TaskTests(unittest.TestCase):
    def test_a_task_is_found_by_number_or_family(self):
        task = tasks.resolve(25)
        self.assertEqual((task.id, task.family, tasks.resolve("bm25").id), (25, "BM25", 25))
        self.assertTrue(task.template.is_file() and task.request.strip())
        self.assertEqual(len(tasks.index()), 46)
        with self.assertRaisesRegex(ValueError, "Unknown FunCADBench task"):
            tasks.resolve(47)

    def test_missing_task_data_is_reported_as_such(self):
        with tempfile.TemporaryDirectory() as empty, patch.dict("os.environ", {tasks.DATA_ENV: empty}):
            self.assertIsNone(tasks.data_root(required=False))
            with self.assertRaisesRegex(FileNotFoundError, "task data is not installed"):
                tasks.data_root()

    def test_task_lists(self):
        self.assertEqual(tasks.parse("1-3,25", 46), [1, 2, 3, 25])
        self.assertEqual(len(tasks.parse("all", 46)), 46)
        for bad in ("0", "47", "a", "3-"):
            with self.assertRaises(ValueError):
                tasks.parse(bad, 46)


class Fixture(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.design, self.binding, self.out = self.root / "design", self.root / "binding", self.root / "out"
        self.design.mkdir()
        self.binding.mkdir()
        (self.design / "part.step").write_text("fixture; never opened by CAD")
        write(self.design / "scene.json", {"schema_version": "slim_scene_v1", "units": "m",
                                           "bodies": [{"id": "part", "source": "part.step"}]})
        (self.binding / "binding.py").write_text("# submitted")
        write(self.binding / "parameter_sources.json", {})
        self.chrono = self.root / "chrono-python"
        self.chrono.write_text("")


@unittest.skipIf(host_mode.native_windows(), "FunCADBench runs on Linux and WSL2")
class EvaluationTests(Fixture):
    def setUp(self):
        super().setUp()
        self.calls, self.trial_status = [], "binding_or_execution_error"
        for target, value in ((CORE + "slim_harness.physical_parts.resolve_physical_part_inventory", lambda *a, **k: {}),
                              (CORE + "slim_harness.physical_parts.check_physical_part_inventory", lambda *a, **k: []),
                              (CORE + "slim_harness.template_evaluation.implementation_binding", lambda *a: {}),
                              ("funcadbench.evaluation.run_bounded_subprocess", self.program)):
            patcher = patch(target, value)
            patcher.start()
            self.addCleanup(patcher.stop)

    def program(self, argv, **options):
        operation, request = argv[-2], json.loads(Path(argv[-1]).read_text(encoding="utf-8"))
        self.calls.append((operation, options))
        output = Path(request["output"])
        if operation == "prepare":
            write(output / "prepared.json", {"bodies": [{"id": "part"}]})
            write(output / "geometry/geometry.json", {"bodies": [{"id": "part"}]})
        elif operation == "audit":
            write(output, {"passed": True})
        elif operation == "plan":
            self.assertEqual(Path(request["binding"]).read_text(), "# submitted")
            write(output, {"trials": [{"id": "only", "duration_s": 1.0, "checks": [{"id": "check"}]}]})
        elif operation == "precheck":
            write(output / "precheck.json", {"status": "ready"})
        elif operation == "run":
            write(output / "summary.json", {"trials": [{"id": "only", "status": self.trial_status, "checks": [],
                                                        "functional_pass": None, "error": "fixture"}]})
        return SimpleNamespace(returncode=0, stdout=b"", stderr=b"")

    def evaluate(self, **options):
        return evaluation.evaluate(3, self.design, self.binding, self.out, sandbox=False,
                                   chrono_python=self.chrono, **options)

    def test_a_design_and_binding_are_evaluated_into_a_workspace(self):
        record = self.evaluate(simulation_seconds=77)
        self.assertEqual([call[0] for call in self.calls], ["prepare", "audit", "plan", "precheck", "run"])
        self.assertEqual((record["task"], record["family"], record["status"], record["evaluation"], record["execution"]),
                         (3, "BM03", "not_passed", "EVIDENCE_REQUIRED", "local"))
        self.assertEqual(record["sandbox"], "none")
        self.assertEqual(record["tests"], [{"id": "only", "execution": "binding_or_execution_error",
                                            "functional_pass": False, "geometry_pass": False}])
        self.assertEqual(json.loads((self.out / "task-03.json").read_text()), record)
        project = self.out / ".runtime_runs/projects/task-03"
        self.assertEqual((project / "task.md").read_text(), tasks.resolve(3).request)
        self.assertEqual((project / "template_source/BM03.py").read_bytes(), tasks.resolve(3).template.read_bytes())
        self.assertTrue((self.out / record["evidence"] / "template-result.json").is_file())
        run = self.calls[-1][1]
        self.assertEqual((run["timeout_seconds"], run["cwd"]), (77, self.out.resolve()))
        self.assertEqual(Path(run["env"]["PYTHONPATH"].split(":")[0]), evaluation.CODE_ROOT)

    def test_an_output_directory_holds_one_evaluation_of_a_task(self):
        self.evaluate()
        with self.assertRaisesRegex(FileExistsError, "already evaluated"):
            self.evaluate()

    def test_an_interrupted_evaluation_starts_again_in_the_same_output_directory(self):
        stale = self.out / ".runtime_runs/projects/task-03/runs/r01/template_runs/a001"
        stale.mkdir(parents=True)                       # left by an evaluation that was killed
        (stale / "leftover.txt").write_text("partial")
        record = self.evaluate()
        self.assertEqual(record["evaluation"], "EVIDENCE_REQUIRED")
        self.assertFalse((stale / "leftover.txt").exists())
        self.assertTrue((stale / "template-result.json").is_file())

    def test_one_task_is_evaluated_by_one_process_at_a_time(self):
        import fcntl
        lock = self.out / ".runtime_runs/projects/task-03.lock"
        lock.parent.mkdir(parents=True)
        with lock.open("w") as held:
            fcntl.flock(held, fcntl.LOCK_EX)
            with self.assertRaisesRegex(FileExistsError, "another process"):
                self.evaluate()
        self.assertEqual(self.calls, [])

    def test_what_cannot_be_evaluated_is_refused_before_anything_is_written(self):
        with self.assertRaisesRegex(ValueError, "PyChrono interpreter"), patch.dict("os.environ", clear=False) as env:
            env.pop(evaluation.CHRONO_ENV, None)
            evaluation.evaluate(3, self.design, self.binding, self.out, sandbox=False)
        (self.binding / "link").symlink_to(self.design)
        with self.assertRaisesRegex(ValueError, "symbolic links"):
            self.evaluate()
        (self.binding / "link").unlink()
        (self.binding / "binding.py").unlink()
        with self.assertRaisesRegex(ValueError, "binding.py"):
            self.evaluate()
        self.assertFalse(self.out.exists())

    def test_the_sandbox_is_the_default_and_its_absence_is_an_error_not_a_fallback(self):
        with patch.dict("os.environ", {evaluation.CONFIG_ENV: str(self.root / "absent.json")}):
            with self.assertRaisesRegex(ValueError, "--no-sandbox"):
                evaluation.evaluate(3, self.design, self.binding, self.out, chrono_python=self.chrono)
        self.assertEqual(self.calls, [])
        self.assertFalse((self.out / ".runtime_runs/projects/task-03").exists())


@unittest.skipIf(host_mode.native_windows(), "FunCADBench runs on Linux and WSL2")
class SubmissionTests(Fixture):
    def setUp(self):
        super().setUp()
        self.submission, self.launched = self.root / "submission", []
        for task in (2, 3, 25):
            directory = self.submission / "tasks" / ("task-%02d" % task)
            write(directory / "design/scene.json", {})
            (directory / "binding").mkdir()
            (directory / "binding/binding.py").write_text("#")
        write(self.submission / "tasks/task-07/design/scene.json", {})   # no binding: not a submitted task

    def launch(self, argv, **options):
        task = int(argv[argv.index("--task") + 1])
        self.launched.append(task)
        if task != 25:   # task 25's evaluation crashes before it can write a verdict
            write(Path(argv[argv.index("-o") + 1]) / ("task-%02d.json" % task),
                  {"status": "passed" if task == 2 else "not_passed", "evaluation": "PASS" if task == 2 else "NEEDS_REVISION",
                   "design_sha256": evaluation.tree_digest(Path(argv[argv.index("--design") + 1])),
                   "binding_sha256": evaluation.tree_digest(Path(argv[argv.index("--binding") + 1]))})

    def evaluate(self, **options):
        return submission.evaluate(self.submission, self.out, sandbox=False, launch=self.launch,
                                   announce=lambda line: None, **options)

    def test_a_submitters_results_cover_every_task(self):
        summary = self.evaluate()
        self.assertEqual((summary["submitted"], summary["passed"], summary["not_evaluated"], summary["complete"]),
                         ([2, 3, 25], [2], [25], False))
        results = json.loads((self.out / "results.json").read_text())["results"]
        self.assertEqual((len(results), results["2"], results["3"], results["25"], results["7"]),
                         (46, {"status": "passed"}, {"status": "not_passed"}, {"status": "not_passed"}, {"status": "not_passed"}))

    def test_a_verdict_of_another_design_in_the_output_directory_is_refused(self):
        self.evaluate()
        (self.submission / "tasks/task-02/design/scene.json").write_text('{"changed": true}')
        self.launched.clear()
        with self.assertRaisesRegex(ValueError, r"other designs or bindings for task\(s\) 2\. Evaluate into a new directory"):
            self.evaluate()
        self.assertEqual(self.launched, [], "Nothing is evaluated, and the old verdict is not reported")

    def test_running_again_evaluates_only_what_has_no_verdict(self):
        self.evaluate()
        self.launched.clear()
        self.evaluate()
        self.assertEqual(self.launched, [25])

    def test_official_verdicts_list_only_the_evaluated_tasks(self):
        summary = self.evaluate(selection="2-3", official=True)
        self.assertTrue(summary["complete"])
        official = json.loads((self.out / "official.json").read_text())
        self.assertEqual(official["results"], {"2": {"status": "passed"}, "3": {"status": "not_passed"}})
        self.assertFalse((self.out / "results.json").exists())

    def test_a_sample_is_reproducible_and_stated(self):
        with self.assertRaisesRegex(ValueError, "--seed"):
            self.evaluate(sample=1)
        first = self.evaluate(sample=1, seed=7, official=True)
        self.assertEqual((len(first["evaluated"]) + len(first["not_evaluated"]), first["sample"]), (1, {"size": 1, "seed": 7}))


@unittest.skipIf(host_mode.native_windows(), "FunCADBench runs on Linux and WSL2")
class InstallationCommands(unittest.TestCase):
    def test_setup_and_doctor_are_the_cores_own_under_this_programs_name(self):
        from funcadbench import __main__ as command
        from simulation_ready_cad_workflow.validation_pipeline.slim_harness import bench_setup
        with patch.object(bench_setup, "run_doctor", return_value=({"ok": True, "failed": []}, 0)) as doctor, \
                patch.object(bench_setup, "run_setup", return_value=({"installed": False}, 3)) as setup, \
                patch("builtins.print"):
            self.assertEqual(command.main(["doctor", "--quick", "--home", "/some/home"]), 0)
            self.assertEqual((doctor.call_args.args[0].quick, doctor.call_args.args[0].home), (True, "/some/home"))
            self.assertEqual(command.main(["setup", "--home", "/some/home"]), 3)
            self.assertIsNone(setup.call_args.args[0].agent)


class NativeWindowsRefusalTests(unittest.TestCase):
    def test_public_commands_and_apis_refuse_before_data_access_or_creating_outputs(self):
        from funcadbench import __main__ as command
        root = Path(self.enterContext(tempfile.TemporaryDirectory()))
        out = root / "output"
        self.enterContext(patch.object(host_mode, "native_windows", return_value=True))
        self.enterContext(patch.object(tasks, "index", side_effect=AssertionError("no task data should be read")))
        self.enterContext(patch.dict(sys.modules, {"fcntl": None}))
        self.enterContext(patch.dict("os.environ", {"CADHARNESS_SANDBOX_CONFIG": str(root / "runtime.json")}))
        for args in (["tasks"], ["task", "25", "--out", str(out)], ["doctor"], ["setup"],
                     ["eval", "-t", "25", "--binding", "absent", "--design", "absent", "-o", str(out)],
                     ["evaluate", "absent", "-o", str(out), "--no-sandbox"]):
            with self.subTest(args=args), redirect_stderr(io.StringIO()) as stderr:
                self.assertEqual(command.main(args), 2)
                self.assertIn(host_mode.BENCHMARK_REFUSAL, stderr.getvalue())
        for sandbox in (True, False):
            for evaluate, args in ((submission.evaluate, ("absent", out)),
                                   (evaluation.evaluate, (25, "absent", "absent", out))):
                with self.subTest(evaluate=evaluate, sandbox=sandbox), self.assertRaises(host_mode.BenchmarkNeedsSandbox) as refusal:
                    evaluate(*args, sandbox=sandbox)
                self.assertEqual(str(refusal.exception), host_mode.BENCHMARK_REFUSAL)
        self.assertFalse(out.exists())


class LayeringTests(unittest.TestCase):
    def test_the_benchmark_package_loads_no_agent_loop_module(self):
        code = ("import sys, funcadbench.evaluation, funcadbench.submission, funcadbench.__main__; "
                "print('\\n'.join(sorted(m for m in sys.modules if m.startswith(%r))))" % CORE)
        loaded = subprocess.run([sys.executable, "-c", code], check=True, capture_output=True, text=True,
                                cwd=Path(__file__).resolve().parents[2]).stdout.split()
        names = [name[len(CORE):] for name in loaded]
        crossed = [name for name in names if any(name == part or name.startswith(part + ".")
                                                 for part in (*HARNESS_ONLY, "benchmark_sandbox"))]
        self.assertEqual(crossed, [])


if __name__ == "__main__":
    unittest.main()
