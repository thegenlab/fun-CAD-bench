<p align="center"><img src="assets/readme/logo.svg" width="84" alt="FunCAD"></p>

<h1 align="center">FunCADBench</h1>

<p align="center"><b>46 mechanism-design tasks. The answer is CAD, and physics simulation decides whether it works.</b></p>

<p align="center">
  <a href="https://thegenlab.ai/funcad/"><img src="assets/readme/project.svg" height="30" alt="Project page"></a>
  <a href="https://arxiv.org/abs/2610.26861"><img src="assets/readme/paper.svg" height="30" alt="Paper"></a>
  <a href="https://thegenlab.ai/funcad/demo/"><img src="assets/readme/demo.svg" height="30" alt="Demo"></a>
  <a href="https://github.com/thegenlab/fun-CAD-bench"><img src="assets/readme/benchmark.svg" height="30" alt="FunCADBench"></a>
  <a href="https://github.com/thegenlab/fun-CAD-harness"><img src="assets/readme/harness.svg" height="30" alt="FunCAD-Harness"></a>
  <a href="https://github.com/thegenlab/fun-CAD-bench-leaderboard"><img src="assets/readme/leaderboard.svg" height="30" alt="Leaderboard"></a>
</p>

## What this is

FunCADBench asks for a mechanism in writing and gets CAD back: a rack-and-pinion gate, a four-bar
wiper, a three-stage gear reducer, 46 tasks in all. A task is passed when the delivered mechanism
passes the task's functional tests **in physics simulation**. A program decides that from the
measurements; no model judges.

This repository holds the 46 tasks and the program that evaluates a design. It runs no agent and
calls no model.

There are two ways to take part, scored by the same evaluation program:

| | Harness track | Open track |
|---|---|---|
| What is compared | Models, with everything else fixed | Complete systems |
| How designs are made | [FunCAD-Harness](https://github.com/thegenlab/fun-CAD-harness) drives your model through your agent CLI, in its sandbox | Any method |
| What you need | FunCAD-Harness and this repository | This repository |
| Limits | 3 h and one attempt per task | None; the method is declared |

Results are listed on the [leaderboard](https://github.com/thegenlab/fun-CAD-bench-leaderboard).

## Quick start

Linux x86-64, about 12 GB of disk. The installation goes to `~/.funcad` and changes no system file.

```bash
git clone https://github.com/thegenlab/fun-CAD-bench.git funcadbench
cd funcadbench

# the CAD and physics environments and the sandbox; any Python 3.10 or newer
python3 -m simulation_ready_cad_workflow.validation_pipeline.slim_harness.bench_setup setup
export PATH="$HOME/.funcad/bin:$PATH"

funcadbench doctor        # checks the installation and evaluates a bundled design (about 4 minutes)
funcadbench tasks         # the 46 tasks
```

Evaluate a design. The repository bundles four evaluated designs; this one passes:

```bash
funcadbench eval --task 3 \
    --design  examples/evaluated_designs/BM03_fable/design \
    --binding examples/evaluated_designs/BM03_fable/reviewer_binding \
    -o out-example
# {"task": 3, "status": "passed", "evaluation": "PASS", "execution": "sandbox", ...}
```

Get a task to work on, and evaluate a whole submission:

```bash
funcadbench task 25 --out task-25            # request.md, template.py, requirements.json
funcadbench evaluate my-submission -o results -j 4
```

Give each submission an output directory of its own. Running `evaluate` again with the same directory
continues: tasks that already have a verdict there are skipped. After you change a design or a binding,
evaluate into a new directory; a verdict that belongs to another design or binding is refused.

## Run your model through the benchmark

The harness track runs your model under fixed conditions. The commands are FunCAD-Harness's; give
it this checkout once, at setup. From a [FunCAD-Harness](https://github.com/thegenlab/fun-CAD-harness) checkout:

```bash
python3 -m simulation_ready_cad_workflow.validation_pipeline.slim_harness.bench_setup \
    setup -a kimi --benchmark /path/to/funcadbench
export PATH="$HOME/.funcad/bin:$PATH"

funcad bench doctor                                   # calls no model
funcad bench run -a kimi -m <model> -j 8 -o runs/my-model
funcad bench report runs/my-model --organization "My Lab"   # results.json and metadata.yaml
funcad bench submit runs/my-model -o submission       # what you publish
```

Agents (`kimi`, `codex`, `claude-code`, or your own agent CLI), your own model endpoint, long runs
and everything else about this track are in the
[FunCAD-Harness README](https://github.com/thegenlab/fun-CAD-harness#run-funcadbench).

## Submit to the leaderboard

1. Have a submission: `funcad bench submit` writes one (harness track), or lay out your own as
   `tasks/task-NN/{design,binding}` and run `funcadbench evaluate` on it (open track).
2. Publish it anywhere it can be downloaded.
3. Open a pull request to the [leaderboard repository](https://github.com/thegenlab/fun-CAD-bench-leaderboard) that
   adds `submissions/<yyyymm>_<model>_<agent>/` with `metadata.yaml` and `results.json`.

The [leaderboard README](https://github.com/thegenlab/fun-CAD-bench-leaderboard#submit) gives the two files' formats, and its
`PROTOCOL.md` the rules of both tracks.

---

## Details

### Requirements

Linux x86-64. Budget 2 CPU cores and 8 GiB of memory for each evaluation that runs at the same time.
The installation is `~/.funcad`, or `$FUNCAD_HOME`, or `setup --home DIR`. A FunCAD-Harness
installation is not shared: if `~/.funcad` already belongs to one, give it this checkout with
`funcad bench setup --benchmark`, which also provides `funcadbench`, or install here with `--home`.
The machine needs `/usr/bin/python3` and CA certificates.
The sandbox is built on unprivileged user namespaces; setup checks them and, where the system
refuses them (Ubuntu 24.04 with AppArmor does), prints the one rule an administrator has to add.
An interrupted setup continues when you run it again.

On Windows, install the benchmark inside a WSL2 Linux distribution. It uses the same
sandbox as a Linux host. Native Windows refuses all FunCADBench commands, including
local evaluation and evaluation-only setup. Docker and macOS are unsupported.

### A task

`funcadbench task N --out DIR` writes the three files of a task:

| File | Content |
|---|---|
| `request.md` | The registered English request: what the mechanism must do |
| `requirements.json` | The functional requirements, one per test |
| `template.py` | The test template: what is operated, what is measured, what must hold |

The request and the template are fixed. A submission delivers a design and a binding and edits
neither.

### What you deliver

- **Design directory.** `scene.json` (schema `slim_scene_v1`), every solid it names (STEP, STL,
  OBJ or GLB, inside the directory), a parts inventory (`parts.json`), and the CAD source. An
  optional `template_adjustment.json` (`parameters`, `reason`) records parameter values the designer
  asks for.
- **Binding directory.** A template is generic; the binding connects it to your design: which part
  is the input, where the action is applied, which signals are read, and the values of the
  template's open parameters. It is `binding.py`, which exports `PROTOCOL` and
  `build_model(source_dir, step_s, protocol)` or
  `build_model_for_trial(source_dir, step_s, protocol, trial_id)`, and `parameter_sources.json`,
  an object keyed by each `PROTOCOL` parameter with its `value` and `source`.
  [`benchmark_templates/AUTHORING_API.md`](benchmark_templates/AUTHORING_API.md) describes the
  interface. Locate `prepared.json` through `source_dir` or relative to `binding.py`, not by an
  absolute path: the binding is evaluated in another place than where it was written.
- **Submission directory.** `tasks/task-NN/design/` and `tasks/task-NN/binding/` for every task you
  attempted. A task that is absent counts as not passed.

[`examples/evaluated_designs/`](examples/evaluated_designs) holds four complete examples.

### The verdict

`eval` writes `OUT/task-NN.json`: `status` is `passed` or `not_passed`, and `evaluation` says why.

| `evaluation` | Meaning |
|---|---|
| `PASS` | Every trial passed functionally and its simulated motion passed the geometry audit |
| `NEEDS_REVISION` | The mechanism did not pass |
| `EVIDENCE_REQUIRED` | The binding could not be run as delivered; `issues` says what failed |
| `HARNESS_ERROR` | The evaluation itself failed |

All evidence of an evaluation (prepared geometry, plan, per-trial measurements, audits) is under
`OUT/.runtime_runs/projects/task-NN/`. Two original solids may overlap by at most 0.01 mm³ in any
checked pose. A simulation trial has one hour by default (`--simulation-timeout`).

### The sandbox

A design and a binding are programs. `eval` runs them offline, with no network and only their own
files in view, and refuses to run if the sandbox is not installed. `--no-sandbox` runs them as
ordinary local programs; use it only for your own files on your own machine. The result then
records `"execution": "local"`.

### Commands

| Command | What it does |
|---|---|
| `funcadbench tasks` | List the 46 tasks |
| `funcadbench task N --out DIR` | Write one task's files |
| `funcadbench eval --task N --design D --binding B -o OUT` | Evaluate one design and binding |
| `funcadbench evaluate SUBMISSION -o OUT [-j N] [-t 1-10,25]` | Evaluate a submission and write `results.json`; continues in `OUT` |
| `funcadbench doctor [--quick]` | Check the installation; calls no model |
| `funcadbench setup` | Complete or repair the installation |

### What is in the repository

| | |
|---|---|
| `funcadbench/` | The command line |
| `benchmark_templates/` | The task set (`tasks.json`, `prompts/`, `requirements/`, `families/`) and the template library |
| `examples/evaluated_designs/` | Four evaluated designs with their bindings and results |
| `simulation_ready_cad_workflow/` | The evaluation core: geometry preparation, simulation, audits, and the sandbox that runs submitted code |

### Results in the paper

Four models were run with FunCAD-Harness for the paper (September 2026, tests bound by one fixed
reviewer): Fable 5.1 passed 32 of 46 tasks, GPT-6 Astra 22, Grok 4.6 19 and Kimi K3 14. They are
listed on the leaderboard as reference entries.

## Citation

FunCADBench and FunCAD-Harness come from the paper *Can It Actually Work? Synthesizing Functional CAD
Mechanisms*. If you use either, please cite it:

```bibtex
@article{zhang2026funcad,
  title   = {Can It Actually Work? Synthesizing Functional CAD Mechanisms},
  author  = {Zhang, Wenqian and Huang, Yangyi and Xu, Zigeng and Liu, Weiyang and Liu, Zhen},
  journal = {arXiv preprint arXiv:2610.26861},
  year    = {2026}
}
```

## License

MIT, see [LICENSE](LICENSE).
