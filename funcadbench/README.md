# funcadbench

The command line of FunCADBench: the tasks, the evaluation of one design and binding, and the
evaluation of a whole submission. It contains no agent or model code.

```bash
funcadbench tasks
funcadbench task 25 --out task-25
funcadbench eval --task 25 --design my/design --binding my/binding -o out
funcadbench evaluate my-submission -o out -j 4
funcadbench doctor
```

The guide is the README at the root of the FunCADBench repository: the two tracks, installation, the
format of a design, a binding and a submission, the verdicts, and how to submit to the leaderboard. Running
a model through the benchmark with FunCAD-Harness is described in that repository's README.

| Module | Content |
|---|---|
| `tasks.py` | The task set: ids 1-46, their requests and test templates. The data is found beside this package as `benchmark_templates/`, or where `FUNCADBENCH_DATA` points |
| `evaluation.py` | Evaluation of one design and binding, in the offline sandbox unless `--no-sandbox` |
| `submission.py` | Evaluation of a submission directory; `--official`, `--sample` and `--seed` are for the leaderboard's maintainers |
| `__main__.py` | The command line, including `setup` and `doctor` of the installation |
