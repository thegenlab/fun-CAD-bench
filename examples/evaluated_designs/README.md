# Evaluated designs

Four designs made with FunCAD-Harness for the paper, as examples of what a submission holds and of what
the evaluation returns. `funcadbench doctor` evaluates the first of them to check an installation.

Each folder holds:

- `task.md`, `criteria.json`: the task given to the constructor and its required tests;
- `design/`: the delivered CAD source, STEP parts and scene of the final revision;
- `reviewer_binding/`, `plan.json`, `template-review.json`: how the reviewer bound the task's test template
  to this design;
- `template-result.json`, `result.json`: the measured test results and the verdict.

Prepared meshes, simulation traces and agent transcripts are left out to keep the repository small.

| Folder | Task | Constructor | Final verdict |
|---|---|---|---|
| `BM03_fable` | 3 | Fable 5.1 | PASS |
| `BM13_fable` | 13 | Fable 5.1 | PASS |
| `BM17_fable` | 17 | Fable 5.1 | PASS |
| `W07_fable` | 42 | Fable 5.1 | not passed (budget used up) |

```bash
funcadbench eval --task 3 --design examples/evaluated_designs/BM03_fable/design \
    --binding examples/evaluated_designs/BM03_fable/reviewer_binding -o out
```
