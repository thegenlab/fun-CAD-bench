"""The task set: ids 1-46, their requests and their test templates.

The data is the directory holding tasks.json, families/, prompts/ and requirements/. It is found through
FUNCADBENCH_DATA, or beside the code as `benchmark_templates/`. It is separate from the template library
(`benchmark_templates/*.py`), which belongs to the evaluation core and is always present.
"""
from __future__ import annotations

from dataclasses import dataclass
import json
import os
from pathlib import Path

DATA_ENV = "FUNCADBENCH_DATA"
MISSING = ("The FunCADBench task data is not installed (tasks.json, families/, prompts/, requirements/). "
           "Set " + DATA_ENV + " to its directory")


def _complete(root):
    return (root / "tasks.json").is_file() and (root / "families").is_dir() and (root / "prompts").is_dir()


def data_root(required=True):
    """Directory of the task data, or None when it is absent and not required."""
    selected = os.environ.get(DATA_ENV)
    root = Path(selected).expanduser().resolve() if selected else Path(__file__).resolve().parent.parent / "benchmark_templates"
    if _complete(root):
        return root
    if required:
        raise FileNotFoundError(MISSING)
    return None


@dataclass(frozen=True)
class Task:
    id: int
    family: str
    name: str
    template: Path       # the functional test template
    request: str         # the registered English request, verbatim
    requirements: Path


def index(root=None):
    return json.loads(((root or data_root()) / "tasks.json").read_text(encoding="utf-8"))["tasks"]


def resolve(task, root=None):
    """The task for a number 1-46 or a family id such as BM25."""
    root = root or data_root()
    wanted = str(task).strip().upper()
    row = next((row for row in index(root) if wanted in (str(row["id"]), row["family"].upper())), None)
    if row is None:
        raise ValueError(f"Unknown FunCADBench task: {task!r}")
    family = row["family"]
    catalog = json.loads((root / "prompts/catalog.json").read_text(encoding="utf-8"))["families"]
    entry = next(item for item in catalog if item["family_id"] == family)
    request = (root / "prompts" / Path(entry["prompt_file"]).name).read_text(encoding="utf-8")
    template = root / "families" / (family + ".py")
    if not template.is_file() or not request.strip():
        raise FileNotFoundError(f"Task {row['id']} ({family}) has no template or no request in {root}")
    return Task(row["id"], family, row["name"], template, request, root / "requirements" / (family + ".json"))


def parse(spec, count):
    """Task numbers for 'all', or a list such as '1-10,25'."""
    if spec in (None, "", "all"):
        return list(range(1, count + 1))
    chosen = set()
    for part in str(spec).split(","):
        low, dash, high = part.strip().partition("-")
        if not low.isdigit() or (dash and not high.isdigit()):
            raise ValueError(f"Tasks are numbers and ranges such as 1-10,25, not {part!r}")
        chosen.update(range(int(low), int(high or low) + 1))
    if not chosen or min(chosen) < 1 or max(chosen) > count:
        raise ValueError(f"Task numbers run from 1 to {count}")
    return sorted(chosen)
