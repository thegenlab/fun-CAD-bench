"""Static registration checks; no model calls or mechanical validation."""

import json
from pathlib import Path
import tempfile
import unittest

from benchmark_templates.prompts import load_prompt


class BenchmarkPromptCatalogTests(unittest.TestCase):
    def test_registered_46_families_have_english_text_and_public_metadata(self):
        workspace = Path(__file__).resolve().parents[3]
        root = workspace / "benchmark_templates/prompts"
        catalog = json.loads((root / "catalog.json").read_text(encoding="utf-8"))
        expected = {f"BM{i:02d}" for i in range(1, 26)} | {
            "BM42", "BM45", "BM47", "BM49", "BM50", "BM51", "BM52", "BM53",
            "BM54", "BM56", "BM57", "BM58", "BM59", "BM60", "BM62",
            "W05", "W07", "W09", "W10", "W11", "W12",
        }
        self.assertEqual(len(catalog["families"]), 46)
        self.assertEqual({entry["family_id"] for entry in catalog["families"]}, expected)
        for entry in catalog["families"]:
            with self.subTest(family=entry["family_id"]):
                prompt = load_prompt(workspace, entry["family_id"])
                self.assertEqual(prompt["language"], "en")
                self.assertEqual(prompt["version"], "2026-09-16")
                self.assertTrue(prompt["text"].startswith("Design and build "))
                self.assertNotRegex(prompt["text"], r"[\u3400-\u9fff]")
                self.assertEqual(prompt["text"], (workspace / prompt["prompt_file"]).read_text(encoding="utf-8"))
                self.assertFalse(Path(prompt["prompt_file"]).is_absolute())
                self.assertEqual(entry["approval"]["status"], "approved_by_user")
                self.assertTrue(prompt["task_ids"])
                self.assertTrue(set(prompt["task_ids"]).isdisjoint(entry["pending_extension_task_ids"]))
        self.assertNotIn(".runtime_runs", json.dumps(catalog))

    def test_unknown_family_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "Unknown benchmark prompt family"):
            load_prompt(Path(__file__).resolve().parents[3], "BM63")

    def test_reads_selected_workspace_and_rejects_empty_text(self):
        with tempfile.TemporaryDirectory() as directory:
            workspace = Path(directory)
            root = workspace / "benchmark_templates/prompts"
            root.mkdir(parents=True)
            entry = {"family_id": "BM01", "language": "en", "version": "fixture",
                     "prompt_file": "benchmark_templates/prompts/BM01.txt", "task_ids": ["BM01-F01"]}
            (root / "catalog.json").write_text(json.dumps({"families": [entry]}), encoding="utf-8")
            (root / "BM01.txt").write_text("Design and build the fixture.\n", encoding="utf-8")
            self.assertEqual(load_prompt(workspace, "BM01")["text"], "Design and build the fixture.\n")
            (root / "BM01.txt").write_text(" \n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "Registered benchmark prompt is empty"):
                load_prompt(workspace, "BM01")


if __name__ == "__main__":
    unittest.main()
