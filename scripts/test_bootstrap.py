"""Offline checks for the cross-machine handoff, using disposable files only."""
import contextlib
import io
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import bootstrap
import sync_overlay as sync


class HandoffTests(unittest.TestCase):
    def setUp(self):
        self.stack = contextlib.ExitStack()
        self.addCleanup(self.stack.close)
        root = Path(self.stack.enter_context(tempfile.TemporaryDirectory())).resolve()
        self.tree = root / "test checkout"
        self.overlay = root / "code_overlay"
        self.state = root / "import.json"
        self.tree.mkdir()
        self.overlay.mkdir()
        self.stack.enter_context(patch.object(sync, "OVERLAY_DIR", self.overlay))
        self.stack.enter_context(patch.object(bootstrap, "HUB_ROOT", root))
        self.stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
        self.update_overlay(b"baseline")

    def update_overlay(self, content):
        files = []
        for rel in ("src/a.h", "src/b.h"):
            path = self.overlay / rel
            path.parent.mkdir(exist_ok=True)
            path.write_bytes(content)
            files.append({"path": rel, "size_bytes": len(content), "sha256": sync.sha256_file(path)})
        manifest = {"source_branch": sync.DEV_BRANCH, "base_commit": sync.BASE_COMMIT,
                    "files": files, "file_count": len(files)}
        (self.overlay / "MANIFEST.json").write_text(json.dumps(manifest), encoding="utf-8")

    def apply(self):
        with patch.object(sync, "check_worktree", return_value=self.state), \
             patch.object(sync, "git_output", return_value=""):
            sync.import_to_worktree(self.tree)

    def test_idempotent_then_remote_update(self):
        self.apply()
        with patch.object(sync.shutil, "copy2") as copy:
            self.apply()
            copy.assert_not_called()
        self.update_overlay(b"new\r\n")
        self.apply()
        self.assertEqual((self.tree / "src/a.h").read_bytes(), b"new\r\n")

    def test_local_edit_prevents_partial_import(self):
        self.apply()
        (self.tree / "src/b.h").write_bytes(b"unfinished")
        self.update_overlay(b"remote")
        with self.assertRaisesRegex(RuntimeError, "Local edit"):
            self.apply()
        self.assertEqual((self.tree / "src/a.h").read_bytes(), b"baseline")
        self.assertEqual((self.tree / "src/b.h").read_bytes(), b"unfinished")

    def test_untracked_collision_on_first_import(self):
        (self.tree / "src").mkdir()
        (self.tree / "src/b.h").write_bytes(b"local")
        with self.assertRaisesRegex(RuntimeError, "Local edit"):
            self.apply()
        self.assertFalse((self.tree / "src/a.h").exists())

    def test_corrupt_overlay_is_rejected_before_writing(self):
        (self.overlay / "src/b.h").write_bytes(b"modified")
        with self.assertRaisesRegex(ValueError, "corrupt"):
            self.apply()
        self.assertFalse((self.tree / "src/a.h").exists())

    def test_remote_removal_cannot_silently_leave_stale_sources(self):
        self.apply()
        manifest = self.overlay / "MANIFEST.json"
        data = json.loads(manifest.read_text(encoding="utf-8"))
        data["files"].pop()
        data["file_count"] -= 1
        manifest.write_text(json.dumps(data), encoding="utf-8")
        with self.assertRaisesRegex(RuntimeError, "missing overlay files"):
            self.apply()
        self.assertEqual((self.tree / "src/b.h").read_bytes(), b"baseline")

    def test_new_hub_revision_blocks_stale_export(self):
        self.apply()
        self.update_overlay(b"remote")
        with patch.object(sync, "check_worktree", return_value=self.state), \
             self.assertRaisesRegex(RuntimeError, "changed since import"):
            sync.export_from_worktree(self.tree)
        self.assertEqual((self.overlay / "src/a.h").read_bytes(), b"remote")

    def test_export_preserves_unlisted_draft_in_hub(self):
        self.apply()
        (self.overlay / "src/c.h").write_bytes(b"draft")
        (self.tree / "src/c.h").write_bytes(b"local")
        status = b"?? src/a.h\x00?? src/b.h\x00?? src/c.h\x00"
        with patch.object(sync, "check_worktree", return_value=self.state), \
             patch.object(sync.subprocess, "run") as run, patch.object(sync.shutil, "copy2") as copy:
            run.return_value.stdout = status
            with self.assertRaisesRegex(RuntimeError, "Unlisted file"):
                sync.export_from_worktree(self.tree)
            copy.assert_not_called()
        self.assertEqual((self.overlay / "src/c.h").read_bytes(), b"draft")

    def test_unsafe_paths(self):
        for name in ("../other", "src/../../outside", "/root", "D:/file", "src/.git/config",
                     "build/x.h", "weights.pth", "MANIFEST.json"):
            with self.subTest(name=name), self.assertRaises(ValueError):
                sync.checked_path(self.tree, name)

    def test_branch_baseline_and_backlink(self):
        gitdir = self.tree.parent / "metadata"
        gitdir.mkdir()
        (self.tree / ".git").touch()
        (gitdir / "gitdir").write_text(str(self.tree / ".git"), encoding="utf-8")
        for branch, commit in (("real/scout-helios32", sync.BASE_COMMIT), ("main", sync.BASE_COMMIT),
                               (sync.DEV_BRANCH, "0" * 40)):
            with patch.object(sync, "git_output", side_effect=[str(gitdir), branch, commit]), \
                 self.assertRaises(RuntimeError):
                sync.check_worktree(self.tree)
        (gitdir / "gitdir").write_text(str(self.overlay / ".git"), encoding="utf-8")
        with patch.object(sync, "git_output", return_value=str(gitdir)), \
             self.assertRaisesRegex(RuntimeError, "stale"):
            sync.check_worktree(self.tree)

    def test_first_unfinished_task(self):
        progress = bootstrap.HUB_ROOT / "progress"
        progress.mkdir()
        (progress / "STATUS.md").write_text("- [x] **T2**\n- [ ] **T3**\n- [ ] **T4**\n")
        self.assertEqual(bootstrap.next_task(), "T3")

    def test_repair_queue_and_full_acceptance(self):
        progress = bootstrap.HUB_ROOT / "progress"
        progress.mkdir()
        (progress / "STATUS.md").write_text("- [x] **T8**\n- [x] **S9**\n- [ ] **S10**\n")
        self.assertEqual(bootstrap.next_task(), "S10")
        (self.tree / "test_report.json").write_text('{"suites":[]}')
        with patch.object(bootstrap, "export_from_worktree") as export:
            for repair in bootstrap.REPAIRS:
                with self.assertRaisesRegex(RuntimeError, f"Incomplete {repair} evidence"):
                    bootstrap.finish(self.tree, self.tree, repair)
            export.assert_not_called()

    def test_managed_sparse_worktree_keeps_only_store_bare(self):
        # Reproduce the Git 2.34 sparse-checkout transition without a network.
        root = self.tree.parent
        repo, store = root / "fixture", root / "source.git"
        run = sync.git_output
        run(root, "init", str(repo))
        baseline = repo / "src/tare_planner/tests/ht_core_test.cpp"
        baseline.parent.mkdir(parents=True)
        baseline.write_text("// fixture\n")
        run(repo, "add", "src")
        run(repo, "-c", "user.name=Fixture", "-c", "user.email=test@example.org",
            "commit", "-m", "fixture")
        run(root, "clone", "--bare", str(repo), str(store))
        run(store, "worktree", "add", "--no-checkout", "-b", sync.DEV_BRANCH, str(self.tree))
        with patch.object(sync, "BASE_COMMIT", run(repo, "rev-parse", "HEAD").strip()), \
             patch.object(bootstrap, "verified_files"), patch.object(bootstrap, "import_to_worktree"):
            bootstrap.prepare_sources(self.tree, managed=True)
        self.assertTrue((self.tree / baseline.relative_to(repo)).is_file())
        self.assertEqual(run(self.tree, "rev-parse", "--is-inside-work-tree").strip(), "true")
        self.assertEqual(run(store, "rev-parse", "--is-bare-repository").strip(), "true")

    def test_missing_task_suite_blocks_export(self):
        report = {"suites": [{"suite": "ht_core_test", "passed": True}]}
        (self.tree / "test_report.json").write_text(json.dumps(report), encoding="utf-8")
        with patch.object(bootstrap, "export_from_worktree") as export:
            with self.assertRaisesRegex(RuntimeError, "Missing required T3"):
                bootstrap.finish(self.tree, self.tree, "T3")
            export.assert_not_called()

    def test_final_review_requires_every_suite_and_t8_reports(self):
        suites = [{"suite": name, "passed": True}
                  for name in ("ht_core_test", *bootstrap.TASK_SUITES.values())]
        report = self.tree / "test_report.json"
        report.write_text(json.dumps({"suites": suites}))
        with patch.object(bootstrap, "export_from_worktree") as export:
            with self.assertRaisesRegex(RuntimeError, "Incomplete T8"):
                bootstrap.finish(self.tree, self.tree, "T8")
            for name in ("t8_checks.log", "t8_plan.json", "analysis.md", "decisions.csv"):
                (self.tree / name).touch()
            for i in range(len(suites)):
                report.write_text(json.dumps({"suites": suites[:i] + suites[i+1:]}))
                with self.assertRaisesRegex(RuntimeError, "Incomplete T8"):
                    bootstrap.finish(self.tree, self.tree, "T8")
            export.assert_not_called()

    def test_running_local_verification_never_imports(self):
        with patch("sys.argv", ["bootstrap", "--verify"]), patch.object(bootstrap, "next_task"), \
             patch.object(bootstrap, "check_worktree"), patch.object(bootstrap, "check_baseline") as run, \
             patch.object(bootstrap, "prepare_sources") as setup:
            self.assertEqual(bootstrap.main(), 0)
            setup.assert_not_called()
            run.assert_called_once()

    def test_failed_test_stops_export(self):
        with patch("sys.argv", ["bootstrap", "--finish", "T3"]), patch.object(bootstrap, "next_task"), \
             patch.object(bootstrap, "check_worktree"), patch.object(bootstrap, "finish") as finish, \
             patch.object(bootstrap, "check_baseline", side_effect=RuntimeError("suite failed")):
            with self.assertRaisesRegex(RuntimeError, "suite failed"):
                bootstrap.main()
            finish.assert_not_called()

    def test_no_overwrite_of_previous_run(self):
        with patch("sys.argv", ["bootstrap", "--finish", "T3", "--out-dir", str(self.tree)]), \
             self.assertRaisesRegex(RuntimeError, "new run directory"):
            bootstrap.main()


if __name__ == "__main__":
    unittest.main()
