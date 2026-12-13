#!/usr/bin/env python3
"""Prepare a pinned HT_Explo worktree and check the offline handoff."""
from __future__ import annotations

import argparse
from datetime import datetime
import hashlib
import json
from pathlib import Path
import re
import runpy
import subprocess
import sys

from run_offline_cpp_tests import REQUIRED, source_digest
from sync_overlay import (BASE_COMMIT, DEV_BRANCH, HUB_ROOT, check_worktree,
                          export_from_worktree, git_output, import_to_worktree,
                          verified_files)

SOURCE_URL = "https://github.com/CQULzz/HT_Explo.git"
KEY = hashlib.sha256(str(HUB_ROOT).encode("utf-8")).hexdigest()[:10]
HOME = Path.home() / ".codex" / "worktrees" / ("explore-goal-" + KEY)
DEFAULT_WORKTREE = HOME / "HT_Explo"
OPTIMIZATIONS = tuple(f"O{i}" for i in range(1, 6))
REPAIRS = tuple(f"S{i}" for i in range(1, 12))
TASK_SUITES = {
    "T1": "xytheta_m3_diagnostics_test", "T2": "xytheta_m3_graph_test",
    "T3": "xytheta_m4_unlock_test", "T4": "xytheta_m4_visibility_test",
    "T5": "xytheta_m5_decision_test", "T6": "xytheta_integration_test",
    "T7": "xytheta_offline_regression_test",
}
# Pull the C++ source, TARE reference data and M4 support rules, without
# checking out vehicle drivers, model weights, OR-Tools or experiment bags.
SPARSE = """/.gitattributes
/.gitignore
/AGENTS.md
/src/tare_planner/
!/src/tare_planner/or-tools/
/scripts/check_tare_waypoint_contract.py
/docs/fixes/evidence/2026-10-20_tare_waypoint/*.txt
/docs/fixes/evidence/2026-10-20_tare_waypoint/upstream_functions.json
/docs/fixes/fixtures/mixed_turn_stop.txt
/docs/fixes/fixtures/mixed_turn_stop.json
/tools/ht_cupy_bridge/ht_support.py
/tools/ht_cupy_bridge/cupy_to_ht.py
/tools/ht_cupy_bridge/gz_sim_direct.launch.py
/presentations/run_scheduled_comparison.py
/presentations/paired_probe.py
"""


def git(cwd: Path, *args: str, stdin: str | None = None) -> None:
    subprocess.run(["git", "-C", str(cwd), *args], input=stdin,
                   encoding="utf-8", check=True)


def create_worktree(target: Path) -> None:
    """Use a private bare object store. Never check out the vehicle branch."""
    store = target.parent / "source.git"
    store.parent.mkdir(parents=True, exist_ok=True)
    if not store.exists():
        git(store.parent, "init", "--bare", str(store))
        git(store, "remote", "add", "origin", SOURCE_URL)
        git(store, "remote", "set-url", "--push", "origin", "disabled://read-only")
        git(store, "config", "core.autocrlf", "false")
        git(store, "config", "remote.origin.promisor", "true")
        git(store, "config", "remote.origin.partialclonefilter", "blob:none")
    if (git_output(store, "rev-parse", "--is-bare-repository").strip() != "true" or
            git_output(store, "config", "remote.origin.url").strip() != SOURCE_URL):
        raise RuntimeError(f"Unexpected source cache: {store}")
    if not git_output(store, "branch", "--list", DEV_BRANCH).strip():
        git(store, "fetch", "--no-tags", "--depth=1", "--filter=blob:none", "origin", BASE_COMMIT)
        git(store, "worktree", "add", "--no-checkout", "-b", DEV_BRANCH, str(target), BASE_COMMIT)
    else:
        git(store, "worktree", "add", "--no-checkout", str(target), DEV_BRANCH)


def prepare_sources(target: Path, managed: bool) -> None:
    verified_files()
    if managed and not target.exists():
        create_worktree(target)
    check_worktree(target)
    # Retry interrupted initial downloads only in an empty managed checkout.
    if managed and not any(p.name != ".git" for p in target.iterdir()):
        # Git 2.34 can leave linked checkouts inheriting core.bare from
        # the private store after sparse-checkout enables worktreeConfig.
        git(target, "config", "--local", "extensions.worktreeConfig", "true")
        git(target, "config", "--worktree", "core.bare", "false")
        git(target, "sparse-checkout", "set", "--no-cone", "--stdin", stdin=SPARSE)
        git(target, "read-tree", "-mu", "HEAD")
    if not (target / "src/tare_planner/tests/ht_core_test.cpp").is_file():
        raise RuntimeError("Incomplete source checkout. Inspect the sparse paths before retrying.")
    import_to_worktree(target)


def next_task() -> str:
    text = (HUB_ROOT / "progress/STATUS.md").read_text(encoding="utf-8")
    tasks = re.findall(r"^- \[([ xX])\] \*\*([TSO]\d+)\*\*", text, flags=re.MULTILINE)
    if not tasks:
        raise ValueError("Cannot read the checklist in progress/STATUS.md")
    return next((task for mark, task in tasks if mark == " "), "none")


def require_full_report(tree: Path, report: dict) -> None:
    suites = report.get("suites", [])
    if (report.get("scope") != "full" or report.get("full_passed") is not True or
            report.get("all_passed") is not True or report.get("suite_count") != len(REQUIRED) or
            len(suites) != len(REQUIRED) or {s.get("suite") for s in suites} != set(REQUIRED)):
        raise RuntimeError("A complete offline regression is required for handoff")
    tare = tree / "src/tare_planner"
    if report.get("source_digest") != source_digest(tare, REQUIRED):
        raise RuntimeError("C++ regression report does not match the current sources")
    for suite in suites:
        path = f"tests/{suite['suite']}.cpp"
        if (suite.get("source") != path or suite.get("passed") is not True or
                suite.get("compile", {}).get("return_code") != 0 or
                suite.get("run", {}).get("return_code") != 0 or
                suite.get("sha256") != hashlib.sha256((tare / path).read_bytes()).hexdigest()):
            raise RuntimeError(f"Invalid or failed suite in regression report: {path}")


def check_baseline(tree: Path, out: Path, no_bootstrap: bool) -> None:
    out.mkdir(parents=True, exist_ok=True)
    contract = tree / "scripts/check_tare_waypoint_contract.py"
    if not contract.is_file():
        raise RuntimeError(f"Missing upstream contract: {contract}")
    changed = git_output(tree, "diff", "--name-only", "HEAD", "--",
                         "scripts/check_tare_waypoint_contract.py",
                         "docs/fixes/evidence/2026-10-20_tare_waypoint",
                         "src/tare_planner/tests/ht_core_test.cpp")
    if changed:
        raise RuntimeError(f"Baseline checks changed:\n{changed}")
    # The upstream checker uses Python asserts. Never inherit -O or a
    # non-UTF8 default code page for the Chinese-language reference files.
    result = subprocess.run([sys.executable, "-I", "-X", "utf8", str(contract)],
                            cwd=tree, check=True, stdout=subprocess.PIPE, encoding="utf-8")
    data = json.loads(result.stdout)
    if not data["passed"] or len(data["functions"]) != 6:
        raise RuntimeError("Incomplete TARE contract report")
    (out / "tare_contract.json").write_text(result.stdout, encoding="utf-8")
    print("[PASS] upstream TARE functions: 6/6", flush=True)
    cmd = [sys.executable, "-X", "utf8", "-u", str(HUB_ROOT / "scripts/run_offline_cpp_tests.py"),
           "--tare-dir", str(tree / "src/tare_planner"), "--out-dir", str(out)]
    if no_bootstrap:
        cmd.append("--no-bootstrap")
    subprocess.run(cmd, check=True)
    report = json.loads((out / "test_report.json").read_text(encoding="utf-8"))
    require_full_report(tree, report)
    # Run the T8 package checks inside this interpreter. No ROS imports,
    # simulator subprocesses or user-supplied launch commands are needed.
    tests = tree / "tools/xytheta_experiments/test_experiment.py"
    if tests.is_file():
        sys.path.insert(0, str(tests.parent))
        try:
            runpy.run_path(str(tests))["check"](HUB_ROOT / "research/slope_scores.csv", out)
        finally:
            sys.path.pop(0)
    elif "tools/xytheta_experiments/test_experiment.py" in verified_files():
        raise RuntimeError("Missing T8 offline checks")
    with (out / "stdout.log").open("w", encoding="utf-8") as log:
        print("[PASS] upstream TARE functions: 6/6", file=log)
        for suite in report["suites"]:
            print(f"[{suite['suite']}] exit_code={suite['run']['return_code']}", file=log)
            print(suite["run"]["stdout"], file=log)


def finish(tree: Path, out: Path, task: str) -> None:
    report = json.loads((out / "test_report.json").read_text(encoding="utf-8"))
    passed = {s["suite"] for s in report["suites"] if s["passed"]}
    if task in TASK_SUITES and TASK_SUITES[task] not in passed:
        raise RuntimeError(f"Missing required {task} suite: {TASK_SUITES[task]}. No export.")
    if task == "T8" or task in REPAIRS or task in OPTIMIZATIONS:
        missing = {"ht_core_test", *TASK_SUITES.values()} - passed
        if missing or not all((out / name).is_file() for name in
                              ("t8_checks.log", "t8_plan.json", "analysis.md", "decisions.csv")):
            raise RuntimeError(f"Incomplete {task} evidence or missing suites {sorted(missing)}. No export.")
    require_full_report(tree, report)
    if task == "O5":
        # The O5 startup tests need NumPy, PyYAML and psutil. The ordinary
        # offline bootstrap stays usable on hosts without the simulator stack.
        test = tree / "tools/ht_cupy_bridge/test_warmup_cupy_mapper.py"
        with (out / "warmup_tests.log").open("x", encoding="utf-8") as log:
            subprocess.run([sys.executable, "-B", "-X", "utf8", str(test), "-v"],
                           cwd=tree, stdout=log, stderr=subprocess.STDOUT, check=True)
    export_from_worktree(tree)
    print("Export complete. Review the hub diff and update progress before committing.")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--worktree", type=Path, help="Reuse an existing linked development checkout")
    parser.add_argument("--out-dir", type=Path, help="Test report directory (new directory for --finish)")
    parser.add_argument("--no-bootstrap", action="store_true", help="Never install a compiler")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--prepare-only", action="store_true", help="Set up sources only, no tests")
    mode.add_argument("--verify", action="store_true", help="Test local work without importing files")
    mode.add_argument("--finish", choices=[*TASK_SUITES, "T8", *REPAIRS, *OPTIMIZATIONS], metavar="TASK",
                      help="Test local work and export only on success, e.g. --finish T3")
    args = parser.parse_args()
    tree = (args.worktree or DEFAULT_WORKTREE).resolve()
    out = args.out_dir or HUB_ROOT / "build/handoff"
    if args.finish:
        run_id = datetime.now().strftime("%Y%m%d_%H%M%S") + f"_{args.finish}_offline"
        out = args.out_dir or HUB_ROOT / "progress/runs" / run_id
        if out.exists():
            raise RuntimeError(f"Choose a new run directory to preserve prior results: {out}")
    out = out.resolve()
    print(f"Worktree: {tree}\nNext task: {next_task()}", flush=True)
    if not (args.verify or args.finish):
        prepare_sources(tree, args.worktree is None)
    else:
        check_worktree(tree)
    if args.prepare_only:
        print("Sources prepared. Tests not run.")
        return 0
    check_baseline(tree, out, args.no_bootstrap)
    if args.finish:
        finish(tree, out, args.finish)
    print(f"Offline checks passed. Reports: {out}")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, KeyError, ValueError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"Setup failed: {exc}", file=sys.stderr)
        if isinstance(exc, subprocess.CalledProcessError) and exc.stderr:
            print(exc.stderr, file=sys.stderr)
        raise SystemExit(1)
