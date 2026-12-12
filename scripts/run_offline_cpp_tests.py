#!/usr/bin/env python3
"""Build and run pure C++17 suites in the independent HT development tree."""
from __future__ import annotations

import argparse
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]
TARE = ROOT.parent / "work/xytheta-exploration/src/tare_planner"
REQUIRED = ("ht_core_test", "xytheta_m3_diagnostics_test", "xytheta_m3_graph_test")
# Keep the C++17 runner independent of ROS/ament tests such as
# xytheta_follower_test.cpp that share the prefix in the upstream tree.
OPTIONAL = ("xytheta_m4_unlock_test", "xytheta_m4_visibility_test",
            "xytheta_m5_decision_test", "xytheta_integration_test",
            "xytheta_offline_regression_test")
DUMPS = {"xytheta_m3_diagnostics_test": "m3_footprints.json",
         "xytheta_m3_graph_test": "m3_gully_case.json",
         "xytheta_offline_regression_test": "offline_regression_results.json"}


def compiler(auto_bootstrap: bool) -> list[str]:
    cxx = os.getenv("CXX")
    if cxx:
        if Path(cxx).is_file():
            return [cxx]
        return [s.strip('"') for s in shlex.split(cxx, posix=os.name != "nt")]
    for name in ("g++", "clang++", "zig"):
        if shutil.which(name):
            return [name, "c++"] if name == "zig" else [name]
    if importlib.util.find_spec("ziglang"):
        return [sys.executable, "-m", "ziglang", "c++"]
    cache = (Path(os.environ.get("LOCALAPPDATA", Path.home() / "AppData/Local"))
             if os.name == "nt" else Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache")))
    zig = "zig.exe" if os.name == "nt" else "zig"
    target = cache / "zig-cpp" / "0.13.0"
    for folder in (cache / "zig-cpp", target / "ziglang"):
        if (folder / zig).is_file() and (folder / "lib/compiler_rt.zig").is_file():
            return [str(folder / zig), "c++"]
    if not auto_bootstrap:
        raise RuntimeError("Set CXX, install g++/clang++/zig, or omit --no-bootstrap")
    # Use the platform wheel via pip, outside both repositories. No system
    # install, archive parsing, or replacing an existing user toolchain.
    subprocess.run([sys.executable, "-m", "pip", "install", "--only-binary=:all:",
                    "--no-deps", "--target", str(target), "ziglang==0.13.0"], check=True)
    return [str(target / "ziglang" / zig), "c++"]


def execute(command: list[str], cwd: Path) -> dict:
    start = time.perf_counter()
    proc = subprocess.run(command, cwd=cwd, capture_output=True, encoding="utf-8", errors="replace")
    return {"argv": command, "return_code": proc.returncode,
            "seconds": round(time.perf_counter() - start, 4),
            "stdout": proc.stdout.strip(), "stderr": proc.stderr.strip()}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--tare-dir", type=Path, default=TARE if TARE.is_dir()
                        else ROOT / "workspace/src/tare_planner")
    parser.add_argument("--out-dir", type=Path, default=ROOT / "build/offline")
    parser.add_argument("--no-bootstrap", action="store_true",
                        help="Do not install a user-local Zig wheel if no compiler is present")
    parser.add_argument("--suite", action="append", help="Only run this test name (repeatable)")
    args = parser.parse_args()
    tare = args.tare_dir.resolve()
    out = args.out_dir.resolve()
    suites = args.suite or [*REQUIRED, *(name for name in OPTIONAL
                                          if (tare / "tests" / (name + ".cpp")).is_file())]
    for name in suites:
        if name not in (*REQUIRED, *OPTIONAL) or not (tare / "tests" / (name + ".cpp")).is_file():
            parser.error(f"Missing or unknown suite {name} under {tare / 'tests'}")
    if not (tare / "include/ht_cost/ht_cost_core.h").is_file():
        parser.error(f"Invalid --tare-dir {tare}")
    out.mkdir(parents=True, exist_ok=True)
    cxx = compiler(not args.no_bootstrap)
    version = execute([*cxx, "--version"], tare)
    results = []
    with tempfile.TemporaryDirectory(prefix="xytheta-") as build:
        for name in suites:
            exe = Path(build) / (name + (".exe" if os.name == "nt" else ""))
            source = Path("tests") / (name + ".cpp")
            comp = execute([*cxx, "-std=c++17", "-O2", "-Wall", "-Wextra",
                            "-Iinclude", source.as_posix(), "-o", str(exe)], tare)
            row = {"suite": name, "source": source.as_posix(),
                   "sha256": hashlib.sha256((tare / source).read_bytes()).hexdigest(),
                   "compile": comp, "passed": False}
            results.append(row)
            if comp["return_code"] == 0:
                cmd = [str(exe)]
                if name in DUMPS:
                    cmd.extend(["--dump-json", DUMPS[name]])
                # A relative dump path avoids narrow-string Windows path conversion.
                run = execute(cmd, out)
                row["run"] = run
                row["passed"] = run["return_code"] == 0
            print(f"[{'PASS' if row['passed'] else 'FAIL'}] {name}")
            for step in (comp, row.get("run", {})):
                for field in ("stdout", "stderr"):
                    if step.get(field):
                        print(step[field])
    ok = bool(results) and all(row["passed"] for row in results)
    report = {"compiler": version, "compile_cwd": "src/tare_planner", "run_cwd": "--out-dir",
              "all_passed": ok, "suite_count": len(results), "suites": results}
    # Keep commands reproducible while omitting machine-specific absolute paths.
    def portable(obj):
        if isinstance(obj, str):
            return (obj.replace(build, "<build>").replace(tare.as_posix(), "<tare>")
                    .replace(str(Path.home()), "<home>").replace(Path.home().as_posix(), "<home>"))
        if isinstance(obj, list):
            return [portable(value) for value in obj]
        if isinstance(obj, dict):
            return {key: portable(value) for key, value in obj.items()}
        return obj
    (out / "test_report.json").write_text(json.dumps(portable(report), indent=2) + "\n", encoding="utf-8")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
