#!/usr/bin/env python3
"""Bidirectional sync between an HT_Explo development worktree and explore_goal/code_overlay.

Safety guardrails:
- Refuses to write into a worktree checked out on the protected `real/scout-helios32` branch.
- Skips build directories, binaries, large bag/weight files, and temporary caches.
- Exports tracked modifications as `code_overlay/tracked_changes.patch` plus full file copies
  and a SHA-256 `code_overlay/MANIFEST.json` for deterministic multi-agent handoff.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import shutil
import subprocess
from pathlib import Path

HUB_ROOT = Path(__file__).resolve().parents[1]
OVERLAY_DIR = HUB_ROOT / "code_overlay"
PROTECTED_BRANCHES = {"real/scout-helios32", "main", "master"}
SKIP_SUFFIXES = {".exe", ".obj", ".o", ".a", ".so", ".dll", ".dylib", ".pdb", ".mcap", ".bag", ".pth", ".pt", ".pkl", ".pyc"}
SKIP_DIRS = {".git", "build", "install", "log", "__pycache__", ".pytest_cache", ".venv", "venv"}


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def git_output(cwd: Path, *args: str) -> str:
    res = subprocess.run(
        ["git", "-C", str(cwd), *args],
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=True,
    )
    return res.stdout


def should_skip(rel_posix: str) -> bool:
    parts = Path(rel_posix).parts
    for p in parts[:-1]:
        if p in SKIP_DIRS or p.startswith(("build_", "install_", "log_")):
            return True
    if Path(rel_posix).suffix.lower() in SKIP_SUFFIXES:
        return True
    return False


def export_from_worktree(worktree: Path) -> None:
    branch = git_output(worktree, "rev-parse", "--abbrev-ref", "HEAD").strip()
    head = git_output(worktree, "rev-parse", "HEAD").strip()
    if branch == "real/scout-helios32":
        raise RuntimeError("Refusing to export from protected vehicle branch real/scout-helios32; use codex/xytheta-exploration worktree.")

    status_raw = subprocess.run(
        ["git", "-C", str(worktree), "status", "--porcelain", "-z", "-uall"],
        capture_output=True,
        check=True,
    ).stdout.decode("utf-8", errors="replace")

    entries = [e for e in status_raw.split("\0") if e]
    changed_files: list[tuple[str, str]] = []
    i = 0
    while i < len(entries):
        item = entries[i]
        xy = item[:2]
        rel = item[3:].replace("\\", "/")
        if "R" in xy or "C" in xy:
            i += 1
        if not should_skip(rel):
            changed_files.append((xy.strip() or "M", rel))
        i += 1

    # Update files in-place and remove only stale files (avoids OneDrive folder rmdir locks on Windows)
    expected_rels = {rel for _, rel in changed_files} | {"README.md", "MANIFEST.json", "tracked_changes.patch"}
    for existing in list(OVERLAY_DIR.rglob("*")):
        if existing.is_file():
            rel_existing = existing.relative_to(OVERLAY_DIR).as_posix()
            if rel_existing not in expected_rels:
                existing.unlink()

    manifest_files = []
    for code, rel in sorted(changed_files, key=lambda x: x[1]):
        src = worktree / rel
        if not src.exists() or src.is_dir():
            manifest_files.append({"status": code, "path": rel, "deleted": True})
            continue
        dst = OVERLAY_DIR / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        manifest_files.append({
            "status": code,
            "path": rel,
            "size_bytes": src.stat().st_size,
            "sha256": sha256_file(src),
        })

    diff_patch = git_output(worktree, "diff", "HEAD")
    if diff_patch.strip():
        (OVERLAY_DIR / "tracked_changes.patch").write_text(diff_patch, encoding="utf-8")

    manifest = {
        "source_branch": branch,
        "base_commit": head,
        "file_count": len(manifest_files),
        "files": manifest_files,
    }
    (OVERLAY_DIR / "MANIFEST.json").write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False) + "\n",
        encoding="utf-8",
    )
    print(f"Exported {len(manifest_files)} overlay file(s) from {worktree} [{branch} @ {head[:7]}]")


def import_to_worktree(worktree: Path) -> None:
    branch = git_output(worktree, "rev-parse", "--abbrev-ref", "HEAD").strip()
    if branch in PROTECTED_BRANCHES:
        raise RuntimeError(f"Refusing to overwrite protected branch '{branch}'. Switch worktree to codex/xytheta-exploration.")

    manifest_path = OVERLAY_DIR / "MANIFEST.json"
    if not manifest_path.exists():
        raise FileNotFoundError(f"Missing {manifest_path}")
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))

    copied = 0
    for item in manifest.get("files", []):
        rel = item["path"]
        if item.get("deleted"):
            continue
        src = OVERLAY_DIR / rel
        if not src.exists():
            raise FileNotFoundError(f"Missing overlay file: {src}")
        actual_hash = sha256_file(src)
        if item.get("sha256") and actual_hash != item["sha256"]:
            raise ValueError(f"SHA-256 mismatch on overlay file {rel}")
        dst = worktree / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        copied += 1
    print(f"Synced {copied} overlay file(s) into {worktree} [{branch}]")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--from-worktree", type=Path, help="Export modified/new files from HT_Explo worktree into code_overlay/")
    group.add_argument("--to-worktree", type=Path, help="Apply code_overlay/ files into an HT_Explo development worktree")
    args = parser.parse_args()
    if args.from_worktree:
        export_from_worktree(args.from_worktree.resolve())
    else:
        import_to_worktree(args.to_worktree.resolve())


if __name__ == "__main__":
    main()
