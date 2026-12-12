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
DEV_BRANCH = "codex/xytheta-exploration"
BASE_COMMIT = "b97d0fad5d15c0c7c37cec0499312f74afe6dd1d"
SKIP_SUFFIXES = {".exe", ".obj", ".o", ".a", ".so", ".dll", ".dylib", ".pdb", ".mcap", ".bag", ".pth", ".pt", ".pkl", ".pyc"}
SKIP_SUFFIXES.update({".lib", ".db3", ".onnx", ".pcd", ".ply", ".npz", ".mp4", ".whl"})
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


def check_worktree(worktree: Path) -> Path:
    """Verify the actual linked checkout, including the Git back-pointer."""
    worktree = worktree.resolve()
    if not (worktree / ".git").is_file():
        raise RuntimeError(f"Expected a linked Git worktree: {worktree}")
    gitdir = Path(git_output(worktree, "rev-parse", "--absolute-git-dir").strip())
    backlink = Path((gitdir / "gitdir").read_text(encoding="utf-8").strip())
    if (gitdir / backlink).resolve() != (worktree / ".git").resolve():
        raise RuntimeError(f"Copied or stale .git link at {worktree}")
    if git_output(worktree, "branch", "--show-current").strip() != DEV_BRANCH:
        raise RuntimeError(f"Only {DEV_BRANCH} may receive or export changes")
    if git_output(worktree, "rev-parse", "HEAD").strip() != BASE_COMMIT:
        raise RuntimeError(f"Expected the pinned HT_Explo baseline {BASE_COMMIT}")
    return gitdir / "explore_goal_import.json"


def checked_path(root: Path, rel: str) -> Path:
    parts = rel.split("/")
    if (rel in {"README.md", "MANIFEST.json", "tracked_changes.patch"} or
            "\\" in rel or ":" in rel or any(p in ("", ".", "..") or p.lower() == ".git"
                                          for p in parts) or should_skip(rel)):
        raise ValueError(f"Unsafe overlay path: {rel!r}")
    path = root.joinpath(*parts)
    if path.resolve() != root.resolve().joinpath(*parts):
        raise ValueError(f"Refusing to follow a link in {rel}")
    return path


def verified_files() -> dict[str, str]:
    manifest = json.loads((OVERLAY_DIR / "MANIFEST.json").read_text(encoding="utf-8"))
    if (manifest["source_branch"] != DEV_BRANCH or manifest["base_commit"] != BASE_COMMIT
            or manifest["file_count"] != len(manifest["files"])):
        raise ValueError("Overlay branch, baseline or file count mismatch")
    hashes = {}
    for item in manifest["files"]:
        rel = item["path"]
        if item.get("deleted"):
            raise ValueError(f"Review deletion manually before importing: {rel}")
        src = checked_path(OVERLAY_DIR, rel)
        if (rel in hashes or not src.is_file() or src.stat().st_size != item["size_bytes"]
                or sha256_file(src) != item["sha256"]):
            raise ValueError(f"Duplicate, missing or corrupt overlay file: {rel}")
        hashes[rel] = item["sha256"]
    return hashes


def should_skip(rel_posix: str) -> bool:
    parts = Path(rel_posix).parts
    for p in parts[:-1]:
        if p in SKIP_DIRS or p.startswith(("build_", "install_", "log_")):
            return True
    if Path(rel_posix).suffix.lower() in SKIP_SUFFIXES:
        return True
    return False


def export_from_worktree(worktree: Path) -> None:
    state = check_worktree(worktree)
    branch, head = DEV_BRANCH, BASE_COMMIT
    imported = verified_files()
    if state.exists() and json.loads(state.read_text(encoding="utf-8")) != imported:
        raise RuntimeError("The hub overlay has changed since import. Reconcile it before export.")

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

    # A missing checkout must not silently erase a previous agent's handoff.
    missing = set(imported) - {rel for _, rel in changed_files}
    if missing:
        raise RuntimeError(f"Overlay files missing from changes: {sorted(missing)}")
    for code, rel in changed_files:
        if not checked_path(worktree, rel).is_file() or any(k in code for k in "DRU"):
            raise RuntimeError(f"Review deletion, rename or unresolved change: {rel}")
        dst = checked_path(OVERLAY_DIR, rel)
        if rel not in imported and dst.exists():
            raise RuntimeError(f"Unlisted file in the hub overlay: {rel}. Review before export.")

    manifest_files = []
    for code, rel in sorted(changed_files, key=lambda x: x[1]):
        src = worktree / rel
        dst = OVERLAY_DIR / rel
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        manifest_files.append({
            "status": code,
            "path": rel,
            "size_bytes": src.stat().st_size,
            "sha256": sha256_file(src),
        })

    # A context-only empty line would otherwise become a trailing space
    # when this patch is itself added to the hub. Keep real source lines.
    diff_patch = git_output(worktree, "-c", "diff.suppressBlankEmpty=true", "diff", "HEAD")
    if diff_patch.strip():
        # Git patches use LF. The overlay is -text, so a Windows text-mode
        # write would change every line of an otherwise identical patch.
        (OVERLAY_DIR / "tracked_changes.patch").write_bytes(diff_patch.encode("utf-8"))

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
    state.write_text(json.dumps(verified_files()), encoding="utf-8")
    print(f"Exported {len(manifest_files)} overlay file(s) from {worktree} [{branch} @ {head[:7]}]")


def import_to_worktree(worktree: Path) -> None:
    state = check_worktree(worktree)
    previous = json.loads(state.read_text(encoding="utf-8")) if state.exists() else {}
    hashes = verified_files()
    removed = set(previous) - set(hashes)
    if removed:
        raise RuntimeError(f"Review missing overlay files before import: {sorted(removed)}")
    # Check the entire batch before copying a single file. New upstream
    # versions may replace only pristine baseline or previously imported bytes.
    pending = []
    for rel, expected in hashes.items():
        dst = checked_path(worktree, rel)
        actual = sha256_file(dst) if dst.exists() else None
        if actual == expected:
            continue
        if rel in previous:
            conflict = actual != previous[rel]
        else:
            tracked = git_output(worktree, "ls-files", "--", rel).strip()
            conflict = bool(git_output(worktree, "diff", "--name-only", "HEAD", "--", rel)
                            or (actual is not None and not tracked))
        if conflict:
            raise RuntimeError(f"Local edit at {rel}. Preserved all files. Use --verify for ongoing work.")
        pending.append((OVERLAY_DIR / rel, dst))
    for src, dst in pending:
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
    state.write_text(json.dumps(hashes), encoding="utf-8")
    print(f"Verified {len(hashes)} files, copied {len(pending)} into {worktree} [{DEV_BRANCH}]")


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
