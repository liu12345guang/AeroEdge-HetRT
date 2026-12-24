#!/usr/bin/env python3
"""Idempotent incremental mirror from local AeroEdge-HetRT repo to Google Drive Fpga_prj/.

Features:
- Mirrors clean source, docs, RTL, scripts, docker, and curated figures/waveforms.
- Excludes local build caches (.git, build/, obj_dir/, __pycache__, etc.).
- Updates existing Drive files in-place via `gdrive mutate update` so Drive file IDs,
  links, and comments remain stable across milestones.
- Tracks SHA-256 hashes in `.gdrive_sync_state.json` (gitignored) so unchanged files
  are skipped automatically (pass --force to upload/update everything).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path

DEFAULT_DRIVE_PARENT_ID = "1IsbZLypUjlUyHdfzxN_5efyLPt3YZlpw"  # Fpga_prj/
DEFAULT_DRIVE_ROOT_NAME = "AeroEdge-HetRT"
FOLDER_MIME = "application/vnd.google-apps.folder"

EXCLUDED_DIRS = {
    ".git",
    "build",
    "obj_dir",
    "__pycache__",
    ".pytest_cache",
    ".venv",
    "venv",
    ".vscode",
    ".idea",
}
EXCLUDED_PREFIXES = ("cmake-build-",)
EXCLUDED_FILES = {
    ".gdrive_sync_state.json",
    ".DS_Store",
}
EXCLUDED_SUFFIXES = (".o", ".a", ".pyc", ".pyo", ".swp", ".log", ".csv")


def run_gdrive(args: list[str], max_retries: int = 6) -> str:
    cmd = ["gdrive", *args]
    backoffs = [5, 10, 20, 35, 50, 65]
    for attempt in range(max_retries + 1):
        res = subprocess.run(cmd, capture_output=True, text=True, check=False)
        if res.returncode == 0:
            if args and args[0] == "mutate":
                time.sleep(0.35)
            return res.stdout.strip()
        err_low = (res.stderr + "\n" + res.stdout).lower()
        is_rate_limit = any(
            tok in err_low
            for tok in (
                "ratelimitexceeded",
                "rate_limit_exceeded",
                "quota exceeded",
                "error 429",
                "error 503",
            )
        )
        if is_rate_limit and attempt < max_retries:
            wait_s = backoffs[min(attempt, len(backoffs) - 1)]
            print(f"  [RETRY] Drive API rate-limited; waiting {wait_s}s...", flush=True)
            time.sleep(wait_s)
            continue
        raise RuntimeError(
            f"Command failed ({res.returncode}): {' '.join(cmd)}\n"
            f"stdout: {res.stdout}\nstderr: {res.stderr}"
        )
    raise RuntimeError(f"Unreachable retry exit for {' '.join(cmd)}")


def parse_json_obj(raw: str) -> object:
    if not raw:
        return []
    return json.loads(raw)


def field_ci(d: dict, *keys: str) -> str:
    lower = {k.lower(): v for k, v in d.items()}
    for k in keys:
        if k.lower() in lower and lower[k.lower()] is not None:
            return str(lower[k.lower()])
    return ""


def list_drive_folder(folder_id: str) -> dict[str, dict[str, str]]:
    """Return mapping name -> {'id': ..., 'is_folder': bool}."""
    raw = run_gdrive(["readonly", "ls", folder_id, "--json"])
    items = parse_json_obj(raw)
    if isinstance(items, dict):
        items = items.get("files") or items.get("items") or []
    entries: dict[str, dict[str, str]] = {}
    for item in items:
        if not isinstance(item, dict):
            continue
        name = field_ci(item, "name")
        fid = field_ci(item, "id")
        mime = field_ci(item, "mimeType", "mime_type", "type")
        is_folder = (mime == FOLDER_MIME) or (mime.lower() == "folder")
        if name and fid:
            entries[name] = {"id": fid, "is_folder": "1" if is_folder else "0"}
    return entries


def extract_id_from_output(raw: str) -> str:
    if not raw:
        return ""
    try:
        obj = json.loads(raw)
        if isinstance(obj, dict):
            fid = field_ci(obj, "id", "fileId", "folderId")
            if fid:
                return fid
            for sub in obj.values():
                if isinstance(sub, dict):
                    fid = field_ci(sub, "id")
                    if fid:
                        return fid
    except json.JSONDecodeError:
        pass
    m = re.search(r"\b(?:id|ID)\s*[:=]\s*([A-Za-z0-9_-]{15,})", raw)
    if m:
        return m.group(1)
    return ""


def ensure_drive_folder(parent_id: str, name: str, cache: dict[str, dict[str, dict[str, str]]]) -> str:
    if parent_id not in cache:
        cache[parent_id] = list_drive_folder(parent_id)
    existing = cache[parent_id].get(name)
    if existing and existing["is_folder"] == "1":
        return existing["id"]
    raw = run_gdrive(["mutate", "mkdir", name, "--parent", parent_id, "--json"])
    fid = extract_id_from_output(raw)
    if not fid:
        cache[parent_id] = list_drive_folder(parent_id)
        fid = cache[parent_id][name]["id"]
    else:
        cache[parent_id][name] = {"id": fid, "is_folder": "1"}
    cache[fid] = {}
    return fid


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def should_skip_dir(name: str) -> bool:
    if name in EXCLUDED_DIRS:
        return True
    return any(name.startswith(p) for p in EXCLUDED_PREFIXES)


def should_skip_file(name: str) -> bool:
    if name in EXCLUDED_FILES:
        return True
    return name.endswith(EXCLUDED_SUFFIXES)


def sync_tree(
    repo_root: Path,
    drive_parent_id: str,
    drive_root_name: str,
    force: bool,
    dry_run: bool,
) -> None:
    state_path = repo_root / ".gdrive_sync_state.json"
    state: dict[str, dict[str, str]] = {}
    if state_path.exists() and not force:
        try:
            state = json.loads(state_path.read_text(encoding="utf-8"))
        except Exception:
            state = {}

    folder_cache: dict[str, dict[str, dict[str, str]]] = {}
    root_folder_id = ensure_drive_folder(drive_parent_id, drive_root_name, folder_cache)
    dir_ids: dict[Path, str] = {Path("."): root_folder_id}

    uploaded = 0
    updated = 0
    skipped = 0

    try:
        for cur_root, dirnames, filenames in os.walk(repo_root):
            dirnames[:] = sorted(d for d in dirnames if not should_skip_dir(d))
            filenames = sorted(f for f in filenames if not should_skip_file(f))

            rel_dir = Path(cur_root).relative_to(repo_root)
            if rel_dir not in dir_ids:
                parent_rel = rel_dir.parent
                parent_id = dir_ids[parent_rel]
                dir_ids[rel_dir] = ensure_drive_folder(parent_id, rel_dir.name, folder_cache)
            drive_dir_id = dir_ids[rel_dir]

            if drive_dir_id not in folder_cache:
                folder_cache[drive_dir_id] = list_drive_folder(drive_dir_id)

            for fname in filenames:
                local_file = Path(cur_root) / fname
                rel_key = (rel_dir / fname).as_posix().removeprefix("./")
                digest = sha256_file(local_file)

                remote_entry = folder_cache[drive_dir_id].get(fname)
                prev = state.get(rel_key)
                if (
                    not force
                    and prev
                    and prev.get("sha256") == digest
                    and remote_entry
                    and remote_entry["id"] == prev.get("id")
                ):
                    skipped += 1
                    continue

                if dry_run:
                    action = "UPDATE" if remote_entry else "UPLOAD"
                    print(f"[DRY-RUN] {action} {rel_key}", flush=True)
                    continue

                if remote_entry and remote_entry["is_folder"] == "0":
                    fid = remote_entry["id"]
                    run_gdrive(["mutate", "update", fid, str(local_file)])
                    state[rel_key] = {"id": fid, "sha256": digest}
                    updated += 1
                    print(f"  [UPDATED]  {rel_key}", flush=True)
                else:
                    raw = run_gdrive(
                        ["mutate", "upload", str(local_file), "--parent", drive_dir_id, "--json"]
                    )
                    fid = extract_id_from_output(raw)
                    if not fid:
                        folder_cache[drive_dir_id] = list_drive_folder(drive_dir_id)
                        fid = folder_cache[drive_dir_id][fname]["id"]
                    else:
                        folder_cache[drive_dir_id][fname] = {"id": fid, "is_folder": "0"}
                    state[rel_key] = {"id": fid, "sha256": digest}
                    uploaded += 1
                    print(f"  [UPLOADED] {rel_key}", flush=True)
    finally:
        if not dry_run:
            state_path.write_text(json.dumps(state, indent=2, sort_keys=True) + "\n", encoding="utf-8")

    print(
        f"\nGoogle Drive sync complete -> Fpga_prj/{drive_root_name}/ "
        f"(folder_id={root_folder_id}): "
        f"uploaded={uploaded}, updated={updated}, skipped={skipped}"
    )


def main() -> int:
    parser = argparse.ArgumentParser(description="Sync AeroEdge-HetRT repo to Google Drive Fpga_prj/")
    parser.add_argument("--parent-id", default=DEFAULT_DRIVE_PARENT_ID)
    parser.add_argument("--folder-name", default=DEFAULT_DRIVE_ROOT_NAME)
    parser.add_argument("--force", action="store_true", help="Re-sync all files ignoring local SHA cache")
    parser.add_argument("--dry-run", action="store_true", help="Show planned sync operations without mutating Drive")
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parent.parent
    sync_tree(repo_root, args.parent_id, args.folder_name, args.force, args.dry_run)
    return 0


if __name__ == "__main__":
    sys.exit(main())
