"""Download third-party models and policies at runtime into a local cache.

Nothing from other projects is stored in this repository. Every file is fetched
from the official GitHub repo at a pinned commit and checked against its git blob hash.
"""
from __future__ import annotations

import hashlib
import json
import os
import urllib.request
from pathlib import Path

# (repo, pinned commit). Licences are listed per controller in the README.
PLAYGROUND = ("google-deepmind/mujoco_playground", "380e5bdc05fd9b5cbb8df3067e888b00f0f79c02")
MENAGERIE = ("google-deepmind/mujoco_menagerie", "1b86ece576591213e2b666ebf59508454200ca97")
PG_SRC = "rss2025/mujoco_playground"


def cache_dir() -> Path:
    return Path(os.environ.get("HUMANOID_ZOO_CACHE", Path.home() / ".cache" / "humanoid-zoo"))


def _get(url: str) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": "humanoid-zoo"})
    with urllib.request.urlopen(req, timeout=60) as r:
        return r.read()


def _tree(repo: str, commit: str) -> dict[str, str]:
    """path -> git blob sha for every file in the repo at this commit (cached)."""
    f = cache_dir() / repo / commit / "_tree.json"
    if not f.exists():
        raw = json.loads(_get(f"https://api.github.com/repos/{repo}/git/trees/{commit}?recursive=1"))
        if raw.get("truncated"):
            raise RuntimeError(f"GitHub returned a truncated file list for {repo}")
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_text(json.dumps({t["path"]: t["sha"] for t in raw["tree"] if t["type"] == "blob"}))
    return json.loads(f.read_text())


def fetch(source: tuple[str, str], prefix: str, recursive: bool = False) -> Path:
    """Fetch one file, or the files directly inside a directory, and return the local path."""
    repo, commit = source
    root = cache_dir() / repo / commit
    tree = _tree(repo, commit)
    if prefix in tree:
        paths = [prefix]
    else:
        paths = [p for p in tree if p.startswith(prefix + "/") and (recursive or "/" not in p[len(prefix) + 1:])]
        if not paths:
            raise FileNotFoundError(f"{prefix} not found in {repo}@{commit}")
    for p in paths:
        dst = root / p
        if dst.exists():
            continue
        data = _get(f"https://raw.githubusercontent.com/{repo}/{commit}/{p}")
        if hashlib.sha1(b"blob %d\0" % len(data) + data).hexdigest() != tree[p]:
            raise RuntimeError(f"hash mismatch for {p} from {repo}@{commit}")
        dst.parent.mkdir(parents=True, exist_ok=True)
        dst.write_bytes(data)
    return root / prefix


def playground_assets(robot_dir: str, menagerie_dir: str, extra: tuple[str, ...] = ()) -> dict[str, bytes]:
    """The same name -> bytes asset dict that Playground's get_assets() builds for a robot."""
    pg = f"{PG_SRC}/_src/locomotion/{robot_dir}/xmls"
    # (source, directory, xml files only); later entries win, as upstream.
    dirs = [(PLAYGROUND, pg, True), (PLAYGROUND, f"{pg}/assets", False),
            (MENAGERIE, menagerie_dir, True), (MENAGERIE, f"{menagerie_dir}/assets", False)]
    dirs += [(MENAGERIE, f"{menagerie_dir}/{e}", False) for e in extra]
    out: dict[str, bytes] = {}
    for source, path, xml_only in dirs:
        try:
            d = fetch(source, path)
        except FileNotFoundError:  # not every robot has a Playground assets folder
            continue
        for f in sorted(d.iterdir()):
            if f.is_file() and (f.suffix == ".xml" or not xml_only):
                out[f.name] = f.read_bytes()
    return out


def playground_scene(robot_dir: str, scene: str) -> Path:
    return fetch(PLAYGROUND, f"{PG_SRC}/_src/locomotion/{robot_dir}/xmls") / scene


def policy_path(name: str) -> Path:
    return fetch(PLAYGROUND, f"{PG_SRC}/experimental/sim2sim/onnx/{name}")
