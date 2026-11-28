#!/usr/bin/env python3
"""Fetch pinned source checkouts and the two published native-demo datasets.

Repositories stay outside this project.  Arena/EvalTasks LFS files are docs
media and test fixtures, so Git LFS smudge is skipped for their code checkouts.
Use fetch_upstream_nucleus.py separately for public Isaac Sim USD assets.
"""

from __future__ import annotations

import argparse
import hashlib
import os
from pathlib import Path
import subprocess
from urllib.request import Request, urlopen


SOURCES = {
    "lucky": ("https://github.com/luckyrobots/g1-manipulation-challenge.git",
              "0e9d1f9b61772905c9f7997b527f221dc7800fc9", None),
    "hmg": ("https://github.com/NVlabs/humanoidmimicgen.git",
            "d82844dcec242c82d6b82628ccc45933c3ad5cbd", None),
    "arena_0_1": ("https://github.com/isaac-sim/IsaacLab-Arena.git",
                  "f479817431f6a02a6e40e4ea76d89203b59146d4", "release/0.1.1"),
    "eval": ("https://github.com/isaac-sim/IsaacLabEvalTasks.git",
             "460f2878bdcb4db2d21913db789174fb316b73e2", None),
    "factory": ("https://github.com/Hazzzard-LYX/humanoid-loading-factory-sim.git",
                "2b79c7e6cc93d7bddd396a9167bece7b2f4a5c99", None),
}
DATASETS = {
    "hmg/datasets/06_drill_pnp/demo.hdf5": (
        "https://huggingface.co/datasets/linkenv/humanoidmimicgen-g1-source-demo-replay/resolve/main/datasets/06_drill_pnp/demo.hdf5?download=true",
        "bafcb756465c7b7e27a4a091b082fcbd66a355f44a9fbec0987d8ce074e66885",
    ),
    "arena_0_1/datasets/arena_g1_loco_manipulation_dataset_generated_small.hdf5": (
        "https://huggingface.co/datasets/nvidia/Arena-G1-Loco-Manipulation-Task/resolve/arena_v0.1_lab_v2.3/arena_g1_loco_manipulation_dataset_generated_small.hdf5?download=true",
        "879a0334fca46063539a900c8b109fd8a0ec57f4b96be1097e2b412746e4faca",
    ),
}


def run(*command: str, cwd: Path | None = None, env: dict[str, str] | None = None) -> str:
    result = subprocess.run(command, cwd=cwd, env=env, check=True, text=True,
                            stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    return result.stdout.strip()


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def fetch_checkout(root: Path, name: str, url: str, commit: str, branch: str | None) -> None:
    checkout = root / name
    if not checkout.exists():
        command = ["git", "-c", "filter.lfs.process=", "-c", "filter.lfs.smudge=",
                   "-c", "filter.lfs.required=false", "clone", "--filter=blob:none"]
        if branch:
            command += ["--branch", branch]
        command += [url, str(checkout)]
        env = os.environ.copy()
        env["GIT_LFS_SKIP_SMUDGE"] = "1"
        subprocess.run(command, env=env, check=True)
    if not (checkout / ".git").is_dir():
        raise RuntimeError(f"not a Git checkout: {checkout}")
    actual = run("git", "rev-parse", "HEAD", cwd=checkout)
    if actual != commit:
        if run("git", "status", "--porcelain", cwd=checkout):
            raise RuntimeError(f"{checkout} has local edits at {actual}; expected {commit}")
        subprocess.run(["git", "fetch", "--depth", "1", "origin", commit], cwd=checkout, check=True)
        env = os.environ.copy()
        env["GIT_LFS_SKIP_SMUDGE"] = "1"
        subprocess.run(["git", "-c", "filter.lfs.process=", "-c", "filter.lfs.smudge=",
                        "-c", "filter.lfs.required=false", "checkout", "--detach", commit],
                       cwd=checkout, env=env, check=True)
    print(f"SOURCE_OK {name} {commit[:8]} {checkout}", flush=True)


def fetch_dataset(root: Path, relative: str, url: str, expected: str) -> None:
    path = root / relative
    if path.is_file() and sha256(path) == expected:
        print(f"DATASET_OK {path} ({path.stat().st_size:,} bytes)", flush=True)
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".download")
    request = Request(url, headers={"User-Agent": "unitree-upstream-demo-fetch/1.0"})
    with urlopen(request, timeout=120) as response, temporary.open("wb") as output:
        for block in iter(lambda: response.read(1024 * 1024), b""):
            output.write(block)
    actual = sha256(temporary)
    if actual != expected:
        temporary.unlink()
        raise RuntimeError(f"SHA-256 mismatch for {relative}: {actual} != {expected}")
    temporary.replace(path)
    print(f"DATASET_OK {path} ({path.stat().st_size:,} bytes)", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path(os.environ.get(
        "UNITREE_UPSTREAM_ROOT", Path.home() / "unitree_demo_upstreams")))
    parser.add_argument("--check", action="store_true", help="Verify existing files without downloading.")
    args = parser.parse_args()
    root = args.output.expanduser().resolve()
    if not args.check:
        root.mkdir(parents=True, exist_ok=True)
    for name, (url, commit, branch) in SOURCES.items():
        if args.check:
            checkout = root / name
            actual = run("git", "rev-parse", "HEAD", cwd=checkout)
            if actual != commit:
                raise RuntimeError(f"{name}: expected {commit}, found {actual}")
            print(f"SOURCE_OK {name} {commit[:8]} {checkout}", flush=True)
        else:
            fetch_checkout(root, name, url, commit, branch)
    for relative, (url, expected) in DATASETS.items():
        if args.check:
            path = root / relative
            if not path.is_file() or sha256(path) != expected:
                raise RuntimeError(f"missing or corrupt dataset: {path}")
            print(f"DATASET_OK {path} ({path.stat().st_size:,} bytes)", flush=True)
        else:
            fetch_dataset(root, relative, url, expected)


if __name__ == "__main__":
    main()
