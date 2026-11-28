#!/usr/bin/env python3
"""Mirror USD assets referenced by the upstream Arena and EvalTasks scenes.

The source projects point to NVIDIA's public Isaac 5.1 asset server.  Preserve
its relative tree outside the main repository so nested USD references work
offline and downloaded files do not become part of a Git commit.
"""

from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
import os
from pathlib import Path
import time
from urllib.error import HTTPError
from urllib.parse import quote, unquote, urljoin, urlsplit
from urllib.request import Request, urlopen

from isaaclab.app import AppLauncher


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--asset", choices=("arena_g1", "arena_room", "arena_box", "arena_bin",
                                        "arena_wbc_urdf", "arena_wbc_stand", "arena_wbc_walk",
                                        "eval_ground", "eval_gr1t2", "eval_pipe", "eval_table", "eval_bin",
                                        "eval_black_bin", "eval_nut_table", "eval_nut_scale",
                                        "eval_nut_bowl", "eval_nut_beaker", "eval_nut",
                                        "eval_nut_bin"), action="append")
parser.add_argument("--output", type=Path,
                    default=Path(os.environ.get("UNITREE_UPSTREAM_ROOT", Path.home() / "unitree_demo_upstreams")) / "nucleus")
parser.add_argument("--refresh", action="store_true", help="Re-download selected roots and dependencies.")
args = parser.parse_args()
app = AppLauncher(headless=True).app
from pxr import Sdf, UsdUtils


PROD = "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Assets/Isaac/5.1/Isaac"
ROOTS = {
    "arena_g1": f"{PROD}/Samples/Groot/Robots/g1_29dof_with_hand_rev_1_0.usd",
    "arena_room": f"{PROD}/IsaacLab/Arena/assets/background_library/galileo_locomanip/galileo_locomanip.usd",
    "arena_box": f"{PROD}/IsaacLab/Arena/assets/object_library/brown_box/brown_box.usd",
    "arena_bin": f"{PROD}/IsaacLab/Mimic/exhaust_pipe_task/exhaust_pipe_assets/blue_sorting_bin.usd",
    "arena_wbc_urdf": f"{PROD}/IsaacLab/Arena/wbc_policy/robot_model/g1/g1_29dof_with_hand.urdf",
    "arena_wbc_stand": f"{PROD}/IsaacLab/Arena/wbc_policy/models/homie_v2/stand.onnx",
    "arena_wbc_walk": f"{PROD}/IsaacLab/Arena/wbc_policy/models/homie_v2/walk.onnx",
    "eval_ground": f"{PROD}/Environments/Grid/default_environment.usd",
    "eval_gr1t2": f"{PROD}/Robots/FourierIntelligence/GR-1/GR1T2_fourier_hand_6dof/GR1T2_fourier_hand_6dof.usd",
    "eval_pipe": f"{PROD}/IsaacLab/Mimic/exhaust_pipe_task/exhaust_pipe_assets/blue_exhaust_pipe.usd",
    "eval_table": f"{PROD}/IsaacLab/Mimic/exhaust_pipe_task/exhaust_pipe_assets/table.usd",
    "eval_bin": f"{PROD}/IsaacLab/Mimic/exhaust_pipe_task/exhaust_pipe_assets/blue_sorting_bin.usd",
    "eval_black_bin": f"{PROD}/IsaacLab/Mimic/exhaust_pipe_task/exhaust_pipe_assets/black_sorting_bin.usd",
    "eval_nut_table": f"{PROD}/IsaacLab/Mimic/nut_pour_task/nut_pour_assets/table.usd",
    "eval_nut_scale": f"{PROD}/IsaacLab/Mimic/nut_pour_task/nut_pour_assets/sorting_scale.usd",
    "eval_nut_bowl": f"{PROD}/IsaacLab/Mimic/nut_pour_task/nut_pour_assets/sorting_bowl_yellow.usd",
    "eval_nut_beaker": f"{PROD}/IsaacLab/Mimic/nut_pour_task/nut_pour_assets/sorting_beaker_red.usd",
    "eval_nut": f"{PROD}/IsaacLab/Mimic/nut_pour_task/nut_pour_assets/factory_m16_nut_green.usd",
    "eval_nut_bin": f"{PROD}/IsaacLab/Mimic/nut_pour_task/nut_pour_assets/sorting_bin_blue.usd",
}
PREFIX = "/Assets/Isaac/5.1/Isaac/"
USD_SUFFIXES = (".usd", ".usda", ".usdc")
MATERIAL_SUFFIXES = (".png", ".jpg", ".jpeg", ".exr", ".tif", ".tiff", ".mdl")


def local_path(url: str) -> Path:
    parsed = urlsplit(url)
    if parsed.hostname not in ("omniverse-content-production.s3.us-west-2.amazonaws.com",
                               "omniverse-content-staging.s3.us-west-2.amazonaws.com"):
        raise ValueError(f"unexpected host: {url}")
    path = unquote(parsed.path)
    if not path.startswith(PREFIX):
        raise ValueError(f"outside Isaac 5.1 asset tree: {url}")
    relative = Path(path.removeprefix(PREFIX))
    if ".." in relative.parts:
        raise ValueError(f"unsafe asset path: {url}")
    return args.output / relative


def download(url: str) -> Path:
    path = local_path(url)
    if not args.refresh and path.is_file() and path.stat().st_size:
        return path
    path.parent.mkdir(parents=True, exist_ok=True)
    request = Request(url, headers={"User-Agent": "unitree-upstream-usd-mirror/1.0"})
    last_error = None
    for attempt in range(3):
        try:
            with urlopen(request, timeout=120) as response:
                data = response.read()
            if not data:
                raise RuntimeError("empty asset")
            temporary = path.with_suffix(path.suffix + ".download")
            temporary.write_bytes(data)
            temporary.replace(path)
            print(f"FETCH {path.relative_to(args.output)} {len(data):,} bytes", flush=True)
            return path
        except Exception as exc:
            last_error = exc
            time.sleep(attempt + 1)
    raise RuntimeError(f"failed to download {url}: {last_error}")


def existing_udim_tile(url: str) -> str | None:
    try:
        with urlopen(Request(url, method="HEAD"), timeout=20):
            return url
    except HTTPError as exc:
        if exc.code == 404:
            return None
        raise


def main():
    selected = args.asset or list(ROOTS)
    queue = list(dict.fromkeys(ROOTS[name] for name in selected))
    seen: set[str] = set()
    udim_patterns: set[str] = set()
    failures: list[tuple[str, str]] = []
    manifest = args.output / "upstream_manifest.json"
    prior = json.loads(manifest.read_text()) if manifest.is_file() else {"assets": []}
    records = {item["path"]: item for item in prior["assets"]}
    try:
        while queue:
            url = queue.pop(0)
            if url in seen:
                continue
            seen.add(url)
            try:
                path = download(url)
                digest = hashlib.sha256(path.read_bytes()).hexdigest()
                records[str(path.relative_to(args.output))] = {
                    "path": str(path.relative_to(args.output)), "url": url,
                    "bytes": path.stat().st_size, "sha256": digest,
                }
                if path.suffix.lower() in USD_SUFFIXES:
                    layer = Sdf.Layer.FindOrOpen(str(path))
                    if layer is None:
                        raise RuntimeError(f"USD layer cannot be opened: {path}")
                    for dependency in layer.GetExternalReferences():
                        if dependency.startswith(("./", "../")) or "://" not in dependency:
                            target = urljoin(url, quote(dependency, safe="/._-"))
                        else:
                            target = dependency
                        if target not in seen:
                            queue.append(target)
                    # Texture and MDL paths are authored as asset attributes, not USD layer
                    # references, so GetExternalReferences() does not report them.
                    # Resolve them against this local mirror and fetch missing files.
                    _, resolved_assets, unresolved_assets = UsdUtils.ComputeAllDependencies(str(path))
                    mirror_root = args.output.resolve()
                    for asset in (*resolved_assets, *unresolved_assets):
                        asset_path = Path(str(asset))
                        if asset_path.suffix.lower() not in MATERIAL_SUFFIXES:
                            continue
                        if asset_path.name in {"OmniPBR.mdl", "OmniGlass.mdl"}:
                            continue  # Isaac Sim provides these standard shaders.
                        if not asset_path.is_absolute():
                            asset_path = path.parent / asset_path
                        try:
                            relative = asset_path.resolve().relative_to(mirror_root)
                        except ValueError:
                            continue
                        target = f"{PROD}/{quote(relative.as_posix(), safe='/._-')}"
                        if "%3CUDIM%3E" in target:
                            if target in udim_patterns:
                                continue
                            udim_patterns.add(target)
                            tile_urls = [target.replace("%3CUDIM%3E", str(tile)) for tile in range(1001, 1021)]
                            with ThreadPoolExecutor(max_workers=10) as pool:
                                queue.extend(url for url in pool.map(existing_udim_tile, tile_urls) if url)
                            continue
                        if target not in seen:
                            queue.append(target)
            except Exception as exc:
                failures.append((url, str(exc)))
                print(f"FAILED {url}: {exc}", flush=True)
        manifest.parent.mkdir(parents=True, exist_ok=True)
        manifest.write_text(json.dumps({"assets": sorted(records.values(), key=lambda item: item["path"]),
                                        "failures": failures}, indent=2) + "\n")
        print(f"ASSET_TREE_DONE files={len(records)} failures={len(failures)} manifest={manifest}", flush=True)
        if failures:
            raise RuntimeError(f"{len(failures)} upstream asset dependencies failed")
    finally:
        app.close()


if __name__ == "__main__":
    main()
