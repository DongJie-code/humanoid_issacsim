#!/usr/bin/env python3
"""Original-scene baseline CLI; D001–D005 follow the new source mapping."""
import argparse
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integrations.upstream.native_catalog import REFERENCE_ROOT, get_native, load_catalog, native_info


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    choice = parser.add_mutually_exclusive_group(required=True)
    choice.add_argument("--design-id", choices=list(load_catalog()))
    choice.add_argument("--design-info", choices=list(load_catalog()))
    choice.add_argument("--list-designs", action="store_true")
    parser.add_argument("--subscene", choices=("pipe", "nut"))
    args, extra = parser.parse_known_args(argv)
    if args.list_designs:
        print(f'{"ID":<6} {"ROBOT":<34} {"SIMULATOR":<12} VALIDATION')
        for design in load_catalog():
            row = native_info(design)
            print(f'{design:<6} {row["robot"]:<34} {row["simulator"]:<12} {row["validation"]}')
        return
    if args.design_info:
        print(json.dumps(native_info(args.design_info, args.subscene), indent=2))
        return
    row = get_native(args.design_id, args.subscene)
    python = Path(os.environ.get("MUJOCO_PYTHON", REFERENCE_ROOT / ".conda-mujoco/bin/python")) if row["simulator"] == "MuJoCo" else Path(os.environ.get("UNITREE_PYTHON", Path.home() / "anaconda3/envs/unitree_sim_env/bin/python"))
    if not python.is_file():
        parser.error(f"Original source Python missing: {python}")
    command = [str(python), str(ROOT / "integrations/upstream/native_preview.py"), "--design-id", args.design_id]
    if args.subscene:
        command.extend(["--subscene", args.subscene])
    command.extend(extra)
    env = os.environ.copy()
    env["PYTHONUNBUFFERED"] = "1"
    env.setdefault("OMP_NUM_THREADS", "4")
    env.setdefault("OPENBLAS_NUM_THREADS", "1")
    env.setdefault("MKL_NUM_THREADS", "4")
    if row["source"] == "arena":
        overlay = REFERENCE_ROOT / "python_overlays/arena"
        if overlay.is_dir():
            env["PYTHONPATH"] = str(overlay) + os.pathsep + env.get("PYTHONPATH", "")
    print(f'Original baseline: {args.design_id}, {row["robot"]}, {row["simulator"]}', flush=True)
    os.execvpe(str(python), command, env)


if __name__ == "__main__":
    main()
