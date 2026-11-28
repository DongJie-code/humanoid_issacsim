"""Dispatch scene CLI flags before importing Isaac Sim or DDS."""
import argparse
import json
import os
import sys

from scenes.scene_registry import ROOT, design_info, get_design, load_registry, project_path


def dispatch(argv):
    parser = argparse.ArgumentParser(add_help=False, allow_abbrev=False)
    selector = parser.add_mutually_exclusive_group()
    selector.add_argument("--design-id")
    selector.add_argument("--design-info")
    selector.add_argument("--list-designs", action="store_true")
    selector.add_argument("--legacy-design-id")
    selector.add_argument("--native-design-id")
    args, remaining = parser.parse_known_args(argv)
    if args.native_design_id:
        if any(x == "--task" or x.startswith("--task=") for x in remaining):
            raise ValueError("Use either --task or --native-design-id, not both")
        from integrations.upstream.native_catalog import get_native
        row = get_native(args.native_design_id)
        target = ROOT / "tools/native_scene_cli.py"
        os.execv(sys.executable, [sys.executable, str(target), "--design-id", row["design_id"], *remaining])
    if args.legacy_design_id:
        from scenarios.launcher import prelaunch
        return prelaunch(["--design-id", args.legacy_design_id, *remaining])
    if args.list_designs:
        print(f'{"ID":<6} {"NAME":<43} {"ROBOT":<8} STATUS')
        for key, row in load_registry().items():
            status = row["status"] if project_path(row["scene"]).is_file() else "assets_missing"
            print(f'{key:<6} {row["name"]:<43} {row["robot"]:<8} {status}')
        return True
    if args.design_info:
        print(json.dumps(design_info(args.design_info), ensure_ascii=False, indent=2))
        return True
    if not args.design_id:
        return False
    if any(x == "--task" or x.startswith("--task=") for x in remaining):
        raise ValueError("Use either --task or --design-id, not both")
    row = get_design(args.design_id)
    if not project_path(row["scene"]).is_file():
        raise ValueError(f'Scene assets missing: {row["scene"]}; see docs/SCENE_INTEGRATION.md')
    target = ROOT / "scenes/scene_loader.py"
    os.execv(sys.executable, [sys.executable, str(target), "--design-id", args.design_id.upper(), *remaining])


def prelaunch(argv):
    try:
        return dispatch(argv)
    except (ValueError, FileNotFoundError) as exc:
        raise SystemExit(f"Scene CLI error: {exc}") from exc
