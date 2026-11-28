"""Dispatch scenario flags before Isaac Sim launches; legacy --task stays intact."""
import argparse
import json
import os
from pathlib import Path
import sys

from scenarios.registry import ROOT, get_design, load_registry


def dispatch(argv):
    parser = argparse.ArgumentParser(add_help=False)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--design-id')
    group.add_argument('--design-info')
    group.add_argument('--list-designs', action='store_true')
    args, remaining = parser.parse_known_args(argv)
    if args.list_designs:
        print(f'{"ID":<6} {"NAME":<26} {"BACKEND":<12} {"ROBOT":<8} STATUS')
        for key, row in load_registry().items():
            print(f'{key:<6} {row["name"]:<26} {row["backend"]:<12} {row["robot"]:<8} {row["status"]}')
        return True
    if args.design_info:
        print(json.dumps(dict(design_id=args.design_info.upper(), **get_design(args.design_info)),
                         indent=2, ensure_ascii=False))
        return True
    if not args.design_id:
        return False
    row = get_design(args.design_id)
    if '--task' in remaining:
        raise ValueError('Use either --task or --design-id, not both')
    if args.design_id.upper() == 'D001':
        # Native task still runs through the original sim_main DDS/controller path.
        sys.argv = [sys.argv[0], '--task', row['task_id'], *remaining]
        return False
    if '--no_render' in remaining:
        remaining.remove('--no_render')
        if '--headless' not in remaining:
            remaining.append('--headless')
    if '--action_source' in remaining or any(x.startswith('--enable_') and x.endswith('_dds') for x in remaining):
        raise ValueError('The scripted scenarios do not accept DDS action flags; use D001 or --task')
    target = ROOT / 'scripted_pick_place_demo.py'
    os.execv(sys.executable, [sys.executable, str(target), '--transport',
                             '--design-id', args.design_id.upper(), *remaining])


def prelaunch(argv):
    try:
        return dispatch(argv)
    except ValueError as exc:
        raise SystemExit(f'Design CLI error: {exc}') from exc
