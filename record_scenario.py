#!/usr/bin/env python3
"""One recording command for local Design IDs and downloaded original scenes."""

import argparse
from datetime import datetime
import os
from pathlib import Path
import secrets
import subprocess


ROOT = Path(__file__).resolve().parent
parser = argparse.ArgumentParser(description=__doc__)
choice = parser.add_mutually_exclusive_group(required=True)
choice.add_argument("--design-id", choices=[f"D{i:03}" for i in range(1, 7)])
choice.add_argument("--fixed-base", action="store_true", help="Record the original scripted two-hand demo.")
choice.add_argument("--source", choices=("lucky", "arena", "hmg", "eval_pipe", "eval_nut", "factory"))
choice.add_argument("--task", help="Record an existing sim_main.py task ID.")
parser.add_argument("--output-dir", type=Path)
parser.add_argument("--duration", type=float,
                    help="Simulation seconds for continuous viewers; transport timeout when applicable.")
parser.add_argument("--dashboard-port", type=int, default=8765)
parser.add_argument("--headless", action="store_true")
parser.add_argument("--device", default="cpu")
args, extra = parser.parse_known_args()
if args.duration is not None and args.duration <= 0:
    parser.error("--duration must be positive")
duration = args.duration if args.duration is not None else (180.0 if args.design_id in
           ("D002", "D003", "D004", "D005", "D006") else 40.0)
directory = args.output_dir
if directory is None:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    directory = ROOT / "outputs" / "recordings" / f"{stamp}_{secrets.token_hex(3)}"
directory = directory.expanduser().resolve()
if any((directory / name).exists() for name in ("robot.mp4", "dashboard.mp4")):
    parser.error(f"recording directory already has videos: {directory}")
directory.mkdir(parents=True, exist_ok=True)

python = os.environ.get("UNITREE_PYTHON", "/home/arts/anaconda3/envs/unitree_sim_env/bin/python")
common = ["--record-dir", str(directory), "--dashboard-port", str(args.dashboard_port)]
if args.source:
    command = [python, str(ROOT / "tools/upstream_demo_cli.py"), "--source", args.source,
               *common, "--record-seconds", str(duration), *extra]
    if args.headless:
        command += ["--headless"]
    if args.source in ("arena", "eval_pipe", "eval_nut"):
        command += ["--device", args.device]
elif args.fixed_base:
    command = [python, str(ROOT / "scripted_pick_place_demo.py"), *common,
               "--device", args.device, *extra]
    if args.headless:
        command += ["--headless"]
elif args.design_id and args.design_id != "D001":
    command = [python, str(ROOT / "scripted_pick_place_demo.py"), "--transport",
               "--design-id", args.design_id, *common, "--device", args.device,
               "--max-seconds", str(duration), *extra]
    if args.headless:
        command += ["--headless"]
else:
    selector = ["--legacy-design-id", "D001"] if args.design_id else ["--task", args.task]
    command = [python, str(ROOT / "sim_main.py"), *selector, *common,
               "--record-seconds", str(duration), "--device", args.device, *extra]
    if args.headless:
        command += ["--headless"]

print(f"录制目录：{directory}", flush=True)
print(f"网页看板：http://127.0.0.1:{args.dashboard_port}", flush=True)
print("启动命令：" + " ".join(command), flush=True)
raise SystemExit(subprocess.call(command, cwd=ROOT))
