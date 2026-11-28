#!/usr/bin/env python3
"""Run each reference repository's own robot and scene from a sidecar checkout."""

from __future__ import annotations

import argparse
import os
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
UPSTREAM = Path(os.environ.get("UNITREE_UPSTREAM_ROOT", Path.home() / "unitree_demo_upstreams"))
ISAAC_PYTHON = Path(os.environ.get("UNITREE_PYTHON", Path.home() / "anaconda3/envs/unitree_sim_env/bin/python"))
MUJOCO_PYTHON = Path(os.environ.get("MUJOCO_PYTHON", UPSTREAM / ".conda-mujoco/bin/python"))
SOURCES = {
    "lucky": ("lucky", "Unitree G1 Dex3", "MuJoCo tables + red cylinder"),
    "arena": ("arena_0_1", "Unitree G1 WBC Pink", "Galileo lab + brown box + blue bin"),
    "hmg": ("hmg", "Unitree G1", "HumanoidMimicGen drill PnP"),
    "eval_pipe": ("eval", "Fourier GR1-T2", "Exhaust Pipe Sorting"),
    "eval_nut": ("eval", "Fourier GR1-T2", "Nut Pouring"),
    "factory": ("factory", "Biped S62", "Original 12-cell loading factory"),
}
ALIASES = {"D002": "lucky", "D003": "arena", "D004": "hmg", "D005": "eval_pipe", "D006": "factory"}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", choices=(*SOURCES, *ALIASES))
    parser.add_argument("--list", action="store_true", help="List original repositories, scenes and robots.")
    parser.add_argument("--headless", action="store_true", help="Run a finite, non-GUI scene check.")
    parser.add_argument("--replay", action="store_true", help="Replay the downloaded source demonstration (Arena or HMG).")
    parser.add_argument("--scene-only", action="store_true", help="Open the original scene without scripted motion.")
    parser.add_argument("--manual", action="store_true", help="For Lucky, use the upstream keyboard controller without autoplay.")
    parser.add_argument("--random-action", action="store_true", help="For HMG, use its random-action WBC example instead of recorded playback.")
    parser.add_argument("--record-dir", type=Path, help="Write robot.mp4, dashboard.mp4 and telemetry.jsonl.")
    parser.add_argument("--dashboard-port", type=int, default=8765)
    parser.add_argument("--record-seconds", type=float, default=40.0,
                        help="Duration for continuous original-source viewers.")
    args, extra = parser.parse_known_args()
    if args.list:
        for name, (directory, robot, scene) in SOURCES.items():
            print(f"{name:<10} {robot:<22} {scene} [{UPSTREAM / directory}]")
        return
    if args.source is None:
        parser.error("choose --source or --list")
    source = ALIASES.get(args.source, args.source)
    if args.record_seconds <= 0:
        parser.error("--record-seconds must be positive")
    if args.record_dir:
        args.record_dir = args.record_dir.expanduser().resolve()
        if any((args.record_dir / name).exists() for name in ("robot.mp4", "dashboard.mp4")):
            parser.error(f"recording directory already has videos: {args.record_dir}")
    record_flags = (["--record-dir", str(args.record_dir), "--dashboard-port", str(args.dashboard_port)]
                    if args.record_dir else [])
    if args.replay and args.scene_only:
        parser.error("--replay and --scene-only cannot be combined")
    if args.manual and source != "lucky":
        parser.error("--manual is only available for lucky")
    if args.random_action and source != "hmg":
        parser.error("--random-action is only available for hmg")
    if args.scene_only and source in ("lucky", "hmg", "factory"):
        parser.error("--scene-only is only available for arena and EvalTasks")
    directory = UPSTREAM / SOURCES[source][0]
    if not directory.is_dir():
        parser.error(f"upstream checkout missing: {directory}")
    if source in ("lucky", "hmg"):
        python = MUJOCO_PYTHON
    else:
        python = ISAAC_PYTHON
    if not python.is_file():
        parser.error(f"Python interpreter missing: {python}")

    if source == "lucky":
        if args.replay:
            parser.error("--replay is only available for arena and hmg")
        if args.headless:
            command = [str(python), str(ROOT / "integrations/upstream/lucky_smoke.py"),
                       *record_flags, *extra]
        elif args.manual and not args.record_dir:
            command = [str(python), "run.py", *extra]
        else:
            command = [str(python), str(ROOT / "integrations/upstream/lucky_autoplay.py"),
                       *record_flags, "--record-seconds", str(args.record_seconds),
                       *(["--manual"] if args.manual else []), *extra]
    elif source == "hmg":
        if args.record_dir and args.random_action:
            parser.error("HMG recording currently supports its original demonstration replay; omit --random-action")
        do_replay = args.replay or bool(args.record_dir) or (not args.random_action and not args.scene_only and not args.headless)
        if do_replay:
            dataset = directory / "datasets/06_drill_pnp/demo.hdf5"
            if not dataset.is_file():
                parser.error(f"HMG source demonstration missing: {dataset}")
            command = [str(python), str(ROOT / "integrations/upstream/hmg_replay.py"), *record_flags,
                       str(dataset),
                       "--action-source", "state", "--require-task-success", *extra]
            if args.record_dir and "--video-path" not in extra:
                command += ["--video-path", str(args.record_dir / "source_replay.mp4")]
            if args.headless and "--video-path" not in extra and not args.record_dir:
                command += ["--video-path", str(ROOT / "outputs/upstream/hmg_drill_replay.mp4")]
            elif not args.headless and "--video-path" not in extra:
                command += ["--viewer", "--mujoco-gl", "glfw"]
        else:
            command = [str(python), "scripts/demo_random_action.py", "--task", "LMDrillPnP90", *extra]
            if args.headless:
                if "--video-path" not in extra:
                    command += ["--video-path", str(ROOT / "outputs/upstream/hmg_drill.mp4")]
            else:
                command += ["--render", "--mujoco-gl", "glfw"]
    elif source == "factory":
        scene = directory / "scenes/humanoid_loading_factory.usd"
        if not scene.is_file():
            parser.error(f"factory scene missing: {scene}; run the upstream scripts/create_factory_scene.py --headless")
        command = [str(python), str(ROOT / "integrations/upstream/factory_record.py") if args.record_dir
                   else "scripts/preview_single_robot_loading.py", *record_flags, *extra]
        if args.record_dir:
            command += ["--record-seconds", str(args.record_seconds)]
        command += ["--headless", "--check"] if args.headless else ["--once"]
    elif source == "arena" and (args.replay or (bool(args.record_dir) and not args.scene_only)
                                or (not args.headless and not args.scene_only)):
        dataset = directory / "datasets/arena_g1_loco_manipulation_dataset_generated_small.hdf5"
        if not dataset.is_file():
            parser.error(f"Arena demonstration missing: {dataset}")
        # Arena declares --select_episodes with nargs="+"; use = so it cannot
        # consume the following environment subcommand as another episode.
        command = [str(python), str(ROOT / "integrations/upstream/arena_replay_record.py") if args.record_dir
                   else "isaaclab_arena/scripts/replay_demos.py", *record_flags, "--device", "cpu",
                   "--enable_cameras", "--enable_pinocchio", "--dataset_file", str(dataset),
                   "--select_episodes=0", *extra]
        if args.headless:
            command += ["--headless"]
        command += ["galileo_g1_locomanip_pick_and_place", "--object", "brown_box",
                    "--embodiment", "g1_wbc_pink"]
    else:
        if args.replay:
            parser.error("--replay is only available for arena and hmg")
        command = [str(python), str(ROOT / "integrations/upstream/native_isaac.py"), "--source", source,
                   *record_flags, *extra]
        if source in ("eval_pipe", "eval_nut") and not args.scene_only and (not args.headless or args.record_dir) and "--motion" not in extra:
            command += ["--motion", "arms"]
        if args.headless:
            command.append("--headless")

    print(f"Original source: {source}; robot: {SOURCES[source][1]}; scene: {SOURCES[source][2]}", flush=True)
    if source == "factory":
        print("The upstream factory script solves all dual-arm keyframes before opening Isaac Sim; this can take several minutes.", flush=True)
    print("Command:", " ".join(command), flush=True)
    env = os.environ.copy()
    env["PYTHONUNBUFFERED"] = "1"
    if source == "hmg" and args.headless:
        env.setdefault("MUJOCO_GL", "egl")
    if source == "arena" and (args.replay or (bool(args.record_dir) and not args.scene_only)
                              or (not args.headless and not args.scene_only)):
        # Isaac Sim pins OSQP 0.6, while this Arena release's qpsolvers expects
        # OSQP 1.x. Keep the compatible wheel outside the shared Isaac env.
        overlay = UPSTREAM / "python_overlays/arena"
        if overlay.is_dir():
            env["PYTHONPATH"] = str(overlay) + os.pathsep + env.get("PYTHONPATH", "")
    os.chdir(directory)
    os.execvpe(str(python), command, env)


if __name__ == "__main__":
    main()
