#!/usr/bin/env python3
"""Launch unmodified upstream Isaac Lab scenes with their original robots.

The upstream packages live outside this repository.  This entry point only
selects their environment registrations and advances the real simulation.
"""

from __future__ import annotations

import argparse
import itertools
import math
import os
from pathlib import Path
import sys
from urllib.parse import unquote, urlsplit

PROJECT_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT_ROOT))


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--source", required=True, choices=("arena", "eval_pipe", "eval_nut"))
parser.add_argument("--steps", type=int, help="Simulation steps; GUI stays open until closed when omitted.")
parser.add_argument("--num_envs", type=int, default=1)
parser.add_argument("--motion", choices=("scene", "arms"), default="scene",
                    help="For EvalTasks, move the original GR1-T2 arms with safe joint targets.")
parser.add_argument("--record-dir", type=Path, help="Save scene and live sensor dashboard MP4 files.")
parser.add_argument("--dashboard-port", type=int, default=8765)
from isaaclab.app import AppLauncher

AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
if (args.steps is not None and args.steps < 0) or args.num_envs < 1:
    parser.error("--steps must be >= 0 and --num_envs must be >= 1")
args.enable_cameras = True
if args.record_dir:
    from visualization.recording import check_dependencies
    check_dependencies()
    args.record_dir = args.record_dir.resolve()

if args.source == "arena":
    # Arena's Pink controller uses the Isaac Lab Pinocchio build.
    import pinocchio  # noqa: F401

app = AppLauncher(args).app
print(f"UPSTREAM_APP_STARTED source={args.source}", flush=True)

import gymnasium as gym
import torch
from visualization.isaac_scene_recorder import IsaacSceneRecorder, add_recording_camera


MIRROR = Path(os.environ.get("UNITREE_UPSTREAM_ROOT", Path.home() / "unitree_demo_upstreams")) / "nucleus"
NUCLEUS_PREFIX = "/Assets/Isaac/5.1/Isaac/"


def local_asset(url: str) -> str:
    """Use the downloaded copy of an upstream USD, preserving its relative references."""
    path = unquote(urlsplit(url).path)
    if not path.startswith(NUCLEUS_PREFIX):
        return url
    candidate = MIRROR / path.removeprefix(NUCLEUS_PREFIX)
    if candidate.is_file():
        print(f"UPSTREAM_LOCAL_ASSET {candidate}", flush=True)
        return str(candidate)
    return url


def create_environment():
    if args.source == "arena":
        from isaaclab_arena.environments.arena_env_builder import ArenaEnvBuilder
        from isaaclab_arena.examples.example_environments.galileo_g1_locomanip_pick_and_place_environment import (
            GalileoG1LocomanipPickAndPlaceEnvironment,
        )
        from isaaclab_arena.assets.background_library import GalileoLocomanipBackground
        from isaaclab_arena.assets.object_library import BlueSortingBin, BrownBox

        for asset_class in (GalileoLocomanipBackground, BlueSortingBin, BrownBox):
            asset_class.usd_path = local_asset(asset_class.usd_path)

        arena_args = argparse.Namespace(
            object="brown_box",
            embodiment="g1_wbc_pink",
            teleop_device=None,
            enable_cameras=True,
            mimic=False,
            device=args.device,
            num_envs=args.num_envs,
            disable_fabric=args.device == "cpu",
        )
        source = GalileoG1LocomanipPickAndPlaceEnvironment()
        arena_env = source.get_env(arena_args)
        arena_env.embodiment.scene_config.robot.spawn.usd_path = local_asset(
            arena_env.embodiment.scene_config.robot.spawn.usd_path
        )
        name, cfg = ArenaEnvBuilder(arena_env, arena_args).build_registered()
        if args.record_dir:
            add_recording_camera(cfg)
        env = gym.make(name, cfg=cfg).unwrapped
        return source.name, env

    import isaaclab_tasks  # noqa: F401
    import isaaclab_eval_tasks.tasks  # noqa: F401
    from isaaclab_tasks.utils.parse_cfg import parse_env_cfg

    task = {
        "eval_pipe": "Isaac-ExhaustPipe-GR1T2-ClosedLoop-v0",
        "eval_nut": "Isaac-NutPour-GR1T2-ClosedLoop-v0",
    }[args.source]
    cfg = parse_env_cfg(task, device=args.device, num_envs=args.num_envs)
    for name in ("robot", "table", "blue_exhaust_pipe", "blue_sorting_bin",
                 "black_sorting_bin", "sorting_scale", "sorting_bowl",
                 "sorting_beaker", "factory_nut"):
        asset = getattr(cfg.scene, name, None)
        if asset is not None and hasattr(asset.spawn, "usd_path"):
            asset.spawn.usd_path = local_asset(asset.spawn.usd_path)
    if args.record_dir:
        add_recording_camera(cfg)
    return task, gym.make(task, cfg=cfg).unwrapped


def main():
    env = None
    recorder = None
    try:
        print(f"UPSTREAM_SCENE_LOADING source={args.source}", flush=True)
        task, env = create_environment()
        env.reset()
        if args.record_dir:
            recorder = IsaacSceneRecorder(env, args.record_dir, scenario=f"原生 {args.source}: {task}",
                                          port=args.dashboard_port)
            recorder.mark("SCENE_READY", "原生场景已加载；显示实际可读取的传感器")
            env.sim.render()
            recorder.tick(force=True)
        print(f"UPSTREAM_SCENE_READY source={args.source} task={task}", flush=True)
        moving_arms = args.motion == "arms" and args.source.startswith("eval_")
        if args.motion == "arms" and not moving_arms:
            raise ValueError("--motion arms is only available for EvalTasks")
        if moving_arms:
            robot = env.scene["robot"]
            action_names = list(env.cfg.actions.gr1_action.joint_names)
            joint_ids = [robot.joint_names.index(name) for name in action_names]
            baseline = robot.data.joint_pos[:, joint_ids].clone()
            initial_joints = baseline.clone()
            name_to_action = {name: index for index, name in enumerate(action_names)}
            print("UPSTREAM_MOTION_ACTIVE source=" + args.source + " mode=scripted_gr1t2_arms", flush=True)
        step_count = args.steps if args.steps is not None else (500 if args.record_dir else
                     (120 if args.headless else (None if moving_arms else 0)))
        indices = range(step_count) if step_count is not None else itertools.count()
        step_dt = float(env.cfg.sim.dt * env.cfg.decimation)
        for step_index in indices:
            if not app.is_running():
                break
            if moving_arms:
                action = baseline.clone()
                phase = 2.0 * math.pi * step_index * step_dt / 4.0
                for name, amplitude, offset in (
                    ("left_shoulder_pitch_joint", 0.28, 0.0),
                    ("right_shoulder_pitch_joint", -0.28, 0.0),
                    ("left_shoulder_roll_joint", 0.14, math.pi / 2.0),
                    ("right_shoulder_roll_joint", -0.14, math.pi / 2.0),
                    ("left_elbow_pitch_joint", 0.18, math.pi),
                    ("right_elbow_pitch_joint", -0.18, math.pi),
                ):
                    action[:, name_to_action[name]] += amplitude * math.sin(phase + offset)
            else:
                action = torch.zeros(env.action_space.shape, device=env.device)
            env.step(action)
            if recorder is not None:
                recorder.mark("MOTION" if moving_arms else "SCENE_READY")
                recorder.tick()
            if moving_arms and step_index % 80 == 79:
                delta = torch.max(torch.abs(robot.data.joint_pos[:, joint_ids] - initial_joints)).item()
                print(f"UPSTREAM_MOTION_SAMPLE step={step_index + 1} max_joint_delta={delta:.3f}rad", flush=True)
        robot = env.scene["robot"].data.root_pos_w[0].tolist()
        print(f"UPSTREAM_SCENE_PASS source={args.source} robot_xyz={robot}", flush=True)
        if args.steps is None and not args.headless and not moving_arms:
            env.sim.pause()
            print("UPSTREAM_VIEWER_READY close the Isaac Sim window to exit", flush=True)
            while app.is_running():
                app.update()
    except BaseException as exc:
        print(f"UPSTREAM_SCENE_FAILED {type(exc).__name__}: {exc}", file=sys.stderr, flush=True)
        raise
    finally:
        if recorder is not None:
            recorder.close()
        if env is not None:
            env.close()
        app.close()


if __name__ == "__main__":
    main()
