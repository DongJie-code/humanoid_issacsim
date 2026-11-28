"""Spawn the original source configs or full factory USD without G1 substitution."""
import argparse
import gc
import math
from pathlib import Path
from urllib.parse import unquote, urlsplit

from integrations.upstream.native_catalog import REFERENCE_ROOT


def local_asset(url):
    path = unquote(urlsplit(str(url)).path)
    markers = ("/Assets/Isaac/5.1/Isaac/", "/Assets/Isaac/5.0/Isaac/")
    suffix = next((path.split(marker, 1)[1] for marker in markers if marker in path), None)
    if suffix is None and "/IsaacLab/" in path:
        suffix = "IsaacLab/" + path.split("/IsaacLab/", 1)[1]
    if suffix is None:
        return url
    local = REFERENCE_ROOT / "nucleus" / suffix
    if not local.is_file():
        raise FileNotFoundError(f"Original USD missing from local mirror: {local}")
    print("NATIVE_ORIGINAL_ASSET", local, flush=True)
    return str(local)


def create_original_env(source, device, replay=False, configure=None, sensor_dashboard=False):
    import gymnasium as gym
    import isaaclab.sim as sim_utils
    from isaaclab.sensors import CameraCfg
    observer = CameraCfg(prim_path="/World/NativeObserver", width=1280, height=720,
                         update_period=0.0, data_types=["rgb"],
                         spawn=sim_utils.PinholeCameraCfg(focal_length=24, horizontal_aperture=30,
                                                         clipping_range=(.05, 100)))
    if source == "arena":
        from isaaclab_arena.environments.arena_env_builder import ArenaEnvBuilder
        from isaaclab_arena.examples.example_environments.galileo_g1_locomanip_pick_and_place_environment import GalileoG1LocomanipPickAndPlaceEnvironment
        from isaaclab_arena.assets.background_library import GalileoLocomanipBackground
        from isaaclab_arena.assets.object_library import BlueSortingBin, BrownBox
        for cls in (GalileoLocomanipBackground, BlueSortingBin, BrownBox):
            cls.usd_path = local_asset(cls.usd_path)
        original_args = argparse.Namespace(object="brown_box", embodiment="g1_wbc_pink", teleop_device=None,
                                           enable_cameras=True, mimic=False, device=device, num_envs=1,
                                           disable_fabric=device == "cpu")
        source_env = GalileoG1LocomanipPickAndPlaceEnvironment().get_env(original_args)
        source_env.embodiment.scene_config.robot.spawn.usd_path = local_asset(source_env.embodiment.scene_config.robot.spawn.usd_path)
        task, cfg = ArenaEnvBuilder(source_env, original_args).build_registered()
    else:
        import isaaclab_tasks
        import isaaclab_eval_tasks.tasks
        from isaaclab_tasks.utils.parse_cfg import parse_env_cfg
        task = {"eval_pipe": "Isaac-ExhaustPipe-GR1T2-ClosedLoop-v0",
                "eval_nut": "Isaac-NutPour-GR1T2-ClosedLoop-v0"}[source]
        cfg = parse_env_cfg(task, device=device, num_envs=1)
        for name, asset in vars(cfg.scene).items():
            if hasattr(asset, "spawn") and hasattr(asset.spawn, "usd_path"):
                asset.spawn.usd_path = local_asset(asset.spawn.usd_path)
    cfg.seed = 42
    if sensor_dashboard:
        cfg.sim.enable_scene_query_support = True
    if replay:
        cfg.recorders = {}
        cfg.terminations = {}
    cfg.scene.native_observer = observer
    if configure is not None:
        configure(cfg)
    return task, gym.make(task, cfg=cfg).unwrapped


def hold_original_action(env, source):
    import torch
    robot = env.scene["robot"]
    action = torch.zeros(env.action_space.shape, device=env.device)
    if source.startswith("eval_"):
        names = list(env.cfg.actions.gr1_action.joint_names)
        ids = [robot.joint_names.index(name) for name in names]
        action[:] = robot.data.joint_pos[:, ids]
    else:
        from isaaclab.utils.math import subtract_frame_transforms
        from isaaclab_arena_g1.g1_whole_body_controller.wbc_policy.policy import action_constants as c
        for link, start, end, qstart, qend in [
            (c.LEFT_WRIST_LINK_NAME, c.LEFT_WRIST_POS_START_IDX, c.LEFT_WRIST_POS_END_IDX, c.LEFT_WRIST_QUAT_START_IDX, c.LEFT_WRIST_QUAT_END_IDX),
            (c.RIGHT_WRIST_LINK_NAME, c.RIGHT_WRIST_POS_START_IDX, c.RIGHT_WRIST_POS_END_IDX, c.RIGHT_WRIST_QUAT_START_IDX, c.RIGHT_WRIST_QUAT_END_IDX)]:
            body = robot.body_names.index(link)
            pos, quat = subtract_frame_transforms(robot.data.root_pos_w, robot.data.root_quat_w,
                                                 robot.data.body_pos_w[:, body], robot.data.body_quat_w[:, body])
            action[:, start:end], action[:, qstart:qend] = pos, quat
        action[:, c.BASE_HEIGHT_CMD_START_IDX:c.BASE_HEIGHT_CMD_END_IDX] = .75  # Upstream WBC's default goal.
    return action


def run(args, row, checkout, evidence, app):
    if row["source"] == "factory":
        return run_factory(args, checkout, evidence, app)
    import torch
    env = None
    try:
        task, env = create_original_env(row["source"], args.device)
        env.reset()
        robot = env.scene["robot"]
        camera = env.scene["native_observer"]
        eye, target = list(env.cfg.viewer.eye), list(env.cfg.viewer.lookat)
        # Capture the upstream viewer's own eye/target as an additional observer.
        camera.set_world_poses_from_view(torch.tensor([eye], device=env.device, dtype=torch.float32),
                                        torch.tensor([target], device=env.device, dtype=torch.float32))
        action = hold_original_action(env, row["source"])
        dt = float(env.cfg.sim.dt * env.cfg.decimation)
        steps = args.steps if args.steps is not None else (math.ceil(args.duration / dt) if args.duration else None)
        start_time = float(env.sim.current_time)
        count = 0
        while app.is_running() and (steps is None or count < steps):
            env.step(action)
            count += 1
            now = float(env.sim.current_time) - start_time
            if not torch.isfinite(robot.data.joint_pos).all().item():
                raise RuntimeError("Nonfinite original Isaac Lab joint state")
            if evidence.due(now):
                env.sim.render()
                evidence.capture(camera.data.output["rgb"][0, ..., :3].detach().cpu().numpy(), now,
                                 {"robot_position": robot.data.root_pos_w[0].detach().cpu().tolist(),
                                  "joint_names": list(robot.joint_names),
                                  "joint_positions": robot.data.joint_pos[0].detach().cpu().tolist()})
        evidence.report.update(task=task, source_cfg=type(env.cfg).__module__ + "." + type(env.cfg).__name__,
                               robot_usd=str(env.cfg.scene.robot.spawn.usd_path), robot_joint_names=list(robot.joint_names),
                               steps=count, physics_steps=count * env.cfg.decimation,
                               simulation_time=now, timestep=float(env.cfg.sim.dt), camera_eye=eye, camera_target=target,
                               robot_replaced=False, original_geometry=True,
                               root_fixed=bool(robot.is_fixed_base), control_mode="hold original reset targets via original action manager")
    finally:
        if env is not None:
            camera = robot = None
            env.close()
            env = None
            gc.collect()


def run_factory(args, checkout, evidence, app):
    import numpy as np
    import omni.usd
    from pxr import UsdGeom
    from isaacsim.core.api import World
    from isaacsim.core.utils.stage import open_stage, is_stage_loading
    from isaacsim.core.utils.extensions import enable_extension
    enable_extension("isaacsim.sensors.camera")
    from isaacsim.sensors.camera import Camera
    scene = checkout / "scenes/humanoid_loading_factory.usd"
    if not open_stage(str(scene)):
        raise RuntimeError(f"Cannot open original factory USD: {scene}")
    while is_stage_loading():
        app.update()
    stage = omni.usd.get_context().get_stage()
    if not stage.GetDefaultPrim():
        raise RuntimeError("Original factory USD has no default prim")
    counts = {"robots": 0, "machines": 0, "racks": 0, "bins": 0, "raw_tubes": 0}
    for prim in stage.Traverse():
        name, path = prim.GetName(), str(prim.GetPath())
        if str(prim.GetParent().GetPath()) == "/World/Factory/Robots" and name.startswith("Robot_"):
            counts["robots"] += 1
        counts["machines"] += int(prim.HasAttribute("factory:machineNumber"))
        if path.startswith("/World/Factory/MaterialRacks/"):
            counts["racks"] += int(name.startswith(("RawMaterialRack_", "FinishedRack_")))
            counts["bins"] += int(name.startswith("Bin_"))
            counts["raw_tubes"] += int(name.startswith("Tube_R"))
    if counts != {"robots": 12, "machines": 24, "racks": 24, "bins": 48, "raw_tubes": 1152}:
        raise RuntimeError(f"Original full factory counts mismatch: {counts}")
    # Keep the factory's authored camera and all original robot/asset prims.
    original_camera = stage.GetPrimAtPath("/World/Camera")
    if not original_camera or not original_camera.IsA(UsdGeom.Camera):
        raise RuntimeError("Original factory camera missing")
    if not args.headless:
        from omni.kit.viewport.utility import get_active_viewport
        viewport = get_active_viewport()
        if viewport is not None:
            viewport.set_active_camera("/World/Camera")
    world = World(physics_dt=1 / 60, rendering_dt=1 / 60, stage_units_in_meters=UsdGeom.GetStageMetersPerUnit(stage), device=args.device)
    camera = Camera(prim_path="/World/Camera", resolution=(1280, 720))
    world.reset()
    camera.initialize()
    for _ in range(5):
        world.render()
    dt = 1 / 60
    steps = args.steps if args.steps is not None else (math.ceil(args.duration / dt) if args.duration else None)
    count = 0
    try:
        while app.is_running() and (steps is None or count < steps):
            world.step(render=True)
            count += 1
            now = count * dt
            if evidence.due(now):
                frame = camera.get_rgba()
                if frame is not None and getattr(frame, "size", 0):
                    evidence.capture(frame, now, {"factory_counts": counts})
        evidence.report.update(factory_counts=counts, scene_path=str(scene), steps=count, physics_steps=count,
                               simulation_time=count * dt, camera="/World/Camera", original_geometry=True,
                               robot_replaced=False, root_fixed="as authored upstream",
                               control_mode="original full factory static scene; keyframe demo not executed")
    finally:
        camera = None
        world.stop()
        world.clear_all_callbacks()
        world.clear_instance()
        world = None
        gc.collect()
