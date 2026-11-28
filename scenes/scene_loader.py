#!/usr/bin/env python3
"""Load imported scenery and the existing G1, without policies or upstream packages."""
from __future__ import annotations

import argparse
import json
import gc
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
os.environ["PROJECT_ROOT"] = str(ROOT)
from scenes.scene_registry import get_design, project_path


def main():
    print("SCENE_LAUNCH starting Isaac Sim", flush=True)
    from isaaclab.app import AppLauncher
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--design-id", required=True, choices=[f"D{i:03}" for i in range(1, 6)])
    parser.add_argument("--steps", type=int, help="Exit after N physics steps; GUI otherwise stays open.")
    parser.add_argument("--screenshot", type=Path, help="Save the scene camera RGB after stepping.")
    parser.add_argument("--validation-report", type=Path, help="Write actual runtime checks as JSON.")
    parser.add_argument("--sensor-dashboard", action="store_true", help="Show three RGB cameras, lidar and robot telemetry in a browser.")
    parser.add_argument("--dashboard-port", type=int, default=8765)
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    # Bound Kit worker pools on this standalone preview path. This does not
    # change the original task launcher or any controller settings.
    if "/plugins/carb.tasking.plugin/threadCount" not in args.kit_args:
        args.kit_args += " --/plugins/carb.tasking.plugin/threadCount=4"
    if args.steps is not None and args.steps < 1:
        parser.error("--steps must be positive")
    if args.headless and args.steps is None:
        args.steps = 300
    args.enable_cameras = True
    row = get_design(args.design_id)
    for name in [row["scene"], *row["imported_assets"]]:
        if not project_path(name).is_file():
            parser.error(f"Scene asset missing: {name}")
    app = AppLauncher(args).app
    print("SCENE_LAUNCH app ready", flush=True)
    report = {"design_id": args.design_id, "checks": {}, "steps": 0, "errors": []}
    sim = scene = robot = camera = dashboard = None
    try:
        import numpy as np
        import torch
        from pxr import Usd, UsdGeom, UsdShade, Sdf
        import isaaclab.sim as sim_utils
        from isaaclab.assets import AssetBaseCfg
        from isaaclab.scene import InteractiveScene, InteractiveSceneCfg
        from isaaclab.sensors import CameraCfg
        from robots.unitree import G129_CFG_WITH_DEX3_WHOLEBODY

        print("SCENE_LAUNCH creating simulation context", flush=True)
        sim = sim_utils.SimulationContext(sim_utils.SimulationCfg(dt=0.005, device=args.device,
                                                                               enable_scene_query_support=args.sensor_dashboard))
        cfg = InteractiveSceneCfg(num_envs=1, env_spacing=10.0)
        cfg.scenery = AssetBaseCfg(prim_path="/World/ImportedScene",
                                  spawn=sim_utils.UsdFileCfg(usd_path=str(project_path(row["scene"]))))
        cfg.robot = G129_CFG_WITH_DEX3_WHOLEBODY.copy()
        cfg.robot.prim_path = "{ENV_REGEX_NS}/Robot"
        # A fixed root is deliberate for this scene inspection phase. It holds
        # the G1 upright without adding a balancing policy or changing its source config.
        cfg.robot.spawn.articulation_props.fix_root_link = True
        cfg.robot.init_state.pos = tuple(row["robot_pose"]["position"])
        cfg.robot.init_state.rot = tuple(row["robot_pose"]["rotation"])
        cfg.robot.init_state.joint_pos = {}
        cfg.robot.init_state.joint_pos.update({
            ".*_hip_pitch_joint": -0.05, ".*_knee_joint": 0.10,
            ".*_ankle_pitch_joint": -0.05,
            ".*_elbow_joint": 0.60,
            "left_shoulder_roll_joint": 0.15, "right_shoulder_roll_joint": -0.15,
        })
        cfg.scene_camera = CameraCfg(
            prim_path="/World/SceneCamera", width=1280, height=720,
            update_period=0.0, data_types=["rgb"],
            spawn=sim_utils.PinholeCameraCfg(focal_length=24.0, horizontal_aperture=30.0,
                                            clipping_range=(0.05, 100.0)),
        )
        if args.sensor_dashboard:
            from tasks.common_config.camera_configs import CameraPresets
            cfg.front_camera = CameraPresets.g1_front_camera()
            cfg.left_wrist_camera = CameraPresets.left_dex3_wrist_camera()
            cfg.right_wrist_camera = CameraPresets.right_dex3_wrist_camera()
            for sensor in (cfg.front_camera, cfg.left_wrist_camera, cfg.right_wrist_camera):
                sensor.update_period = 0.1
        print("SCENE_LAUNCH spawning scenery and G1", flush=True)
        scene = InteractiveScene(cfg)
        print("SCENE_LAUNCH resetting simulation", flush=True)
        sim.reset()
        robot = scene["robot"]
        robot.write_joint_state_to_sim(robot.data.default_joint_pos, robot.data.default_joint_vel)
        robot.set_joint_position_target(robot.data.default_joint_pos)
        camera = scene["scene_camera"]
        eye, target = row["camera"]["eye"], row["camera"]["target"]
        sim.set_camera_view(eye=eye, target=target)
        camera.set_world_poses_from_view(torch.tensor([eye], device=sim.device),
                                        torch.tensor([target], device=sim.device))
        scene.write_data_to_sim()
        sim.forward()
        scene.update(sim.get_physics_dt())
        checks = report["checks"]
        checks["scene_loading"] = "PASS"
        checks["g1_spawn"] = "PASS" if robot.num_joints >= 29 else "FAIL"
        checks["asset_path"] = "PASS"
        report["robot_usd"] = str(cfg.robot.spawn.usd_path)
        report["robot_joint_names"] = list(robot.joint_names)
        report["root_fixed_for_scene_preview"] = bool(robot.is_fixed_base)
        report["scene_units"] = {"meters_per_unit": 1.0, "up_axis": "Z"}
        print(f'SCENE_READY {args.design_id} G1_joints={robot.num_joints} fixed_root={robot.is_fixed_base}', flush=True)
        initial_root = robot.data.root_pos_w[0].clone()
        if args.sensor_dashboard:
            from types import SimpleNamespace
            from visualization.isaac_scene_recorder import IsaacSceneRecorder
            dashboard = IsaacSceneRecorder(SimpleNamespace(scene=scene, sim=sim, device=sim.device),
                                           None, scenario=row["name"], port=args.dashboard_port)
        step = 0
        while app.is_running() and (args.steps is None or step < args.steps):
            robot.set_joint_position_target(robot.data.default_joint_pos)
            scene.write_data_to_sim()
            sim.step()
            scene.update(sim.get_physics_dt())
            step += 1
            if dashboard is not None:
                dashboard.tick()
        report["steps"] = step
        checks["simulation_step"] = "PASS" if step > 0 and torch.isfinite(robot.data.joint_pos).all().item() else "FAIL"
        report["robot_position"] = robot.data.root_pos_w[0].detach().cpu().tolist()
        report["root_displacement"] = torch.linalg.vector_norm(robot.data.root_pos_w[0] - initial_root).item()
        report["joint_max_deviation"] = torch.max(torch.abs(robot.data.joint_pos - robot.data.default_joint_pos)).item()
        report["simulation_time"] = sim.current_time
        frame = camera.data.output["rgb"][0, ..., :3].detach().cpu().numpy()
        checks["camera"] = "PASS" if frame.shape == (720, 1280, 3) and frame.std() > 2 else "FAIL"
        if args.screenshot:
            from PIL import Image
            args.screenshot.parent.mkdir(parents=True, exist_ok=True)
            Image.fromarray(frame.astype(np.uint8)).save(args.screenshot)
            report["screenshot"] = str(args.screenshot.resolve())
        # Imported scenery has portable materials with local texture paths.
        stage = sim.stage
        scene_root = stage.GetPrimAtPath("/World/ImportedScene")
        textures, missing, meshes, colliders, lights = [], [], 0, 0, 0
        from pxr import UsdPhysics, UsdLux, Ar
        for prim in Usd.PrimRange(scene_root):
            meshes += int(prim.IsA(UsdGeom.Mesh))
            colliders += int(prim.HasAPI(UsdPhysics.CollisionAPI))
            lights += int(prim.HasAPI(UsdLux.LightAPI))
            for attr in prim.GetAttributes():
                if attr.GetTypeName() != Sdf.ValueTypeNames.Asset:
                    continue
                value = attr.Get()
                if not value or not value.path:
                    continue
                textures.append(value.path)
                if not value.resolvedPath and not Ar.GetResolver().Resolve(value.path):
                    missing.append(value.path)
        report.update(meshes=meshes, collision_prims=colliders, light_prims=lights,
                      texture_assets=len(set(textures)), missing_assets=sorted(set(missing)))
        checks["texture"] = "FAIL" if missing else "PASS"
        checks["lighting"] = "PASS" if lights > 0 else "FAIL"
        checks["collision"] = "PASS" if colliders > 0 else "FAIL"
        # Geometry/pose measurements are recorded for visual acceptance; these
        # are not silently promoted to PASS without screenshot inspection.
        report["visual_checks"] = {"scale": "NOT RUN", "object_pose": "NOT RUN", "ground": "NOT RUN"}
        print("SCENE_VALIDATION " + json.dumps(report, ensure_ascii=False), flush=True)
        if any(x == "FAIL" for x in checks.values()):
            raise RuntimeError("Scene validation failed; inspect the JSON report")
    except Exception as exc:
        report["errors"].append(str(exc))
        report["checks"]["execution"] = "FAIL"
        # Kit shutdown may terminate Python before a pending exception reaches
        # the shell. Preserve both its traceback and a failing process code.
        import traceback
        import omni.kit.app
        traceback.print_exc()
        omni.kit.app.get_app().post_quit(1)
        raise
    finally:
        if dashboard is not None:
            dashboard.close()
        if args.validation_report:
            args.validation_report.parent.mkdir(parents=True, exist_ok=True)
            args.validation_report.write_text(json.dumps(report, indent=2, ensure_ascii=False) + "\n")
        # Match Isaac Lab environment teardown: release sensor subscriptions,
        # detach the in-memory PhysX stage, then clear SimulationContext.
        print("SCENE_LAUNCH releasing simulation resources", flush=True)
        camera = robot = scene = None
        gc.collect()
        if sim is not None:
            if sim.cfg.create_stage_in_memory:
                import omni.physx
                omni.physx.get_physx_simulation_interface().detach_stage()
                sim.stop()
                sim.clear()
            sim.clear_all_callbacks()
            sim.clear_instance()
            sim = None
        print("SCENE_LAUNCH closing application", flush=True)
        app.close(wait_for_replicator=False)


if __name__ == "__main__":
    main()
