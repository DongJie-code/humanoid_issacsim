#!/usr/bin/env python3
"""Record a complete upstream trajectory or one full factory production cycle."""
import argparse
import builtins
import gc
import json
import os
from pathlib import Path
import runpy
import sys
import traceback

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integrations.upstream.native_catalog import REFERENCE_ROOT, native_info
from integrations.upstream.native_evidence import NativeEvidence, sha256


class DemoComplete(Exception):
    pass


def record_hmg(args, evidence):
    import numpy as np
    import mujoco
    from humanoidmimicgen import dataset_playback as upstream
    from humanoidmimicgen.wbc_runtime import get_env

    dataset = REFERENCE_ROOT / "hmg/datasets/06_drill_pnp/demo.hdf5"
    seeds, frames, script_config = upstream.load_playback_dataset(dataset, 1, action_source="state")
    config = upstream.PlaybackConfig.from_dict(script_config)
    env = get_env(
        config, onscreen=False, offscreen=True, translucent_robot=False, render_camera=["birdview"]
    )
    states = frames["data/demo_1/states"]
    success_steps = 0
    detail = None
    renderer = None
    sensors = None
    try:
        env.reset(seed=seeds[0])
        env.reset_to({"model_file": frames["data/demo_1/model_file"], "states": states[0]})
        base = env.base_env
        if args.sensor_dashboard:
            from integrations.upstream.sensor_dashboard import MujocoSensors
            sensors = MujocoSensors(base, args.record_dir, "hmg", port=args.dashboard_port,
                                    realtime=args.realtime, hold=args.dashboard_hold_seconds)
        detail = NativeEvidence(
            args.record_dir / "birdview", {**evidence.report, "camera": "original birdview"}
        )
        renderer = mujoco.Renderer(base.sim.model._model, width=640, height=480)
        camera = mujoco.MjvCamera()
        camera.lookat[:] = [0, 0.25, 0.85]
        camera.distance, camera.azimuth, camera.elevation = 3.6, 135, -12
        option = mujoco.MjvOption()
        option.geomgroup[0] = 0  # Robosuite's normal visual meshes, not collision debugging.
        for index, state in enumerate(states):
            env.reset_to({"states": state})
            now = float(base.sim.data.time) - float(states[0][0])
            success = upstream.get_task_success(env)
            success_steps += int(success)
            record = {
                "dataset_state_index": index,
                "task_success": bool(success),
                "robot_position": np.asarray(base.sim.data.qpos[:3]).tolist(),
            }
            if sensors is not None:
                sensors.sample(now)
            if evidence.due(now):
                frame = base.sim.render(width=640, height=480, camera_name="birdview")
                detail.capture(np.flipud(frame), now, record)
                renderer.update_scene(base.sim.data._data, camera=camera, scene_option=option)
                evidence.capture(renderer.render(), now, record)
        evidence.report.update(
            status="PASS",
            mode="original recorded MuJoCo state replay",
            dataset=str(dataset),
            dataset_sha256=sha256(dataset),
            source_states=len(states),
            replayed_states=len(states),
            trajectory_complete=True,
            simulation_time=now,
            source_task_success=bool(success_steps),
            final_task_success=bool(success),
            success_states=success_steps,
            camera="eye-level oblique view",
            camera_azimuth=135,
            camera_elevation=-12,
            camera_distance=3.6,
            robot_replaced=False,
            autonomous_task_execution=False,
            translucent_robot=False,
        )
        detail.report.update(evidence.report)
        detail.report["camera"] = "original birdview"
    finally:
        if sensors is not None:
            sensors.close()
        if renderer:
            renderer.close()
        env.close()
        if detail:
            detail.close()


def read_state(group, device):
    import h5py
    import torch

    return {
        name: (
            read_state(item, device)
            if isinstance(item, h5py.Group)
            else torch.tensor(item[()], device=device)
        )
        for name, item in group.items()
    }


def record_arena(args, evidence):
    import pinocchio
    from isaaclab.app import AppLauncher

    app = AppLauncher(
        headless=True,
        device="cpu",
        enable_cameras=True,
        kit_args="--/plugins/carb.tasking.plugin/threadCount=4",
    ).app
    env = None
    sensors = None
    try:
        import h5py
        import torch
        import carb
        from integrations.upstream.native_isaac_baseline import create_original_env

        settings = carb.settings.get_settings()
        settings.set_bool("/physics/updateToUsd", True)
        settings.set_bool("/physics/updateVelocitiesToUsd", True)
        dataset = (
            REFERENCE_ROOT
            / "arena_0_1/datasets/arena_g1_loco_manipulation_dataset_generated_small.hdf5"
        )
        task, env = create_original_env("arena", "cpu", replay=True, sensor_dashboard=args.sensor_dashboard)
        env.reset()
        robot, camera = env.scene["robot"], env.scene["native_observer"]
        original_eye, original_target = list(env.cfg.viewer.eye), list(env.cfg.viewer.lookat)
        eye, target = [-1.05, 1.75, 1.65], [0.0, -0.65, 0.35]
        camera.set_world_poses_from_view(
            torch.tensor([eye], dtype=torch.float32, device=env.device),
            torch.tensor([target], dtype=torch.float32, device=env.device),
        )
        with h5py.File(dataset) as source:
            demo = source["data/demo_0"]
            actions = torch.tensor(demo["actions"][()], dtype=torch.float32, device=env.device)
            env.reset_to(
                read_state(demo["initial_state"], env.device),
                torch.tensor([0], device=env.device),
                is_relative=True,
            )
            settings.set_bool("/physics/updateToUsd", True)
            settings.set_bool("/physics/updateVelocitiesToUsd", True)
            # Reset invalidates camera buffers. Warm the render graph without
            # advancing physics before taking the first replay frame.
            for _ in range(8):
                env.sim.render()
            camera.update(0.0, force_recompute=True)
            import cv2

            cv2.imwrite(
                str(args.record_dir / "camera_warmup.png"),
                cv2.cvtColor(
                    camera.data.output["rgb"][0, ..., :3].cpu().numpy(), cv2.COLOR_RGB2BGR
                ),
            )
            print(
                "ARENA_CAMERA_WARMUP",
                float(camera.data.output["rgb"].float().std().item()),
                flush=True,
            )
            start = float(env.sim.current_time)
            now = 0.0
            success_steps = 0
            from isaaclab.managers import SceneEntityCfg
            from isaaclab_arena.tasks.terminations import objects_in_proximity

            if args.sensor_dashboard:
                from integrations.upstream.sensor_dashboard import IsaacSensors
                sensors = IsaacSensors(env, args.record_dir, "arena", port=args.dashboard_port,
                                       realtime=args.realtime, hold=args.dashboard_hold_seconds)
            for index, action in enumerate(actions):
                env.step(action.unsqueeze(0))
                now = float(env.sim.current_time) - start
                success = bool(
                    objects_in_proximity(
                        env,
                        SceneEntityCfg("brown_box"),
                        SceneEntityCfg("blue_sorting_bin"),
                        max_y_separation=0.130,
                        max_x_separation=0.260,
                        max_z_separation=0.150,
                    )[0].item()
                )
                success_steps += int(success)
                if sensors is not None:
                    sensors.sample(now)
                if not torch.isfinite(robot.data.joint_pos).all().item():
                    raise RuntimeError("Nonfinite state during original Arena action replay")
                if evidence.due(now):
                    env.sim.render()
                    camera.update(0.0, force_recompute=True)
                    obj = env.scene["brown_box"] if "brown_box" in env.scene.keys() else None
                    state = {
                        "dataset_action_index": index,
                        "task_success": success,
                        "robot_position": robot.data.root_pos_w[0].cpu().tolist(),
                    }
                    if obj:
                        state["object_position"] = obj.data.root_pos_w[0].cpu().tolist()
                    evidence.capture(
                        camera.data.output["rgb"][0, ..., :3].cpu().numpy(), now, state
                    )
                if index % 200 == 199:
                    print(f"ARENA_ACTIONS {index + 1}/{len(actions)}", flush=True)
            evidence.report.update(
                status="PASS",
                mode="original dataset action replay in original environment",
                dataset=str(dataset),
                dataset_sha256=sha256(dataset),
                source_actions=len(actions),
                replayed_actions=len(actions),
                trajectory_complete=True,
                simulation_time=now,
                dataset_declares_success=bool(demo.attrs.get("success", False)),
                final_task_success=success,
                success_actions=success_steps,
                source_success_predicate="objects_in_proximity with original task thresholds",
                task=task,
                camera_eye=eye,
                camera_target=target,
                original_viewer_eye=original_eye,
                original_viewer_target=original_target,
                rendering_fabric=bool(env.cfg.sim.use_fabric),
                robot_replaced=False,
                autonomous_task_execution=False,
            )
    except BaseException:
        evidence.report["status"] = "FAIL"
        evidence.report.setdefault("errors", []).append(traceback.format_exc())
        traceback.print_exc()
    finally:
        if sensors is not None:
            sensors.close()
        robot = camera = None
        if env:
            env.close()
            env = None
            gc.collect()
        evidence.close()
        if evidence.report.get("status") != "PASS":
            import omni.kit.app

            omni.kit.app.get_app().post_quit(1)
        app.close(wait_for_replicator=False)


def record_factory(args, evidence):
    import numpy as np

    source = REFERENCE_ROOT / "factory/scripts/preview_single_robot_loading.py"
    original_import, original_print = builtins.__import__, builtins.print
    app_ref = None
    camera = overview_camera = None
    sensors = None
    overview = None
    source_frames = None
    source_kin = None
    expected_steps = None
    playback_started = False
    count = 0
    first_time = None
    closed = False
    namespace = runpy.run_path(str(source), run_name="factory_source_recording")
    original_solver = namespace["solve_keyframes"]
    layout = runpy.run_path(str(source.parent / "create_factory_scene.py"))
    current_home = np.asarray(layout["robot_workpoints"]()[0][2:5])
    trajectory_translation = np.array(
        [
            current_home[0] - namespace["HOME_BASE"][0],
            current_home[1] - namespace["HOME_BASE"][1],
            0.0,
        ]
    )
    evidence.report["trajectory_origin_translation"] = trajectory_translation.tolist()
    evidence.report["alignment_reason"] = (
        "Upstream factory layout grew to 29 m; single-robot trajectory retains old 25 m layout coordinates"
    )
    original_print("FACTORY_ORIGIN_ALIGNMENT", trajectory_translation.tolist(), flush=True)

    def solver(*solver_args, **kwargs):
        nonlocal source_frames, expected_steps, source_kin
        result = original_solver(*solver_args, **kwargs)
        source_kin = result[0]
        # Translation preserves every original joint solution and relative
        # Cartesian motion. The current cell and its tube paths stay intact.
        for frame in result[2]:
            frame.base = frame.base.copy()
            frame.base[:2] += trajectory_translation[:2]
        if source_frames is None:
            source_frames = result[2]
            expected_steps = 1 + sum(
                max(2, round(frame.duration * args.factory_fps)) for frame in source_frames[1:]
            )
            evidence.report["source_keyframes"] = [frame.name for frame in source_frames]
            evidence.report["expected_motion_steps"] = expected_steps
            original_print("FACTORY_EXPECTED_STEPS", expected_steps, flush=True)
        return result

    namespace["main"].__globals__["solve_keyframes"] = solver
    # --once plays one pair; solve only that pair instead of the 48-pair batch.
    original_schedule = namespace["main"].__globals__["CONTINUOUS_PICKUP_SCHEDULE"]
    namespace["main"].__globals__["CONTINUOUS_PICKUP_SCHEDULE"] = [
        original_schedule[0],
        next(x for x in original_schedule if x["bin_index"] == 2),
    ]
    evidence.report["selected_pair"] = original_schedule[0]["label"]

    def printing(*values, **kwargs):
        nonlocal playback_started
        original_print(*values, **kwargs)
        message = " ".join(str(value) for value in values)
        if message.startswith("Cycle 1/"):
            playback_started = True
        if message.startswith("Phase:"):
            evidence.report["last_phase"] = message.removeprefix("Phase: ")

    def finish():
        nonlocal closed
        if closed:
            return
        closed = True
        if evidence.report.get("status") == "RUNNING":
            evidence.report["status"] = "FAIL"
            evidence.report.setdefault("errors", []).append(traceback.format_exc())
        evidence.report.update(
            mode="original deterministic kinematic preview; one complete production cycle",
            expected_source_cycles=48,
            recorded_cycles=1 if evidence.report.get("trajectory_complete") else 0,
            source_script=str(source),
            scene_path=str(REFERENCE_ROOT / "factory/scenes/humanoid_loading_factory.usd"),
            robot_replaced=False,
            autonomous_task_execution=False,
            source_runtime_scope="Upstream debug script removes 11 inactive robot instances from its unsaved stage",
        )
        if sensors is not None:
            sensors.close()
        evidence.close()
        if overview:
            overview.report.update(evidence.report)
            overview.report["camera"] = "original full-scene /World/Camera"
            overview.close()

    def hook_app(module):
        original_init, original_close = module.SimulationApp.__init__, module.SimulationApp.close

        def init(self, config=None, *extra, **kwargs):
            nonlocal app_ref
            config = dict(config or {})
            config["extra_args"] = [
                *config.get("extra_args", []),
                "--/plugins/carb.tasking.plugin/threadCount=4",
            ]
            original_init(self, config, *extra, **kwargs)
            app_ref = self
            from isaacsim.core.utils.extensions import enable_extension

            enable_extension("isaacsim.sensors.camera")

        def close(self, *extra, **kwargs):
            finish()
            if evidence.report.get("status") != "PASS":
                import omni.kit.app

                omni.kit.app.get_app().post_quit(1)
            return original_close(self, *extra, **kwargs)

        module.SimulationApp.__init__ = init
        module.SimulationApp.close = close

    def hook_world(module):
        original_step = module.World.step

        def step(world, *extra, **kwargs):
            nonlocal camera, overview_camera, overview, count, first_time, sensors
            kwargs["render"] = True
            robot_before = world.scene.get_object("loading_robot")
            commanded = (
                robot_before.get_joint_positions().copy()
                if playback_started and robot_before is not None
                else None
            )
            if commanded is not None and not args.factory_diagnose:
                # Upstream sets the joint state each frame. Keep the drive's
                # target synchronized; otherwise PhysX pulls it toward old targets.
                from isaacsim.core.utils.types import ArticulationAction

                robot_before.apply_action(
                    ArticulationAction(
                        joint_positions=commanded, joint_velocities=np.zeros_like(commanded)
                    )
                )
            if args.sensor_dashboard:
                world.get_physics_context().set_enable_scene_query_support(True)
            result = original_step(world, *extra, **kwargs)
            if commanded is not None:
                actual = robot_before.get_joint_positions()
                error = float(np.max(np.abs(actual - commanded)))
                if args.factory_max_steps and count < 4:
                    original_print(
                        "FACTORY_JOINT_DIAGNOSTIC",
                        [
                            (name, float(want), float(got))
                            for name, want, got in zip(robot_before.dof_names, commanded, actual)
                        ],
                        flush=True,
                    )
                evidence.report["maximum_post_step_joint_error_rad"] = max(
                    error, evidence.report.get("maximum_post_step_joint_error_rad", 0.0)
                )
            if not playback_started:
                return result
            robot = world.scene.get_object("loading_robot")
            if camera is None:
                from isaacsim.sensors.camera import Camera

                camera = Camera(prim_path="/World/CompleteDemoCamera", resolution=(1280, 720))
                camera.initialize()
                camera.set_focal_length(1.8)
                camera.set_horizontal_aperture(3.0)
                overview_camera = Camera(prim_path="/World/Camera", resolution=(1280, 720))
                overview_camera.initialize()
                overview = NativeEvidence(args.record_dir / "overview", dict(evidence.report))
            from isaacsim.core.utils.viewports import set_camera_view

            pos, quat = robot.get_world_pose()
            set_camera_view(
                eye=np.array([-3.80, -9.30, 4.50]) + trajectory_translation,
                target=np.array([-6.35, -9.20, 1.10]) + trajectory_translation,
                camera_prim_path="/World/CompleteDemoCamera",
            )
            if count == 0:
                for _ in range(10):
                    world.render()
            # Render again after setting the current camera pose, so the frame
            # and joint state correspond to this exact motion step.
            world.render()
            if first_time is None:
                first_time = float(world.current_time)
            now = float(world.current_time) - first_time
            count += 1
            state = {
                "motion_step": count,
                "phase": evidence.report.get("last_phase", "initial"),
                "robot_position": np.asarray(pos).tolist(),
                "joint_positions": robot.get_joint_positions().tolist(),
            }
            if args.factory_max_steps and count == 1:
                from scipy.spatial.transform import Rotation

                yaw = Rotation.from_quat([quat[1], quat[2], quat[3], quat[0]]).as_euler("xyz")[2]
                base = np.array([pos[0], pos[1], yaw])
                joint_map = dict(zip(robot.dof_names, robot.get_joint_positions()))
                view = robot._articulation_view
                transforms = view._physics_view.get_link_transforms()[0]
                for link in ("base_link", "zarm_l7_finger_link", "zarm_r7_finger_link"):
                    predicted = source_kin.fk(link, base, joint_map)
                    actual = transforms[view.body_names.index(link)]
                    original_print(
                        "FACTORY_FK_AUDIT",
                        link,
                        "FK",
                        predicted[:3, 3].tolist(),
                        "PX",
                        actual.tolist(),
                        flush=True,
                    )
            if args.sensor_dashboard:
                if sensors is None:
                    from integrations.upstream.sensor_dashboard import IsaacSensors
                    sensors = IsaacSensors(world, args.record_dir, "factory", port=args.dashboard_port,
                                           realtime=args.realtime, hold=args.dashboard_hold_seconds)
                sensors.sample(now, phase=state["phase"])
            if evidence.due(now):
                frame = camera.get_rgba()
                if frame is not None and getattr(frame, "size", 0):
                    evidence.capture(frame, now, state)
                    overview.capture(overview_camera.get_rgba(), now, state)
            if count % 400 == 0:
                original_print(f"FACTORY_MOTION_STEPS {count}/{expected_steps}", flush=True)
            if count >= (args.factory_max_steps or expected_steps + round(2 * args.factory_fps)):
                if (
                    not args.factory_max_steps
                    and evidence.report.get("maximum_post_step_joint_error_rad", 0) > 1e-3
                ):
                    raise RuntimeError(
                        "Factory articulation deviated from the original kinematic trajectory"
                    )
                evidence.report.update(
                    status="PASS",
                    trajectory_complete=not bool(args.factory_max_steps),
                    motion_steps=count,
                    simulation_time=now,
                    camera="fixed aisle-side observer; expanded collision instances and synchronized joint drive targets",
                )
                raise DemoComplete()
            return result

        module.World.step = step

    def hook_articulation(module):
        original_init = module.SingleArticulation.__init__

        def init(robot, prim_path, *extra, **kwargs):
            import omni.usd
            from pxr import Usd, UsdPhysics

            stage = omni.usd.get_context().get_stage()
            root = stage.GetPrimAtPath(prim_path)
            # The upstream collision-disable loop skips instance proxies.
            # Expand only this unsaved active robot's instances so its intended
            # kinematic collision setting actually reaches all collider shapes.
            for prim in list(Usd.PrimRange(root)):
                if prim.IsInstance():
                    prim.SetInstanceable(False)
            count_disabled = 0
            for prim in Usd.PrimRange(root):
                if prim.HasAPI(UsdPhysics.CollisionAPI):
                    UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Set(False)
                    count_disabled += 1
            evidence.report["disabled_robot_collision_shapes"] = count_disabled
            original_print("FACTORY_COLLISION_COMPATIBILITY", count_disabled, flush=True)
            return original_init(robot, prim_path, *extra, **kwargs)

        module.SingleArticulation.__init__ = init

    hooked = set()

    def importing(name, globals=None, locals=None, fromlist=(), level=0):
        module = original_import(name, globals, locals, fromlist, level)
        if name == "isaacsim" and hasattr(module, "SimulationApp") and name not in hooked:
            hooked.add(name)
            hook_app(module)
        if name == "isaacsim.core.api" and hasattr(module, "World") and name not in hooked:
            hooked.add(name)
            hook_world(module)
        if (
            name == "isaacsim.core.prims"
            and hasattr(module, "SingleArticulation")
            and name not in hooked
        ):
            hooked.add(name)
            if not args.factory_diagnose:
                hook_articulation(module)
        return module

    builtins.__import__, builtins.print = importing, printing
    sys.path.insert(0, str(source.parent))
    previous_argv = sys.argv
    sys.argv = [str(source), "--headless", "--once", "--fps", str(args.factory_fps)]
    try:
        namespace["main"]()
    except DemoComplete:
        pass
    except BaseException:
        evidence.report["status"] = "FAIL"
        evidence.report.setdefault("errors", []).append(traceback.format_exc())
        traceback.print_exc()
    finally:
        sys.argv = previous_argv
        builtins.__import__, builtins.print = original_import, original_print
        finish()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", required=True, choices=("hmg", "arena", "factory"))
    parser.add_argument("--record-dir", type=Path, required=True)
    parser.add_argument("--factory-fps", type=float, default=30)
    parser.add_argument("--factory-max-steps", type=int)
    parser.add_argument("--factory-diagnose", action="store_true")
    parser.add_argument("--sensor-dashboard", action="store_true")
    parser.add_argument("--dashboard-port", type=int, default=8765)
    parser.add_argument("--realtime", action="store_true")
    parser.add_argument("--dashboard-hold-seconds", type=float, default=0)
    args = parser.parse_args()
    args.record_dir = args.record_dir.resolve()
    design = {"hmg": "D001", "arena": "D003", "factory": "D004"}[args.source]
    row = native_info(design)
    row.pop("validation", None)
    row.pop("evidence", None)
    report = {**row, "status": "RUNNING", "errors": [], "scope": "complete original demo recording"}
    evidence = NativeEvidence(args.record_dir, report)
    os.chdir(REFERENCE_ROOT / row["checkout"])
    try:
        globals()["record_" + args.source](args, evidence)
    except BaseException:
        report["status"] = "FAIL"
        report["errors"].append(traceback.format_exc())
        traceback.print_exc()
    finally:
        # Isaac App.close may end the process. Its handlers already finalize evidence.
        if args.source == "hmg" or not (args.record_dir / "validation.json").is_file():
            evidence.close()
        print("COMPLETE_RECORDING_RESULT " + json.dumps(report), flush=True)
    return int(report["status"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())
