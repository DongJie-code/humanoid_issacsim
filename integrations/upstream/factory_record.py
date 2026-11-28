#!/usr/bin/env python3
"""Capture the original factory keyframe preview and its live articulation state."""

import argparse
import builtins
from pathlib import Path
import runpy
import sys

import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT_ROOT))

parser = argparse.ArgumentParser(add_help=False)
parser.add_argument("--record-dir", type=Path, required=True)
parser.add_argument("--dashboard-port", type=int, default=8765)
parser.add_argument("--record-seconds", type=float, default=40.0)
parser.add_argument("--full-factory", action="store_true",
                    help="Solve and record the source's complete multi-bin schedule.")
record_args, upstream_args = parser.parse_known_args()
from visualization.frame_scene_recorder import FrameSceneRecorder
from visualization.recording import check_dependencies
check_dependencies()

original_import = builtins.__import__
recorder = None
camera = None
first_time = None
capture_attempts = 0


def install_app_hook(module):
    if getattr(module.SimulationApp, "_unitree_record_hook", False):
        return
    original_close = module.SimulationApp.close

    def close(app, *args, **kwargs):
        if recorder is not None:
            recorder.close("STOPPED")
        return original_close(app, *args, **kwargs)

    module.SimulationApp.close = close
    module.SimulationApp._unitree_record_hook = True


def install_world_hook(module):
    if getattr(module.World, "_unitree_record_hook", False):
        return
    original_step = module.World.step
    print("FACTORY_RECORD_HOOK_INSTALLED", flush=True)

    def step(world, *args, **kwargs):
        global recorder, camera, first_time, capture_attempts
        if "render" in kwargs:
            kwargs["render"] = True
        result = original_step(world, *args, **kwargs)
        robot = world.scene.get_object("loading_robot")
        if robot is None or not robot.handles_initialized:
            return result
        if camera is None:
            print("FACTORY_RECORD_CAMERA_INITIALIZING", flush=True)
            try:
                from isaacsim.core.utils.viewports import set_camera_view
                from isaacsim.sensors.camera import Camera
                from pxr import UsdGeom
                import omni.usd
                UsdGeom.Camera.Define(omni.usd.get_context().get_stage(),
                                      "/World/FactoryRecordingCamera")
                camera = Camera(prim_path="/World/FactoryRecordingCamera", resolution=(1280, 720))
                camera.initialize()
            except BaseException:
                import traceback
                traceback.print_exc()
                raise
        # Track the active S62 from above the center aisle. A stationary view
        # into this cell is hidden by the neighboring two-metre-high machines.
        from isaacsim.core.utils.viewports import set_camera_view
        camera_target, _ = robot.get_world_pose()
        camera_target = np.asarray(camera_target, dtype=float)
        set_camera_view(eye=camera_target + np.array([1.0, -2.5, 7.5]),
                        target=camera_target + np.array([0.0, 0.0, 1.35]),
                        camera_prim_path="/World/FactoryRecordingCamera")
        now = float(world.current_time)
        if first_time is None:
            first_time = now
        if recorder is not None and now - recorder.last_time < 0.1 - 1e-5:
            return result
        frame = camera.get_rgb()
        if frame is None or getattr(frame, "size", 0) == 0:
            capture_attempts += 1
            if capture_attempts > 30:
                raise RuntimeError("Factory recording camera did not return RGB frames")
            return result
        if recorder is None:
            recorder = FrameSceneRecorder(record_args.record_dir,
                                          scenario="原生 Factory: Biped S62 上料预览",
                                          port=record_args.dashboard_port)
        position, quaternion = robot.get_world_pose()
        joint_pos = robot.get_joint_positions()
        joint_vel = robot.get_joint_velocities()
        recorder.capture(frame, time=now - first_time, position=position,
                         quaternion=quaternion, joint_names=robot.dof_names,
                         q=joint_pos, dq=joint_vel, phase="MOTION",
                         message="上游确定性关键帧预览；未提供激光雷达数据")
        if now - first_time >= record_args.record_seconds:
            raise KeyboardInterrupt("requested factory recording duration reached")
        return result

    module.World.step = step
    module.World._unitree_record_hook = True


def importing(name, globals=None, locals=None, fromlist=(), level=0):
    module = original_import(name, globals, locals, fromlist, level)
    if name == "isaacsim" and hasattr(module, "SimulationApp"):
        install_app_hook(module)
    if name == "isaacsim.core.api" and hasattr(module, "World"):
        install_world_hook(module)
    return module


def main():
    source = Path.cwd() / "scripts/preview_single_robot_loading.py"
    if not source.is_file():
        raise FileNotFoundError(source)
    sys.path.insert(0, str(source.parent))
    previous_argv = sys.argv
    builtins.__import__ = importing
    try:
        sys.argv = [str(source), *upstream_args]
        try:
            namespace = runpy.run_path(str(source), run_name="_factory_record_source")
            if not record_args.full_factory:
                original_schedule = namespace["main"].__globals__["CONTINUOUS_PICKUP_SCHEDULE"]
                second_bin = next(spec for spec in original_schedule if spec["bin_index"] == 2)
                namespace["main"].__globals__["CONTINUOUS_PICKUP_SCHEDULE"] = [original_schedule[0], second_bin]
            namespace["main"]()
        except KeyboardInterrupt:
            print("FACTORY_RECORDING_DURATION_REACHED", flush=True)
    finally:
        sys.argv = previous_argv
        sys.path.remove(str(source.parent))
        builtins.__import__ = original_import
        if recorder is not None:
            recorder.close("STOPPED")


if __name__ == "__main__":
    main()
