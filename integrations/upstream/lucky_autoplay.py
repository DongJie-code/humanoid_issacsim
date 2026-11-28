#!/usr/bin/env python3
"""Start Lucky's original G1 controller with a short repeating walk/turn command."""

from __future__ import annotations

from pathlib import Path
import sys
import argparse

record_parser = argparse.ArgumentParser(add_help=False)
record_parser.add_argument("--record-dir", type=Path)
record_parser.add_argument("--dashboard-port", type=int, default=8765)
record_parser.add_argument("--record-seconds", type=float, default=40.0)
record_parser.add_argument("--manual", action="store_true")
record_args, lucky_args = record_parser.parse_known_args()
if record_args.record_dir:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from visualization.frame_scene_recorder import FrameSceneRecorder
    from visualization.recording import check_dependencies
    check_dependencies()
sys.argv = [sys.argv[0], *lucky_args]


sys.path.insert(0, str(Path.cwd()))
import run as lucky  # noqa: E402


original_step = lucky.G1Controller.step
original_key_callback = lucky.G1Controller.key_callback
recorder = None
renderer = None


def autoplay_step(self):
    global recorder, renderer
    if not record_args.manual and not getattr(self, "_autoplay_user_override", False):
        phase = float(self.data.time) % 10.0
        self.lin_vel_x = 0.30 if phase < 4.0 else (-0.30 if 4.0 <= phase < 8.0 else 0.0)
        self.lin_vel_y = 0.0
        self.ang_vel_z = 0.18 if 8.0 <= phase < 9.0 else (-0.18 if phase >= 9.0 else 0.0)
        second = int(self.data.time)
        if second % 2 == 0 and second != getattr(self, "_autoplay_last_report", -1):
            self._autoplay_last_report = second
            print(f"LUCKY_AUTOPLAY t={self.data.time:.1f}s root_x={self.data.qpos[0]:.3f} "
                  f"walk={self.lin_vel_x:.2f} turn={self.ang_vel_z:.2f}", flush=True)
    result = original_step(self)
    if record_args.record_dir:
        if recorder is None:
            recorder = FrameSceneRecorder(record_args.record_dir, scenario="原生 Lucky: G1 行走与操作",
                                          port=record_args.dashboard_port)
            renderer = lucky.mujoco.Renderer(self.model, width=640, height=480)
        if float(self.data.time) - recorder.last_time >= 0.1 - 1e-5:
            renderer.update_scene(self.data, camera="side_view")
            frame = renderer.render().copy()
            count = len(self.joint_names)
            body = lucky.mujoco.mj_name2id(self.model, lucky.mujoco.mjtObj.mjOBJ_BODY, "red_block")
            grip_ids = [i for i, name in enumerate(self.joint_names) if "hand" in name.lower()][:2]
            recorder.capture(frame, time=float(self.data.time), position=self.data.qpos[:3],
                             quaternion=self.data.qpos[3:7], joint_names=self.joint_names,
                             q=self.data.qpos[7:7 + count], dq=self.data.qvel[6:6 + count],
                             object_position=self.data.xpos[body],
                             gripper=self.data.qpos[7 + lucky.np.asarray(grip_ids)] if grip_ids else [],
                             gyro=self.data.qvel[3:6], phase="MOTION",
                             message="上游 MuJoCo 状态；此场景没有三维激光雷达")
        if float(self.data.time) >= record_args.record_seconds:
            raise KeyboardInterrupt("requested recording duration reached")
    return result


def user_key_callback(self, key):
    if not getattr(self, "_autoplay_user_override", False):
        print("LUCKY_AUTOPLAY stopped; keyboard control active", flush=True)
    self._autoplay_user_override = True
    return original_key_callback(self, key)


lucky.G1Controller.step = autoplay_step
lucky.G1Controller.key_callback = user_key_callback


if __name__ == "__main__":
    print("LUCKY_AUTOPLAY active; press any Lucky control key to take over", flush=True)
    try:
        lucky.main()
    except KeyboardInterrupt:
        print("LUCKY_AUTOPLAY recording stopped", flush=True)
    finally:
        if recorder is not None:
            recorder.close("STOPPED")
        if renderer is not None:
            renderer.close()
