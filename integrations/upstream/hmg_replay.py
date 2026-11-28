#!/usr/bin/env python3
"""Render the original HMG demonstration from a third-person native camera."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import time


parser = argparse.ArgumentParser(description=__doc__, add_help=False)
parser.add_argument("--camera", choices=("sideview", "frontview", "birdview", "agentview"),
                    default="birdview")
parser.add_argument("--viewer", action="store_true", help="Show the original MuJoCo viewer during playback.")
parser.add_argument("--record-dir", type=Path, help="Save paired MP4 videos and live state telemetry.")
parser.add_argument("--dashboard-port", type=int, default=8765)
camera_args, original_args = parser.parse_known_args()
if camera_args.record_dir:
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
    from visualization.frame_scene_recorder import FrameSceneRecorder
    from visualization.recording import check_dependencies
    check_dependencies()

from humanoidmimicgen import dataset_playback  # noqa: E402


original_write_video_frame = dataset_playback.write_video_frame
original_playback_dataset = dataset_playback.playback_dataset
original_get_task_success = dataset_playback.get_task_success
last_viewer_frame = 0.0
frame_count = 0
recorder = None


def write_video_frame(env, video_writer):
    global frame_count, recorder
    base_env = env.base_env if hasattr(env, "base_env") else env
    base_env.render_camera = [camera_args.camera]
    result = original_write_video_frame(env, video_writer)
    if camera_args.record_dir:
        if recorder is None:
            recorder = FrameSceneRecorder(camera_args.record_dir, scenario="原生 HMG: 电钻抓放回放",
                                          port=camera_args.dashboard_port)
        from humanoidmimicgen.wbc_constants import RS_VIEW_CAMERA_HEIGHT, RS_VIEW_CAMERA_WIDTH
        import numpy as np
        image = base_env.sim.render(width=RS_VIEW_CAMERA_WIDTH, height=RS_VIEW_CAMERA_HEIGHT,
                                    camera_name=camera_args.camera)
        qpos = np.asarray(base_env.sim.data.qpos).reshape(-1)
        qvel = np.asarray(base_env.sim.data.qvel).reshape(-1)
        joint_count = min(max(0, len(qpos) - 7), max(0, len(qvel) - 6))
        recorder.capture(np.flipud(image), time=frame_count / 20.0,
                         position=qpos[:3], quaternion=qpos[3:7],
                         joint_names=[f"joint_{i}" for i in range(joint_count)],
                         q=qpos[7:7 + joint_count], dq=qvel[6:6 + joint_count],
                         phase="REPLAY", message="上游保存的状态回放；无激光雷达数据",
                         gyro=qvel[3:6])
        frame_count += 1
    return result


dataset_playback.write_video_frame = write_video_frame


def playback_dataset(config):
    if camera_args.viewer:
        config.enable_onscreen = True
    return original_playback_dataset(config)


dataset_playback.playback_dataset = playback_dataset


def get_task_success(env):
    global last_viewer_frame
    if camera_args.viewer:
        # The state replay does not step physics, so pace the viewer at the
        # source dataset's 20 Hz recording rate instead of flashing past it.
        now = time.monotonic()
        if last_viewer_frame:
            time.sleep(max(0.0, last_viewer_frame + 0.05 - now))
        last_viewer_frame = time.monotonic()
    return original_get_task_success(env)


dataset_playback.get_task_success = get_task_success
sys.path.insert(0, str(Path.cwd() / "scripts"))
import playback_dataset as upstream_cli  # noqa: E402


if __name__ == "__main__":
    try:
        raise SystemExit(upstream_cli.main(original_args))
    finally:
        if recorder is not None:
            recorder.close("REPLAY_DONE")
