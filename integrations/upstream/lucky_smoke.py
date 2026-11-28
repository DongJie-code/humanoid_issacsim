#!/usr/bin/env python3
"""Render the Lucky Robots source MJCF with its real Dex3 G1 robot."""

import argparse
from pathlib import Path
import json
import sys

import cv2
import mujoco


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--steps", type=int)
parser.add_argument("--screenshot", type=Path, default=Path("outputs/upstream/lucky_original.png"))
parser.add_argument("--record-dir", type=Path)
parser.add_argument("--dashboard-port", type=int, default=8765)
args = parser.parse_args()
if args.steps is None:
    args.steps = 2000 if args.record_dir else 20
if args.steps < 0:
    parser.error("--steps must be >= 0")
root = Path(__file__).resolve().parents[2]
if args.record_dir:
    sys.path.insert(0, str(root))
    from visualization.frame_scene_recorder import FrameSceneRecorder
    from visualization.recording import check_dependencies
    check_dependencies()
scene = Path.cwd() / "scene.xml"
model = mujoco.MjModel.from_xml_path(str(scene))
data = mujoco.MjData(model)
if args.record_dir:
    config = json.loads((Path.cwd() / "model_config.json").read_text())
    data.qpos[0], data.qpos[2], data.qpos[3] = -0.6, 0.76, 1.0
    for name, value in config["default_joint_pos"].items():
        if name in config["joint_names"]:
            data.qpos[7 + config["joint_names"].index(name)] = value
    mujoco.mj_forward(model, data)
    recorder = FrameSceneRecorder(args.record_dir, scenario="原生 Lucky: G1 无窗口场景检查",
                                  port=args.dashboard_port)
    video_renderer = mujoco.Renderer(model, width=640, height=480)
    block = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "red_block")
else:
    recorder = video_renderer = None
try:
    for _ in range(args.steps):
        mujoco.mj_step(model, data)
        if recorder is not None and data.time - recorder.last_time >= 0.1 - 1e-5:
            video_renderer.update_scene(data, camera="side_view")
            frame = video_renderer.render().copy()
            count = len(config["joint_names"])
            recorder.capture(frame, time=float(data.time), position=data.qpos[:3],
                             quaternion=data.qpos[3:7], joint_names=config["joint_names"],
                             q=data.qpos[7:7 + count], dq=data.qvel[6:6 + count],
                             object_position=data.xpos[block], gyro=data.qvel[3:6],
                             phase="SCENE_READY", message="无窗口场景检查；未运行行走策略或激光雷达")
finally:
    if recorder is not None:
        recorder.close("SCENE_READY")
    if video_renderer is not None:
        video_renderer.close()
renderer = mujoco.Renderer(model, width=640, height=480)
renderer.update_scene(data, camera="head_cam")
frame = renderer.render()
output = args.screenshot if args.screenshot.is_absolute() else root / args.screenshot
output.parent.mkdir(parents=True, exist_ok=True)
if not cv2.imwrite(str(output), cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)):
    raise RuntimeError(f"Unable to write {output}")
renderer.close()
print(f"UPSTREAM_LUCKY_PASS bodies={model.nbody} actuators={model.nu} cameras={model.ncam} screenshot={output}")
