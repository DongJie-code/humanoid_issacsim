"""DDS-free adapter for the repository's 910-input, 12-output walking policy.

Observation ordering and scaling follow action_provider_wh_dds.py. Joint names
are resolved explicitly: articulation indices and policy indices are different.
"""
from collections import deque
import math
import onnxruntime as ort
import torch


LEG_NAMES = [f"{side}_{joint}_joint" for joint in
             ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")
             for side in ("left", "right")]
ARM_NAMES = [f"{side}_{joint}_joint" for side in ("left", "right") for joint in
             ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
              "wrist_roll", "wrist_pitch", "wrist_yaw")]
HISTORY_NAMES = [
    'left_hip_pitch_joint', 'right_hip_pitch_joint', 'waist_yaw_joint',
    'left_hip_roll_joint', 'right_hip_roll_joint', 'waist_roll_joint',
    'left_hip_yaw_joint', 'right_hip_yaw_joint', 'waist_pitch_joint',
    'left_knee_joint', 'right_knee_joint',
    'left_shoulder_pitch_joint', 'right_shoulder_pitch_joint',
    'left_ankle_pitch_joint', 'right_ankle_pitch_joint',
    'left_shoulder_roll_joint', 'right_shoulder_roll_joint',
    'left_ankle_roll_joint', 'right_ankle_roll_joint',
    'left_shoulder_yaw_joint', 'right_shoulder_yaw_joint',
    'left_elbow_joint', 'right_elbow_joint',
    'left_wrist_roll_joint', 'right_wrist_roll_joint',
    'left_wrist_pitch_joint', 'right_wrist_pitch_joint',
    'left_wrist_yaw_joint', 'right_wrist_yaw_joint',
]


def waypoint_command(position, quaternion, target, max_speed=0.18, gain=0.8, heading=0.0):
    """World XY waypoint -> body-frame velocity with a desired world heading."""
    w, x, y, z = quaternion
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    dx, dy = target[0] - position[0], target[1] - position[1]
    distance = math.hypot(dx, dy)
    scale = min(gain, max_speed / max(distance, 1e-6))
    vx, vy = dx * scale, dy * scale
    yaw_error = math.atan2(math.sin(heading - yaw), math.cos(heading - yaw))
    return [math.cos(yaw) * vx + math.sin(yaw) * vy,
            -math.sin(yaw) * vx + math.cos(yaw) * vy,
            max(-0.35, min(0.35, yaw_error)), 0.8], distance


class WalkingPolicy:
    def __init__(self, robot, path):
        self.robot = robot
        self.session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
        spec = self.session.get_inputs()[0]
        if spec.shape != [1, 910] or self.session.get_outputs()[0].shape != [1, 12]:
            raise ValueError("Transport expects the bundled walking policy: input [1,910], output [1,12]")
        self.input_name = spec.name
        names = robot.data.joint_names
        self.legs = [names.index(n) for n in LEG_NAMES]
        self.obs_ids = [names.index(n) for n in LEG_NAMES + ARM_NAMES]
        self.history_ids = [names.index(n) for n in HISTORY_NAMES]
        self.default = robot.data.default_joint_pos.clone()
        self.previous = torch.zeros((1, 29), device=robot.device)
        self.history = deque(maxlen=10)

    def apply(self, target, command):
        data = self.robot.data
        cmd = torch.tensor([command], device=self.robot.device, dtype=torch.float32)
        obs = torch.cat((data.root_ang_vel_b, data.projected_gravity_b, cmd,
                         data.joint_pos[:, self.obs_ids] - self.default[:, self.obs_ids],
                         data.joint_vel[:, self.obs_ids] - data.default_joint_vel[:, self.obs_ids],
                         self.previous), dim=-1)
        if not self.history:
            self.history.extend([obs.clone()] * 10)
        else:
            self.history.append(obs.clone())
        inputs = torch.cat(list(self.history), dim=-1).clamp(-100, 100).cpu().numpy()
        raw = torch.as_tensor(self.session.run(None, {self.input_name: inputs})[0], device=self.robot.device)
        if not torch.isfinite(raw).all():
            raise RuntimeError("Walking policy returned non-finite actions")
        history_target = target.clone()
        history_target[:, self.legs] = raw
        self.previous = history_target[:, self.history_ids].clone()
        target[:, self.legs] = raw.clamp(-100, 100) * 0.25 + self.default[:, self.legs]
