"""Record any Isaac Lab scene with its live joints, cameras and geometric scan."""

import math
from pathlib import Path

import cv2
import numpy as np
import torch

from sensors.lidar import TransportLidar
from visualization.dashboard import TelemetryLog, TransportDashboard
from visualization.recording import TransportRecording


def add_recording_camera(cfg):
    """Attach a camera before gym.make() so headless scenes can also be filmed."""
    from isaaclab.sensors import CameraCfg
    import isaaclab.sim as sim_utils

    cfg.scene.recording_camera = CameraCfg(
        prim_path="/World/ScenarioRecordingCamera", width=1280, height=720,
        update_period=0.1, data_types=["rgb"],
        spawn=sim_utils.PinholeCameraCfg(focal_length=24, horizontal_aperture=30,
                                         clipping_range=(0.1, 100.0)),
    )


def _values(tensor):
    return tensor.detach().cpu().reshape(-1).tolist()


def _finite(value):
    if isinstance(value, (list, tuple)):
        return [_finite(item) for item in value]
    value = float(value)
    return value if math.isfinite(value) else 0.0


class IsaacSceneRecorder:
    """Use the same paired MP4 format as the walking transport recorder."""

    def __init__(self, env, directory, *, scenario, port=8765, destination=None):
        self.env = env
        self.scenario = scenario
        self.destination = destination
        self.phase = "SCENE_READY"
        self.message = ""
        self.last_capture = -math.inf
        self.last_velocity = None
        self.last_time = None
        self.grasp_owner = None
        self.lidar = TransportLidar()
        self.directory = Path(directory) if directory is not None else None
        self.dashboard = TransportDashboard(port)
        self.log = None
        self.recording = None
        if self.directory is None:
            return
        try:
            camera = env.scene["recording_camera"]
            robot = env.scene["robot"]
            center = robot.data.root_pos_w[0].detach().clone()
            if "object" in env.scene.keys():
                center = (center + env.scene["object"].data.root_pos_w[0]) / 2
            center[2] = 0.9
            camera.set_world_poses_from_view(
                eyes=(center + torch.tensor([2.4, 2.8, 1.6], device=env.device)).reshape(1, 3),
                targets=center.reshape(1, 3),
            )
            self.log = TelemetryLog(self.directory / "telemetry.jsonl")
            self.recording = TransportRecording(self.directory, port)
        except BaseException:
            self.close("FAILED")
            raise

    def mark(self, phase, message=""):
        self.phase, self.message = phase, message

    def _object_position(self, robot_position):
        scene = self.env.scene
        if "object" in scene.keys():
            return _values(scene["object"].data.root_pos_w[0]), True
        for name, item in scene.rigid_objects.items():
            if name != "robot":
                return _values(item.data.root_pos_w[0]), True
        return list(robot_position), False

    def snapshot(self, now):
        scene = self.env.scene
        robot = scene["robot"]
        data = robot.data
        position = _finite(_values(data.root_pos_w[0]))
        object_position, object_available = self._object_position(position)
        object_position = _finite(object_position)
        destination = _finite(self.destination if self.destination is not None else object_position)
        quaternion = _finite(_values(data.root_quat_w[0]))
        velocity = np.asarray(_finite(_values(data.root_lin_vel_w[0])), dtype=float)
        dt = now - self.last_time if self.last_time is not None else 0.0
        acceleration = ((velocity - self.last_velocity) / dt).tolist() if dt > 1e-6 else [0.0] * 3
        self.last_velocity, self.last_time = velocity, now
        names = list(robot.joint_names)
        gripper_ids = [i for i, name in enumerate(names) if "hand" in name.lower()][:2]
        gripper = _values(data.joint_pos[0, gripper_ids]) if gripper_ids else []
        torque = getattr(data, "applied_torque", None)
        owner = self.grasp_owner
        forces = list(owner.contact_forces()) if owner is not None else [0.0, 0.0]
        scan = self.lidar.sample(now, position, quaternion)
        images, available = {}, []
        for name in ("front_camera", "left_wrist_camera", "right_wrist_camera"):
            if name not in scene.sensors:
                continue
            rgb = scene[name].data.output.get("rgb")
            if rgb is None or not rgb.numel():
                continue
            frame = rgb[0, ..., :3].detach().cpu().numpy()
            ok, jpeg = cv2.imencode(".jpg", cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
            if ok:
                images[name], available = jpeg.tobytes(), [*available, name]
        foot_forces = {}
        if "contact_forces" in scene.sensors:
            contacts = scene["contact_forces"]
            foot_forces = {name: _finite(_values(contacts.data.net_forces_w[0, index]))
                           for index, name in enumerate(contacts.body_names) if "ankle_roll" in name}
        snapshot = {
            "time": round(now, 3), "phase": self.phase, "scenario_state": self.phase,
            "scenario": self.scenario, "message": self.message,
            "robot_position": position, "object_position": object_position,
            "destination": destination,
            "distance": math.dist(object_position, destination),
            "quaternion": quaternion,
            "gyro": _finite(_values(data.root_ang_vel_w[0])),
            "gyro_frame": "world", "acceleration_kind": "world_linear",
            "acceleration": _finite(acceleration), "foot_forces": foot_forces,
            "attached": bool(owner.object_attached) if owner is not None else False,
            "grasp_available": owner is not None,
            "object_available": object_available,
            "forces": _finite(forces), "gripper": _finite(gripper),
            "joints": {
                "names": names, "q": _finite(_values(data.joint_pos[0])),
                "dq": _finite(_values(data.joint_vel[0])),
                "tau": _finite(_values(torque[0])) if torque is not None else [0.0] * len(names),
            },
            "lidar": scan, "cameras": available,
        }
        return snapshot, images

    def tick(self, force=False):
        now = float(self.env.sim.current_time)
        if not force and now - self.last_capture < 0.1 - 1e-5:
            return
        rgb = None
        if self.recording is not None:
            camera = self.env.scene["recording_camera"]
            rgb = camera.data.output.get("rgb")
            if rgb is None or not rgb.numel():
                raise RuntimeError("The scenario recording camera has no RGB frame")
        snapshot, images = self.snapshot(now)
        self.dashboard.publish(snapshot, images)
        if self.log is not None:
            self.log.write(snapshot)
        if self.recording is not None:
            self.recording.capture(rgb[0, ..., :3].detach().cpu().numpy(), snapshot)
        self.last_capture = now

    def close(self, phase=None):
        try:
            if self.recording is not None:
                self.recording.close(phase or self.phase)
        finally:
            try:
                if self.log is not None:
                    self.log.close()
            finally:
                self.dashboard.close()
