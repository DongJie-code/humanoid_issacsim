"""Paired video/telemetry output for scenes outside Isaac Lab's env API."""

import math
from pathlib import Path

import cv2
import numpy as np

from visualization.dashboard import TelemetryLog, TransportDashboard
from visualization.recording import TransportRecording


def fit_720p(frame):
    height, width = frame.shape[:2]
    scale = min(1280 / width, 720 / height)
    resized = cv2.resize(frame, (round(width * scale), round(height * scale)))
    output = np.zeros((720, 1280, 3), dtype=np.uint8)
    x, y = (1280 - resized.shape[1]) // 2, (720 - resized.shape[0]) // 2
    output[y:y + resized.shape[0], x:x + resized.shape[1]] = resized
    return output


class FrameSceneRecorder:
    def __init__(self, directory, *, scenario, port=8765):
        self.scenario = scenario
        self.dashboard = TransportDashboard(port)
        self.log = None
        self.recording = None
        self.last_time = -math.inf
        self.phase = "SCENE_READY"
        self.closed = False
        try:
            self.log = TelemetryLog(Path(directory) / "telemetry.jsonl")
            self.recording = TransportRecording(directory, port)
        except BaseException:
            self.close("FAILED")
            raise

    def capture(self, rgb, *, time, position, quaternion, joint_names, q, dq,
                phase="MOTION", message="", object_position=None, torque=None,
                gyro=None, gripper=None, attached=None):
        if time - self.last_time < 0.1 - 1e-5:
            return
        frame = fit_720p(np.asarray(rgb, dtype=np.uint8))
        object_available = object_position is not None
        object_position = position if object_position is None else object_position
        numbers = lambda values: [float(value) for value in values]
        names = [str(name) for name in joint_names]
        q, dq = numbers(q), numbers(dq)
        torque = [0.0] * len(names) if torque is None else numbers(torque)
        gripper = ([] if gripper is None else numbers(gripper))
        position, object_position = numbers(position), numbers(object_position)
        snapshot = {
            "time": round(float(time), 3), "phase": phase, "scenario_state": phase,
            "scenario": self.scenario, "message": message,
            "robot_position": position, "object_position": object_position,
            "destination": object_position, "distance": 0.0,
            "quaternion": numbers(quaternion), "gyro": numbers([0.0] * 3 if gyro is None else gyro),
            "acceleration": [0.0] * 3, "foot_forces": {},
            "attached": bool(attached), "grasp_available": attached is not None,
            "object_available": object_available,
            "forces": [0.0, 0.0], "gripper": gripper,
            "joints": {"names": names, "q": q, "dq": dq, "tau": torque},
            "lidar": None, "cameras": ["front_camera"],
            "camera_labels": {"front_camera": "场景 RGB"},
        }
        ok, jpeg = cv2.imencode(".jpg", cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
        if not ok:
            raise RuntimeError("Could not encode scene frame for dashboard")
        self.dashboard.publish(snapshot, {"front_camera": jpeg.tobytes()})
        self.log.write(snapshot)
        self.recording.capture(frame, snapshot)
        self.last_time, self.phase = time, phase

    def close(self, phase=None):
        if self.closed:
            return
        self.closed = True
        try:
            if self.recording is not None:
                self.recording.close(phase or self.phase)
        finally:
            try:
                if self.log is not None:
                    self.log.close()
            finally:
                self.dashboard.close()
