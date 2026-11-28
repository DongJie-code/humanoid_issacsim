"""Record real native RGB and simulation time without a generated dashboard."""
import hashlib
import json
from pathlib import Path
import subprocess


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def encode_h264(path):
    """Finalize a browser-playable MP4 while preserving frame rate and timing."""
    path = Path(path)
    temporary = path.with_name(path.stem + ".h264.mp4")
    if temporary.exists():
        raise FileExistsError(f"H264 temporary file already exists: {temporary}")
    try:
        subprocess.run(["ffmpeg", "-v", "error", "-n", "-i", str(path), "-an",
                        "-c:v", "libx264", "-preset", "veryfast", "-crf", "18", "-threads", "4",
                        "-pix_fmt", "yuv420p", "-movflags", "+faststart", str(temporary)],
                       check=True, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        temporary.replace(path)
    finally:
        if temporary.exists():
            temporary.unlink()


class NativeEvidence:
    def __init__(self, directory, report, fps=20):
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        if (self.directory / "native.mp4").exists():
            raise FileExistsError(f"Native evidence already exists: {self.directory}")
        self.report = report
        self.fps = fps
        self.last_time = None
        self.first_time = None
        self.last_image = None
        self.writer = None
        self.frame_count = 0

    def due(self, sim_time):
        # Sample against the fixed video clock, rather than accumulating the
        # quantized source step size (50 Hz source versus 20 FPS video).
        return self.first_time is None or sim_time >= self.first_time + self.frame_count / self.fps - 1e-5

    def capture(self, rgb, sim_time, state):
        import cv2
        import numpy as np
        if not self.due(sim_time):
            return
        rgb = np.ascontiguousarray(rgb[..., :3], dtype=np.uint8)
        if rgb.ndim != 3 or rgb.shape[2] != 3 or rgb.std() < 2:
            raise RuntimeError("The original scene camera returned an invalid/blank frame")
        if self.writer is None:
            height, width = rgb.shape[:2]
            self.writer = cv2.VideoWriter(str(self.directory / "native.mp4"),
                                         cv2.VideoWriter_fourcc(*"mp4v"), self.fps, (width, height))
            if not self.writer.isOpened():
                raise RuntimeError("Cannot initialize native scene video encoder")
            if not cv2.imwrite(str(self.directory / "first.png"), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)):
                raise RuntimeError("Cannot save native scene screenshot")
            self.first_time = float(sim_time)
        self.writer.write(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        self.frame_count += 1
        self.last_time = float(sim_time)
        self.last_image = rgb.copy()
        with (self.directory / "state.jsonl").open("a") as stream:
            stream.write(json.dumps({"simulation_time": float(sim_time), **state}) + "\n")

    def close(self):
        import cv2
        if self.writer is not None:
            self.writer.release()
            self.writer = None
            try:
                encode_h264(self.directory / "native.mp4")
                self.report["video_codec"] = "h264"
            except Exception as exc:
                self.report["status"] = "FAIL"
                self.report.setdefault("errors", []).append(f"H264 encoding failed: {exc}")
        if self.last_image is not None:
            cv2.imwrite(str(self.directory / "last.png"), cv2.cvtColor(self.last_image, cv2.COLOR_RGB2BGR))
        self.report.update(video_frames=self.frame_count, video_fps=self.fps,
                           video_duration=self.frame_count / self.fps,
                           captured_simulation_interval=(self.last_time - self.first_time) if self.first_time is not None else 0)
        if not self.frame_count:
            self.report["status"] = "FAIL"
            self.report.setdefault("errors", []).append("No original scene frames recorded")
        (self.directory / "validation.json").write_text(json.dumps(self.report, indent=2) + "\n")
