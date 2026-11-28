"""Paired simulation-time MP4 capture: scene RGB and an actual Chrome dashboard."""
import base64
import json
import shutil
import subprocess
import tempfile
import time
from pathlib import Path
from urllib.request import urlopen

import cv2
import numpy as np


def check_dependencies():
    for executable in ('ffmpeg', 'google-chrome'):
        if not shutil.which(executable):
            raise RuntimeError(f'Recording requires {executable} on PATH')
    try:
        import websocket  # noqa: F401
    except ImportError as exc:
        raise RuntimeError('Run: python -m pip install websocket-client') from exc


class VideoWriter:
    def __init__(self, path, width, height, fps=10):
        self.path = Path(path)
        self.shape = (height, width, 3)
        self.frames = 0
        self.log = self.path.with_suffix('.ffmpeg.log').open('wb')
        self.process = subprocess.Popen([
            'ffmpeg', '-hide_banner', '-loglevel', 'error', '-n',
            '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{width}x{height}',
            '-r', str(fps), '-i', 'pipe:0', '-an', '-c:v', 'libx264',
            '-preset', 'veryfast', '-crf', '20', '-threads', '2',
            '-pix_fmt', 'yuv420p', '-movflags', '+faststart', str(self.path)],
            stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=self.log,
            start_new_session=True)

    def write(self, frame):
        if frame.shape != self.shape or frame.dtype != np.uint8:
            raise ValueError(f'Expected uint8 RGB {self.shape}, got {frame.shape}/{frame.dtype}')
        self.process.stdin.write(np.ascontiguousarray(frame).tobytes())
        self.frames += 1

    def close(self):
        try:
            if not self.process.stdin.closed:
                self.process.stdin.close()
            code = self.process.wait(timeout=30)
            if code:
                raise RuntimeError(f'Video encoder exited {code}; see {self.path.with_suffix(".ffmpeg.log")}')
        finally:
            if self.process.poll() is None:
                self.process.kill()
                self.process.wait()
            self.log.close()


class DashboardCapture:
    def __init__(self, url, directory, width=1600, height=1800):
        import websocket
        self.profile = tempfile.TemporaryDirectory(prefix='g1-record-chrome-')
        self.process = None
        self.socket = None
        self.log = (Path(directory) / 'chrome.log').open('wb')
        self.sequence = 0
        try:
            self.process = subprocess.Popen([
                'google-chrome', '--headless=new', '--disable-gpu', '--no-first-run',
                '--no-default-browser-check', '--disable-dev-shm-usage',
                '--remote-debugging-port=0', f'--user-data-dir={self.profile.name}',
                'about:blank'], stdout=self.log, stderr=self.log, start_new_session=True)
            port_file = Path(self.profile.name) / 'DevToolsActivePort'
            deadline = time.monotonic() + 30
            while not port_file.exists():
                if self.process.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError('Recording browser did not start; see chrome.log')
                time.sleep(.1)
            port = int(port_file.read_text().splitlines()[0])
            with urlopen(f'http://127.0.0.1:{port}/json', timeout=10) as response:
                page = next(p for p in json.load(response) if p['type'] == 'page')
            self.socket = websocket.create_connection(page['webSocketDebuggerUrl'], timeout=30,
                                                       suppress_origin=True)
            self.call('Emulation.setDeviceMetricsOverride', dict(width=width, height=height,
                      deviceScaleFactor=1, mobile=False))
            self.call('Page.navigate', dict(url=url + '/?recording=1'))
            deadline = time.monotonic() + 30
            while self.evaluate('typeof window.recordFrame') != 'function':
                if time.monotonic() > deadline:
                    raise RuntimeError('Dashboard recording page failed to load')
                time.sleep(.1)
        except BaseException:
            self.close()
            raise

    def call(self, method, params=None):
        self.sequence += 1
        self.socket.send(json.dumps(dict(id=self.sequence, method=method, params=params or {})))
        while True:
            reply = json.loads(self.socket.recv())
            if reply.get('id') == self.sequence:
                if 'error' in reply:
                    raise RuntimeError(f'Chrome {method}: {reply["error"]}')
                return reply.get('result', {})

    def evaluate(self, expression):
        result = self.call('Runtime.evaluate', dict(expression=expression, awaitPromise=True,
                                                   returnByValue=True))
        if 'exceptionDetails' in result:
            raise RuntimeError(f'Dashboard JavaScript error: {result["exceptionDetails"]}')
        return result.get('result', {}).get('value')

    def capture(self, snapshot):
        self.evaluate('window.recordFrame(' + json.dumps(snapshot, allow_nan=False) + ')')
        if self.evaluate('document.documentElement.scrollHeight > innerHeight'):
            raise RuntimeError('Dashboard exceeds recording height; refusing to crop content')
        data = self.call('Page.captureScreenshot', dict(format='jpeg', quality=85))['data']
        frame = cv2.imdecode(np.frombuffer(base64.b64decode(data), np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            raise RuntimeError('Chrome returned an invalid screenshot')
        return cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

    def close(self):
        if self.socket:
            self.socket.close()
        if self.process and self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait()
        self.log.close()
        self.profile.cleanup()


class TransportRecording:
    def __init__(self, directory, port):
        check_dependencies()
        self.directory = Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.browser = None
        self.writers = []
        self.first_time = self.last_time = None
        self.phase = 'INITIALIZING'
        self.closed = False
        if any((self.directory / name).exists() for name in ('robot.mp4', 'dashboard.mp4')):
            raise FileExistsError('Recording directory already contains videos; use a new directory')
        try:
            self.browser = DashboardCapture(f'http://127.0.0.1:{port}', self.directory)
            self.writers.append(VideoWriter(self.directory / 'robot.mp4', 1280, 720))
            self.writers.append(VideoWriter(self.directory / 'dashboard.mp4', 1600, 1800))
        except BaseException:
            self.close()
            raise
        print(f'[recording] Saving synchronized 10 fps videos to {self.directory}', flush=True)

    def capture(self, rgb, snapshot):
        dashboard = self.browser.capture(snapshot)
        self.writers[0].write(rgb)
        self.writers[1].write(dashboard)
        if self.first_time is None:
            self.first_time = snapshot['time']
        self.last_time, self.phase = snapshot['time'], snapshot['phase']

    def close(self, phase=None):
        if self.closed:
            return
        self.closed = True
        errors = []
        for writer in self.writers:
            try:
                writer.close()
            except Exception as exc:
                errors.append(str(exc))
        if self.browser:
            try:
                self.browser.close()
            except Exception as exc:
                errors.append(str(exc))
        summary = dict(fps=10, time_base='simulation', first_sim_time=self.first_time,
                       last_sim_time=self.last_time, phase=phase or self.phase,
                       videos={w.path.name: dict(frames=w.frames, seconds=w.frames / 10)
                               for w in self.writers}, errors=errors)
        (self.directory / 'recording.json').write_text(json.dumps(summary, indent=2))
        if errors:
            raise RuntimeError('; '.join(errors))
        print(f'[recording] Videos finalized: {self.directory}', flush=True)
