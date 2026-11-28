"""Local, read-only transport telemetry server; no GUI package required."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from collections import deque
from pathlib import Path
import json
import threading
from urllib.parse import urlsplit


class TransportDashboard:
    def __init__(self, port=8765):
        self.lock = threading.Lock()
        self.snapshot = {"phase": "INITIALIZING", "time": 0.0}
        self.images = {}
        self.history = deque(maxlen=150)
        self.server = None
        self.thread = None
        if port is None:
            return
        owner = self
        page = Path(__file__).with_name("dashboard.html").read_bytes()

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                path = urlsplit(self.path).path
                status, content_type = 200, "application/json"
                if path == "/":
                    content_type, body = "text/html; charset=utf-8", page
                elif path == "/api/state":
                    with owner.lock:
                        body = json.dumps(owner.snapshot, allow_nan=False).encode()
                elif path == "/api/history":
                    with owner.lock:
                        body = json.dumps(list(owner.history), allow_nan=False).encode()
                elif path.startswith("/camera/"):
                    with owner.lock:
                        body = owner.images.get(path.removeprefix("/camera/"))
                    content_type = "image/jpeg"
                    if body is None:
                        status, body = 404, b"Camera not available"
                else:
                    status, body = 404, b"Not found"
                self.send_response(status)
                self.send_header("Content-Type", content_type)
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    self.wfile.write(body)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def log_message(self, *_):
                pass

        self.server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        print(f"[transport] dashboard: http://127.0.0.1:{self.server.server_port}", flush=True)

    def publish(self, snapshot, images=None):
        # Validate before publication; errors must not surface on the HTTP thread.
        json.dumps(snapshot, allow_nan=False)
        with self.lock:
            self.snapshot = snapshot
            # Curves only need scalar telemetry; send the current cloud via
            # /api/state instead of repeating 150 clouds on initial page load.
            history_snapshot = {key: value for key, value in snapshot.items() if key != 'lidar'}
            if self.history and self.history[-1].get("time") == snapshot.get("time"):
                self.history[-1] = history_snapshot
            else:
                self.history.append(history_snapshot)
            if images is not None:
                self.images = images

    def close(self):
        if self.server:
            self.server.shutdown()
            self.server.server_close()
            self.thread.join(timeout=2)


class TelemetryLog:
    def __init__(self, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        self.file = path.open("w", encoding="utf-8")

    def write(self, snapshot):
        self.file.write(json.dumps(snapshot, ensure_ascii=False, allow_nan=False) + "\n")
        self.file.flush()

    def close(self):
        self.file.close()


if __name__ == "__main__":
    import argparse
    import time

    parser = argparse.ArgumentParser(description="Replay a recorded transport sensor log without Isaac Sim.")
    parser.add_argument("--replay", required=True, type=Path)
    parser.add_argument("--port", default=8765, type=int)
    parser.add_argument("--speed", default=1.0, type=float, help="Playback speed multiplier")
    args = parser.parse_args()
    if args.speed <= 0:
        parser.error("speed must be positive")
    rows = [json.loads(line) for line in args.replay.read_text().splitlines() if line.strip()]
    if not rows:
        parser.error("Telemetry file is empty")
    server = TransportDashboard(args.port)
    try:
        started = time.monotonic()
        for row in rows:
            due = (row["time"] - rows[0]["time"]) / args.speed
            while time.monotonic() - started < due:
                time.sleep(max(0.0, min(0.1, due - (time.monotonic() - started))))
            server.publish(dict(row, mode="replay", cameras=[],
                                message="录制数据回放（不含相机帧）。 " + row.get("message", "")))
        print("[transport] Replay finished; keeping the final sample visible. Ctrl+C to exit.", flush=True)
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        server.close()
