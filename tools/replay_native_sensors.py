#!/usr/bin/env python3
"""Replay saved native RGB streams and sensor telemetry without a simulator."""
import argparse
import json
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--directory', required=True, type=Path, help='Demo output directory, or its sensors/ subdirectory')
    p.add_argument('--port', type=int, default=8765)
    p.add_argument('--speed', type=float, default=1.)
    args = p.parse_args()
    if args.speed<=0:p.error('--speed must be positive')
    directory=args.directory.resolve()
    if (directory/'sensors').is_dir():directory=directory/'sensors'
    import cv2
    from visualization.dashboard import TransportDashboard
    rows=[json.loads(line) for line in (directory/'telemetry.jsonl').read_text().splitlines() if line.strip()]
    if not rows:p.error('Sensor log is empty')
    streams={name:cv2.VideoCapture(str(directory/(name+'.mp4'))) for name in rows[0]['cameras']}
    if not all(stream.isOpened() for stream in streams.values()):
        for stream in streams.values():stream.release()
        p.error('A recorded camera video is missing or cannot be decoded')
    server=TransportDashboard(args.port)
    try:
        started=time.monotonic()
        for row in rows:
            images={}
            for name,stream in streams.items():
                ok,frame=stream.read()
                if not ok:raise RuntimeError(f'Video ended before telemetry: {name}')
                ok,jpeg=cv2.imencode('.jpg',frame)
                if not ok:raise RuntimeError(f'Cannot encode {name}')
                images[name]=jpeg.tobytes()
            due=(row['time']-rows[0]['time'])/args.speed
            while time.monotonic()-started<due:
                time.sleep(min(.05,max(0,due-(time.monotonic()-started))))
            server.publish(dict(row, mode='replay'),images)
        print('回放完成，保留最后一帧；Ctrl+C 退出。',flush=True)
        while True:time.sleep(.2)
    except KeyboardInterrupt:pass
    finally:
        for stream in streams.values():stream.release()
        server.close()


if __name__=='__main__':main()
