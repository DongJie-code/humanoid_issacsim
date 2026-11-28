#!/usr/bin/env python3
"""Record Arena's original replay without changing its downloaded source file."""

import argparse
import runpy
from pathlib import Path
import sys

PROJECT_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT_ROOT))

parser = argparse.ArgumentParser(add_help=False)
parser.add_argument("--record-dir", type=Path, required=True)
parser.add_argument("--dashboard-port", type=int, default=8765)
record_args, upstream_args = parser.parse_known_args()
from visualization.recording import check_dependencies
check_dependencies()

import gymnasium as gym

original_make = gym.make
recorders = []


def recording_make(*args, **kwargs):
    from visualization.isaac_scene_recorder import IsaacSceneRecorder, add_recording_camera

    cfg = kwargs.get("cfg")
    if cfg is None:
        raise RuntimeError("Arena replay did not provide an Isaac Lab scene config")
    add_recording_camera(cfg)
    wrapper = original_make(*args, **kwargs)
    env = wrapper.unwrapped
    original_reset, original_step, original_close = env.reset, env.step, env.close
    recorder = None

    def reset(*reset_args, **reset_kwargs):
        nonlocal recorder
        result = original_reset(*reset_args, **reset_kwargs)
        if recorder is None:
            recorder = IsaacSceneRecorder(env, record_args.record_dir,
                                          scenario="原生 Arena: Galileo G1 回放",
                                          port=record_args.dashboard_port)
            recorder.mark("REPLAY", "正在回放上游演示轨迹")
            recorders.append(recorder)
        return result

    def step(*step_args, **step_kwargs):
        result = original_step(*step_args, **step_kwargs)
        if recorder is not None:
            recorder.tick()
        return result

    def close():
        if recorder is not None:
            recorder.close("REPLAY_DONE")
            recorders.remove(recorder)
        return original_close()

    env.reset, env.step, env.close = reset, step, close
    return wrapper


def main():
    source = Path.cwd() / "isaaclab_arena/scripts/replay_demos.py"
    if not source.is_file():
        raise FileNotFoundError(source)
    gym.make = recording_make
    previous_argv = sys.argv
    try:
        sys.argv = [str(source), *upstream_args]
        runpy.run_path(str(source), run_name="__main__")
    finally:
        sys.argv = previous_argv
        gym.make = original_make
        for recorder in recorders:
            recorder.close("STOPPED")


if __name__ == "__main__":
    main()
