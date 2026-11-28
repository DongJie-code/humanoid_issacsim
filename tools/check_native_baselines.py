#!/usr/bin/env python3
"""Audit recorded native baselines using the actual MP4s and source hashes."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integrations.upstream.native_catalog import REFERENCE_ROOT, load_catalog, native_info
from integrations.upstream.native_evidence import sha256


def check_case(design, subscene=None):
    info = native_info(design, subscene)
    if info["validation"] != "PASS":
        raise RuntimeError(f'{design}/{subscene or "default"}: {info["validation"]}')
    report_path = Path(info["evidence"])
    report = json.loads(report_path.read_text())
    directory = report_path.parent
    video = directory / "native.mp4"
    probe = json.loads(subprocess.check_output([
        "ffprobe", "-v", "error", "-select_streams", "v:0", "-count_frames",
        "-show_entries", "stream=width,height,avg_frame_rate,nb_read_frames,codec_name:format=duration",
        "-of", "json", str(video)], text=True))
    stream = probe["streams"][0]
    frames, duration = int(stream["nb_read_frames"]), float(probe["format"]["duration"])
    numerator, denominator = map(int, stream["avg_frame_rate"].split("/"))
    fps = numerator / denominator
    assert frames == report["video_frames"], "Encoded frames differ from report"
    assert fps == report["video_fps"], "Encoded FPS differs from report"
    assert abs(duration - report["video_duration"]) < .01, "Encoded duration differs from report"
    assert abs(duration - report["simulation_time"]) <= 1 / fps + .001, "Video timing does not match simulation"
    subprocess.run(["ffmpeg", "-v", "error", "-i", str(video), "-f", "null", "-"], check=True,
                   stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    state = [json.loads(line) for line in (directory / "state.jsonl").read_text().splitlines()]
    assert len(state) == frames, "State/frame count mismatch"
    assert all(b["simulation_time"] > a["simulation_time"] for a, b in zip(state, state[1:])), "State clock is not monotonic"
    assert report["original_geometry"] and not report["robot_replaced"], "Generated scene recorded as native"
    assert report["original_demo_actions"] == "NOT RUN", "Baseline must not claim demo success"
    for path, digest in report["source_file_sha256"].items():
        assert sha256(path) == digest, f"Original source changed after recording: {path}"
    result = {"design_id": design, "subscene": subscene, "source": report["source"],
              "robot": report["robot"], "source_commit": report["source_commit"], "status": "PASS",
              "report": str(report_path), "video": str(video), "last_image": str(directory / "last.png"),
              "video_sha256": sha256(video), "codec": stream["codec_name"], "width": stream["width"],
              "height": stream["height"], "frames": frames, "fps": fps, "duration": duration,
              "simulation_time": report["simulation_time"], "steps": report["steps"],
              "physics_steps": report["physics_steps"], "source_files_unchanged": True,
              "original_demo_actions": "NOT RUN", "video_fully_decoded": True}
    for field in ("factory_counts", "robot_usd", "upstream_visual_options", "camera", "root_fixed"):
        if field in report:
            result[field] = report[field]
    return result


def check_mirror():
    root = REFERENCE_ROOT / "nucleus"
    checked, failures, unavailable = 0, [], []
    for name in ("upstream_manifest.json", "native_mdl_texture_manifest.json"):
        manifest = json.loads((root / name).read_text())
        unavailable.extend(manifest.get("failures", []))
        for record in manifest["assets"]:
            path = Path(record["path"])
            if not path.is_absolute():
                path = root / path
            if not path.is_file():
                failures.append(f"Missing mirrored source asset: {path}")
                continue
            digest = hashlib.sha256()
            with path.open("rb") as stream:
                for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                    digest.update(chunk)
            if digest.hexdigest() != record["sha256"]:
                failures.append(f"Changed mirrored source asset: {path}")
            checked += 1
    return {"checked_assets": checked, "hash_or_presence_failures": failures,
            "upstream_unavailable_texture_defaults": unavailable}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT / "outputs/native_baselines/acceptance.json")
    args = parser.parse_args()
    results, errors = [], []
    for design, subscene in [(key, None) for key in load_catalog()] + [("D005", "nut")]:
        try:
            results.append(check_case(design, subscene))
        except Exception as exc:
            errors.append(f"{design}/{subscene or 'default'}: {type(exc).__name__}: {exc}")
    try:
        mirror = check_mirror()
        errors.extend(mirror["hash_or_presence_failures"])
    except Exception as exc:
        mirror = {}
        errors.append(f"Source mirror: {type(exc).__name__}: {exc}")
    status = "FAIL" if errors else ("PASS_WITH_SOURCE_ASSET_WARNINGS" if mirror.get("upstream_unavailable_texture_defaults") else "PASS")
    acceptance = {"timestamp_utc": datetime.now(timezone.utc).isoformat(), "status": status,
                  "scope": "original scene/robot load, actual stepping and recorded video; original demo actions NOT RUN",
                  "cases": results, "source_asset_mirror": mirror, "errors": errors,
                  "robot_replacement_interface": "NOT IMPLEMENTED"}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(acceptance, indent=2) + "\n")
    print(json.dumps({"status": status, "cases": len(results), "errors": errors, "output": str(args.output)}))
    return bool(errors)


if __name__ == "__main__":
    raise SystemExit(main())
