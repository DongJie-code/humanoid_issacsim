"""Original scenes are a separate baseline from generated G1 adaptations."""
import json
import os
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2]
REFERENCE_ROOT = Path(os.environ.get("UNITREE_UPSTREAM_ROOT", Path.home() / "unitree_demo_upstreams"))


def load_catalog():
    return json.loads((ROOT / "configs/native_scene_registry.yaml").read_text())


def get_native(design_id, subscene=None):
    try:
        row = dict(load_catalog()[design_id.upper()])
    except KeyError as exc:
        raise ValueError(f"Unknown native scene {design_id}") from exc
    if subscene:
        if subscene not in row.get("subscenes", {}):
            raise ValueError("--subscene pipe/nut is available for D005 only")
        row["source"] = row["subscenes"][subscene]
    return {"design_id": design_id.upper(), "variant": "native", **row}


def native_info(design_id, subscene=None):
    row = get_native(design_id, subscene)
    checkout = REFERENCE_ROOT / row["checkout"]
    result = {**row, "checkout_path": str(checkout), "checkout_present": checkout.is_dir(),
              "validation": "NOT RUN", "generated_g1_scene": False}
    if checkout.is_dir():
        result["source_commit"] = subprocess.check_output(
            ["git", "-C", str(checkout), "rev-parse", "HEAD"], text=True).strip()
    pointer = ROOT / "outputs/native_baselines" / row["source"] / "latest.json"
    if pointer.is_file():
        recorded = json.loads(pointer.read_text())
        if result.get("source_commit") and recorded.get("source_commit") == result["source_commit"]:
            report_path = Path(recorded.get("report", ""))
            if report_path.is_file():
                report = json.loads(report_path.read_text())
                if report.get("source_commit") != result["source_commit"]:
                    return result
                result["evidence"] = str(report_path)
                result["validation"] = report.get("status", "NOT RUN")
                if result["validation"] == "PASS" and not (
                    report.get("video_frames", 0) > 0 and report.get("source_files_unchanged")
                    and (report_path.parent / "native.mp4").is_file()
                ):
                    result["validation"] = "EVIDENCE MISSING"
    return result
