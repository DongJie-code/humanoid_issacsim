#!/usr/bin/env python3
"""Reproduce original scenes and robots before making replaceable G1 versions."""
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import sys
import traceback

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from integrations.upstream.native_catalog import REFERENCE_ROOT, native_info
from integrations.upstream.native_evidence import NativeEvidence, sha256


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--design-id", required=True)
    parser.add_argument("--subscene", choices=("pipe", "nut"))
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--device", default="cpu", choices=("cpu", "cuda", "cuda:0"))
    length = parser.add_mutually_exclusive_group()
    length.add_argument("--steps", type=int)
    length.add_argument("--duration", type=float)
    parser.add_argument("--record-dir", type=Path)
    parser.add_argument("--camera", help="Select a named camera already authored in the original MuJoCo scene.")
    parser.add_argument("--opaque-robot", action="store_true", help="HMG only: use its upstream translucent_robot=False display option.")
    args = parser.parse_args()
    if (args.steps is not None and args.steps < 1) or (args.duration is not None and args.duration <= 0):
        parser.error("--steps and --duration must be positive")
    if args.headless and args.steps is None and args.duration is None:
        args.duration = 5.0
    row = native_info(args.design_id, args.subscene)
    if args.opaque_robot and row["source"] != "hmg":
        parser.error("--opaque-robot is available for original HMG D001 only")
    row.pop("validation", None)
    row.pop("evidence", None)
    checkout = REFERENCE_ROOT / row["checkout"]
    if not checkout.is_dir():
        parser.error(f"Original source checkout missing: {checkout}")
    directory = args.record_dir or ROOT / "outputs/native_baselines" / row["source"] / datetime.now().strftime("%Y%m%d_%H%M%S")
    directory = directory.resolve()
    report = {**row, "status": "RUNNING", "errors": [], "original_demo_actions": "NOT RUN",
              "output_directory": str(directory), "materials": "original upstream materials",
              "scope": "original scene and original robot baseline; no generated G1 scene"}
    source_files = {
        "lucky": [checkout / "scene.xml", checkout / "g1.xml", checkout / "run.py", checkout / "model_config.json"],
        "hmg": [checkout / "scripts/demo_random_action.py"],
        "factory": [checkout / "scenes/humanoid_loading_factory.usd"],
        "arena": [checkout / "isaaclab_arena/examples/example_environments/galileo_g1_locomanip_pick_and_place_environment.py"],
        "eval_pipe": [checkout / "source/isaaclab_eval_tasks/isaaclab_eval_tasks/tasks/manipulation/pick_place/exhaustpipe_gr1t2_closedloop_env_cfg.py"],
        "eval_nut": [checkout / "source/isaaclab_eval_tasks/isaaclab_eval_tasks/tasks/manipulation/pick_place/nutpour_gr1t2_closedloop_env_cfg.py"],
    }[row["source"]]
    before = {str(path): sha256(path) for path in source_files}
    report["source_file_sha256"] = before
    if row["source"] == "arena":
        material_manifest = REFERENCE_ROOT / "nucleus/native_mdl_texture_manifest.json"
        if material_manifest.is_file():
            audit = json.loads(material_manifest.read_text())
            report["source_material_audit"] = {
                "manifest": str(material_manifest), "mirrored_texture_defaults": len(audit.get("assets", [])),
                "unavailable_texture_defaults": audit.get("failures", []),
            }
    evidence = NativeEvidence(directory, report)
    app = None
    env = None
    exit_code = 0
    os.chdir(checkout)
    print(f'NATIVE_BASELINE_START {row["design_id"]} {row["source"]} {row["robot"]}', flush=True)
    try:
        if row["simulator"] == "MuJoCo":
            os.environ.setdefault("MUJOCO_GL", "egl" if args.headless else "glfw")
            from integrations.upstream import native_mujoco
            getattr(native_mujoco, row["source"])(args, checkout, evidence)
        else:
            from isaaclab.app import AppLauncher
            from types import SimpleNamespace
            if row["source"] == "arena":
                import pinocchio
            app = AppLauncher(headless=args.headless, device=args.device, enable_cameras=True,
                              kit_args="--/plugins/carb.tasking.plugin/threadCount=4").app
            from integrations.upstream import native_isaac_baseline
            env = native_isaac_baseline.run(args, row, checkout, evidence, app)
        assert before == {str(path): sha256(path) for path in source_files}, "Original source files changed"
        report["source_files_unchanged"] = True
        report["status"] = "PASS"
    except BaseException as exc:
        exit_code = 1
        report["status"] = "FAIL"
        report["errors"].append(f"{type(exc).__name__}: {exc}")
        traceback.print_exc()
    finally:
        evidence.close()
        exit_code = exit_code or int(report["status"] != "PASS")
        pointer = ROOT / "outputs/native_baselines" / row["source"] / "latest.json"
        pointer.parent.mkdir(parents=True, exist_ok=True)
        pointer.write_text(json.dumps({"status": report["status"], "source_commit": row.get("source_commit"),
                                       "report": str(directory / "validation.json")}, indent=2) + "\n")
        print("NATIVE_BASELINE_RESULT " + json.dumps(report), flush=True)
        if app is not None:
            if exit_code:
                import omni.kit.app
                omni.kit.app.get_app().post_quit(exit_code)
            app.close(wait_for_replicator=False)
    return exit_code or int(report["status"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())
