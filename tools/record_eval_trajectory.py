#!/usr/bin/env python3
"""Replay the official NVIDIA EvalTasks demonstration, with success evidence."""
import argparse
import gc
import json
import math
import sys
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integrations.upstream.native_catalog import native_info
from integrations.upstream.native_evidence import NativeEvidence, sha256


def motion_metrics(positions, joint_names, sample_dt):
    """Measure the actual motion, independently of the position command."""
    import numpy as np
    from scipy.signal import butter, sosfiltfilt

    ids = [
        i
        for i, name in enumerate(joint_names)
        if any(part in name for part in ("shoulder", "elbow", "wrist"))
    ]
    values = np.asarray(positions, dtype=np.float64)[:, ids]
    highpass = sosfiltfilt(
        butter(4, 5, btype="highpass", fs=1 / sample_dt, output="sos"), values, axis=0
    )
    return {
        "sample_dt": sample_dt,
        "arm_joint_names": [joint_names[i] for i in ids],
        "arm_highpass_5hz_rms_rad": float(np.sqrt(np.mean(highpass**2))),
        "arm_second_difference_rms_rad": float(np.sqrt(np.mean(np.diff(values, n=2, axis=0) ** 2))),
        "arm_peak_frame_displacement_rad": float(np.abs(np.diff(values, axis=0)).max()),
    }


def interpolate_targets(term, robot, raw, source_dt, physics_dt, time_scale):
    """Apply continuous position/velocity commands at each actual physics step."""
    import numpy as np
    import torch
    from scipy.interpolate import PchipInterpolator
    from scipy.ndimage import gaussian_filter1d

    names = list(term._joint_names)
    joint_ids = list(term._joint_ids)
    arm_ids = [
        i
        for i, name in enumerate(names)
        if any(part in name for part in ("shoulder", "elbow", "wrist"))
    ]
    hand_ids = [i for i, name in enumerate(names) if name.startswith(("L_", "R_"))]
    values = np.asarray(raw, dtype=np.float64).copy()
    values[:, arm_ids] = gaussian_filter1d(values[:, arm_ids], 1.5, axis=0, mode="nearest")
    values[:, hand_ids] = gaussian_filter1d(values[:, hand_ids], 0.5, axis=0, mode="nearest")
    initial = robot.data.joint_pos[0, joint_ids].cpu().numpy()
    curve = PchipInterpolator(
        np.arange(len(values) + 1) * source_dt, np.vstack([initial, values]), axis=0
    )
    derivative = curve.derivative()
    original_apply = term.apply_actions
    tick = 0

    def apply():
        nonlocal tick
        tick += 1
        source_time = min(tick * physics_dt / time_scale, len(values) * source_dt)
        position = torch.tensor(curve(source_time), device=robot.device, dtype=torch.float32)
        velocity = torch.tensor(
            derivative(source_time) / time_scale, device=robot.device, dtype=torch.float32
        )
        term._processed_actions[:] = position.unsqueeze(0)
        original_apply()
        robot.set_joint_velocity_target(velocity.unsqueeze(0), joint_ids=joint_ids)

    term.apply_actions = apply
    return values, lambda: tick


def tensor_tree(group, device, index=None):
    import h5py, torch

    result = {}
    for k, v in group.items():
        if isinstance(v, h5py.Group):
            result[k] = tensor_tree(v, device, index)
        else:
            value = torch.tensor(v[()] if index is None else v[index], device=device)
            result[k] = value.unsqueeze(0) if value.ndim == 1 else value
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--source", choices=["eval_pipe", "eval_nut"], required=True)
    p.add_argument("--dataset", type=Path, required=True)
    p.add_argument("--mode", choices=["actions", "states"], default="actions")
    p.add_argument("--profile", choices=["smooth", "original"], default="smooth")
    p.add_argument("--arm-damping", type=float, default=160.0)
    p.add_argument(
        "--arm-target-source",
        choices=["processed", "recorded"],
        default="recorded",
        help="Use official recorded arm positions as the nominal path; fingers keep processed targets",
    )
    p.add_argument(
        "--time-scale",
        type=float,
        default=1.5,
        help="Execute the smoothed trajectory this many times slower in physics",
    )
    p.add_argument(
        "--no-video", action="store_true", help="Full dynamics/metrics check without cameras"
    )
    p.add_argument("--device", default="cuda:0")
    p.add_argument("--record-dir", type=Path, required=True)
    p.add_argument("--sensor-dashboard", action="store_true")
    p.add_argument("--dashboard-port", type=int, default=8765)
    p.add_argument("--realtime", action="store_true")
    p.add_argument("--dashboard-hold-seconds", type=float, default=0)
    args = p.parse_args()
    if args.sensor_dashboard and args.no_video:
        p.error("--sensor-dashboard requires camera rendering; omit --no-video")
    args.record_dir = args.record_dir.resolve()
    if args.no_video and (args.record_dir / "state.jsonl").exists():
        raise FileExistsError(args.record_dir / "state.jsonl")
    if not math.isfinite(args.time_scale) or args.time_scale < 1:
        p.error("--time-scale must be at least 1")
    if not math.isfinite(args.arm_damping) or args.arm_damping <= 0:
        p.error("--arm-damping must be positive and finite")
    smooth = args.mode == "actions" and args.profile == "smooth"
    time_scale = args.time_scale if smooth else 1.0
    report = {
        **native_info("D005", "pipe" if args.source == "eval_pipe" else "nut"),
        "status": "RUNNING",
        "errors": [],
        "mode": (
            "smoothed and retimed official joint-target dynamics replay"
            if smooth
            else (
                "official processed joint-target action replay"
                if args.mode == "actions"
                else "official recorded simulation state replay"
            )
        ),
        "dataset": str(args.dataset),
        "dataset_sha256": sha256(args.dataset),
        "robot_replaced": False,
        "autonomous_policy_execution": False,
    }
    report.pop("validation", None)
    report.pop("evidence", None)
    report.pop("preview_control", None)
    report.update(
        control_profile="smooth" if smooth else args.mode,
        time_scale=time_scale,
        position_states_teleported_during_actions=False,
    )
    video_fps = 60 if smooth else 20
    evidence = None if args.no_video else NativeEvidence(args.record_dir, report, fps=video_fps)
    args.record_dir.mkdir(parents=True, exist_ok=True)
    from isaaclab.app import AppLauncher

    app = AppLauncher(
        headless=True,
        device=args.device,
        enable_cameras=not args.no_video,
        kit_args="--/plugins/carb.tasking.plugin/threadCount=4",
    ).app
    env = None
    sensors = None
    try:
        import carb, h5py, torch
        from integrations.upstream.native_isaac_baseline import create_original_env
        from isaaclab_tasks.manager_based.manipulation.pick_place.mdp.terminations import (
            task_done_nut_pour,
            task_done_exhaust_pipe,
        )

        settings = carb.settings.get_settings()
        settings.set_bool("/physics/updateToUsd", True)
        settings.set_bool("/physics/updateVelocitiesToUsd", True)
        source_dt = None

        def configure(cfg):
            nonlocal source_dt
            source_dt = float(cfg.sim.dt * cfg.decimation)
            if smooth:
                cfg.sim.dt = 1 / 240
                cfg.decimation = 4
                cfg.sim.render_interval = cfg.decimation
                cfg.scene.robot.spawn.articulation_props.solver_position_iteration_count = 32
                cfg.scene.robot.spawn.articulation_props.solver_velocity_iteration_count = 8
                for group in ("left-arm", "right-arm"):
                    cfg.scene.robot.actuators[group].damping = args.arm_damping
            if args.no_video:
                cfg.scene.native_observer = None
                cfg.scene.robot_pov_cam = None
                cfg.observations.policy.robot_pov_cam = None

        task, env = create_original_env(args.source, args.device, replay=True, configure=configure, sensor_dashboard=args.sensor_dashboard)
        env.reset()
        camera = None if args.no_video else env.scene["native_observer"]
        robot = env.scene["robot"]
        eye, target = [1.55, 1.95, 1.7], [0, 0.4, 1.03]
        if camera is not None:
            camera.set_world_poses_from_view(
                torch.tensor([eye], device=env.device), torch.tensor([target], device=env.device)
            )
        predicate = task_done_exhaust_pipe if args.source == "eval_pipe" else task_done_nut_pour
        with h5py.File(args.dataset) as source:
            demo = source["data/demo_0"]
            total = int(demo.attrs["num_samples"])
            env.reset_to(
                tensor_tree(demo["initial_state"], env.device),
                torch.tensor([0], device=env.device),
                is_relative=True,
            )
            if camera is not None:
                for _ in range(8):
                    env.sim.render()
            dt = float(env.cfg.sim.dt * env.cfg.decimation)
            states = demo["states"]
            actions = torch.tensor(demo["processed_actions"][()], device=env.device)
            if actions.shape[1] != env.action_manager.total_action_dim:
                raise ValueError("Original processed actions do not match target action dimensions")
            successes = 0
            start = float(env.sim.current_time)
            term = env.action_manager.get_term("gr1_action")
            assert list(term._joint_names) == list(
                env.cfg.actions.gr1_action.joint_names
            ), "Dataset joint order differs from the action interface"
            physics_tick = None
            if smooth:
                if args.arm_target_source == "recorded":
                    reference_joints = torch.tensor(
                        states["articulation/robot/joint_position"][()], device=env.device
                    ).reshape(total, -1)
                    for action_index, name in enumerate(term._joint_names):
                        if any(part in name for part in ("shoulder", "elbow", "wrist")):
                            actions[:, action_index] = reference_joints[
                                :, robot.joint_names.index(name)
                            ]
                values, physics_tick = interpolate_targets(
                    term, robot, actions.cpu().numpy(), source_dt, env.cfg.sim.dt, time_scale
                )
                actions = torch.tensor(values, device=env.device, dtype=torch.float32)
            actual_positions = []
            arm_ids = [
                j
                for j, name in enumerate(robot.joint_names)
                if any(part in name for part in ("shoulder", "elbow", "wrist"))
            ]
            max_arm_velocity = 0.0
            playback_steps = math.ceil(total * source_dt * time_scale / dt - 1e-6)
            if args.sensor_dashboard:
                from integrations.upstream.sensor_dashboard import IsaacSensors
                sensors = IsaacSensors(env, args.record_dir, args.source, port=args.dashboard_port,
                                       realtime=args.realtime, hold=args.dashboard_hold_seconds)
            for playback_index in range(playback_steps):
                source_time = min((playback_index + 1) * dt / time_scale, total * source_dt)
                i = min(max(math.ceil(source_time / source_dt - 1e-6) - 1, 0), total - 1)
                if args.mode == "actions":
                    env.step(actions[i].unsqueeze(0))
                    now = float(env.sim.current_time) - start
                else:
                    env.reset_to(
                        tensor_tree(states, env.device, i),
                        torch.tensor([0], device=env.device),
                        is_relative=True,
                    )
                    now = (i + 1) * dt
                if sensors is not None:
                    sensors.sample(now)
                success = bool(predicate(env)[0].item())
                successes += int(success)
                if camera is not None:
                    env.sim.render()
                    camera.update(0.0, force_recompute=True)
                positions = {
                    name: env.scene[name].data.root_pos_w[0].cpu().tolist()
                    for name in states["rigid_object"]
                }
                reference = torch.tensor(
                    states["articulation/robot/joint_position"][i], device=env.device
                )
                error = float((robot.data.joint_pos[0] - reference).abs().max().item())
                positions_actual = robot.data.joint_pos[0].cpu().tolist()
                max_arm_velocity = max(
                    max_arm_velocity, float(robot.data.joint_vel[0, arm_ids].abs().max().item())
                )
                if not torch.isfinite(robot.data.joint_pos).all():
                    raise RuntimeError("Nonfinite joint state during dynamics replay")
                actual_positions.append(positions_actual)
                state = {
                    "dataset_index": i,
                    "source_time": source_time,
                    "task_success": success,
                    "joint_positions": positions_actual,
                    "object_positions": positions,
                    "recorded_joint_state_max_error_rad": error,
                    "joint_target_positions": term.processed_actions[0].cpu().tolist(),
                }
                if evidence:
                    evidence.capture(
                        camera.data.output["rgb"][0, ..., :3].cpu().numpy(), now, state
                    )
                else:
                    with (args.record_dir / "state.jsonl").open("a") as stream:
                        stream.write(json.dumps({"simulation_time": now, **state}) + "\n")
                if playback_index % 50 == 49:
                    print(
                        "EVAL_PROGRESS",
                        args.source,
                        playback_index + 1,
                        playback_steps,
                        "success",
                        success,
                        flush=True,
                    )
            report.update(
                status="PASS" if success else "FAIL",
                task=task,
                source_samples=total,
                replayed_samples=total,
                trajectory_complete=True,
                final_task_success=success,
                success_samples=successes,
                simulation_time=now,
                physics_steps=(
                    physics_tick() if physics_tick else playback_steps * env.cfg.decimation
                ),
                physics_dt=float(env.cfg.sim.dt),
                source_dt=source_dt,
                arm_damping=args.arm_damping if smooth else 100.0,
                robot_solver_position_iterations=(
                    env.cfg.scene.robot.spawn.articulation_props.solver_position_iteration_count
                ),
                robot_solver_velocity_iterations=(
                    env.cfg.scene.robot.spawn.articulation_props.solver_velocity_iteration_count
                ),
                arm_target_source=args.arm_target_source if smooth else "processed",
                wrist_stiffness=3000.0,
                wrist_damping=args.arm_damping if smooth else 100.0,
                maximum_observed_arm_velocity_rad_s=max_arm_velocity,
                arm_gaussian_sigma_source_samples=1.5 if smooth else 0,
                hand_gaussian_sigma_source_samples=0.5 if smooth else 0,
                interpolation="PCHIP position with velocity feedforward" if smooth else "none",
                motion_metrics=motion_metrics(actual_positions, robot.joint_names, dt),
                motion_metrics_20hz=motion_metrics(
                    actual_positions[2::3] if smooth else actual_positions, robot.joint_names, 0.05
                ),
                source_success_predicate=predicate.__name__,
                dataset_declares_success=bool(demo.attrs["success"]),
                dataset_env_args=json.loads(source["data"].attrs["env_args"]),
                camera_eye=eye,
                camera_target=target,
                source_url=str(source.attrs.get("source_url", "")),
                joint_names=list(robot.joint_names),
                replay_action_joint_names=list(env.cfg.actions.gr1_action.joint_names),
                final_object_positions=positions,
            )
            if not success:
                report["errors"].append(
                    "Original task success predicate failed at the end of this replay"
                )
    except BaseException:
        report["status"] = "FAIL"
        report["errors"].append(traceback.format_exc())
        traceback.print_exc()
    finally:
        if sensors is not None:
            sensors.close()
        camera = robot = None
        if env:
            env.close()
            env = None
            gc.collect()
        if evidence:
            evidence.close()
        else:
            (args.record_dir / "validation.json").write_text(json.dumps(report, indent=2) + "\n")
        print("EVAL_RECORD_RESULT", json.dumps(report), flush=True)
        if report["status"] != "PASS":
            import omni.kit.app

            omni.kit.app.get_app().post_quit(1)
        app.close(wait_for_replicator=False)
    return int(report["status"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())
