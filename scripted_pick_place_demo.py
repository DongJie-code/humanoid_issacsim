#!/usr/bin/env python3
"""Deterministic G1 pick-and-place demo for the existing cylinder scene.

The demo uses the fixed-base G1 with the Dex1 parallel gripper.  Arm motion is
generated online with Isaac Lab's damped-least-squares differential IK; no
policy, dataset, or training is involved.

The cylinder remains under PhysX control throughout.  A temporary fixed joint
is created only after both fingertip contact sensors confirm a grasp, then it
is removed before the gripper opens over the tray.
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path


PROJECT_ROOT = Path(__file__).resolve().parent
os.environ["PROJECT_ROOT"] = str(PROJECT_ROOT)

from isaaclab.app import AppLauncher


parser = argparse.ArgumentParser(description="Scripted Unitree G1 cylinder pick-and-place demo.")
parser.add_argument("--transport", action="store_true", help="Run the floating-base walking transport demo.")
parser.add_argument("--design-id", choices=("D002", "D003", "D004", "D005", "D006"),
                    help="Select a registered scenario while preserving the original demo without this flag.")
parser.add_argument("--preview-only", action="store_true",
                    help="Only load and display D004/D005 without running their transport cycle.")
parser.add_argument("--full-cycle", action="store_true",
                    help="For D006, unload the machine to the finished bin after loading it (two grasps).")
parser.add_argument("--dashboard-port", type=int, default=8765, help="Local sensor dashboard HTTP port.")
parser.add_argument("--no-dashboard", action="store_true", help="Disable the browser dashboard server.")
parser.add_argument("--transport-distance", type=float, default=1.2, help="Distance between the two tables in meters.")
parser.add_argument("--max-seconds", type=float, default=180.0, help="Transport simulation timeout.")
parser.add_argument("--model-path", default="assets/policies/policy.onnx", help="Walking ONNX policy path.")
parser.add_argument("--telemetry-file", default="outputs/transport/telemetry.jsonl", help="Transport telemetry log.")
parser.add_argument("--fast", action="store_true", help="Run transport without real-time pacing (for validation).")
parser.add_argument("--record-dir", type=Path, help="Record robot and dashboard MP4 videos to this directory.")
parser.add_argument(
    "--task",
    type=str,
    default="Isaac-PickPlace-Cylinder-G129-Dex1-Joint",
    help="Existing fixed-base Dex1 task to load.",
)
parser.add_argument("--settle-seconds", type=float, default=1.0, help="Time to let the scene settle before moving.")
parser.add_argument("--hold-seconds", type=float, default=3.0, help="Time to show the final result before exiting.")
parser.add_argument(
    "--speed",
    type=float,
    default=1.0,
    help="Motion speed multiplier; values above 1 shorten waypoint durations.",
)
parser.add_argument(
    "--drop-position",
    type=float,
    nargs=3,
    metavar=("X", "Y", "Z"),
    default=(0.14, 0.30, 1.08),
    help="Cylinder center above the existing tray, in world coordinates.",
)
parser.add_argument(
    "--dynamic-arm-control",
    action="store_true",
    help="Use actuator-only arm tracking; the default uses deterministic table-safe arm interpolation.",
)
parser.add_argument("--sensor-dashboard", action="store_true", help="Enable live cameras, lidar and sensor dashboard")
AppLauncher.add_app_launcher_args(parser)
args_cli = parser.parse_args()
if args_cli.preview_only and args_cli.design_id not in ("D004", "D005"):
    parser.error('--preview-only applies only to D004 and D005')
if args_cli.full_cycle and args_cli.design_id != 'D006':
    parser.error('--full-cycle applies only to D006')
if args_cli.sensor_dashboard:
    if args_cli.no_dashboard:
        parser.error("--sensor-dashboard conflicts with --no-dashboard")
    args_cli.enable_cameras = True
if args_cli.record_dir:
    if args_cli.no_dashboard:
        parser.error('--record-dir requires an enabled dashboard')
    args_cli.enable_cameras = True
    from visualization.recording import check_dependencies
    check_dependencies()
    args_cli.record_dir = args_cli.record_dir.resolve()
    if any((args_cli.record_dir / name).exists() for name in ('robot.mp4', 'dashboard.mp4')):
        parser.error('record-dir already contains videos; choose a new directory')
    import signal
    def stop_recording(signum, frame):
        raise KeyboardInterrupt('Recording stopped by signal')
    signal.signal(signal.SIGTERM, stop_recording)
if args_cli.design_id:
    from scenarios.registry import get_design
    args_cli.transport = True
    args_cli.task = get_design(args_cli.design_id)['task_id']
if args_cli.transport:
    if not args_cli.design_id:
        args_cli.task = "Isaac-Move-Cylinder-G129-Dex1-Wholebody"
    if args_cli.transport_distance < 0.8 or args_cli.max_seconds <= 0:
        parser.error("transport-distance must be >= 0.8 m and max-seconds must be positive")

app_launcher = AppLauncher(args_cli)
simulation_app = app_launcher.app


import gymnasium as gym
import omni.usd
import torch
from pxr import Gf, Sdf, UsdPhysics

import isaaclab.sim as sim_utils
from isaaclab.assets import AssetBaseCfg
from isaaclab.controllers import DifferentialIKController, DifferentialIKControllerCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.utils.math import quat_apply, quat_mul, subtract_frame_transforms
from isaaclab_tasks.utils.parse_cfg import parse_env_cfg

import tasks  # noqa: F401  # registers the Unitree Gym environments


ARM_JOINT_SUFFIXES = (
    "shoulder_pitch_joint",
    "shoulder_roll_joint",
    "shoulder_yaw_joint",
    "elbow_joint",
    "wrist_roll_joint",
    "wrist_pitch_joint",
    "wrist_yaw_joint",
)
STAGING_JOINT_PATH = "/World/DemoJoints/object_staging_joint"


class ScriptedPickPlace:
    """Small state-machine-like helper around differential IK."""

    def __init__(
        self,
        env,
        arm: str,
        kinematic_tracking: bool,
        shared_joint_target: torch.Tensor | None = None,
    ):
        self.env = env
        self.scene = env.scene
        self.sim = env.sim
        self.robot = self.scene["robot"]
        self.object = self.scene["object"]
        self.arm = arm
        self.kinematic_tracking = kinematic_tracking
        self.device = self.robot.device
        self.dt = self.sim.get_physics_dt()

        arm_joint_names = [f"{arm}_{suffix}" for suffix in ARM_JOINT_SUFFIXES]
        self.arm_joint_ids, resolved_arm_names = self.robot.find_joints(arm_joint_names, preserve_order=True)
        self.gripper_joint_ids, resolved_gripper_names = self.robot.find_joints(
            [f"{arm}_hand_Joint1_1", f"{arm}_hand_Joint2_1"], preserve_order=True
        )
        ee_body_ids, resolved_body_names = self.robot.find_bodies(f"{arm}_hand_base_link")
        tip_1_ids, _ = self.robot.find_bodies(f"{arm}_hand_Link1_3")
        tip_2_ids, _ = self.robot.find_bodies(f"{arm}_hand_Link2_3")

        if len(self.arm_joint_ids) != 7:
            raise RuntimeError(f"Expected 7 {arm} arm joints, found {resolved_arm_names}.")
        if len(self.gripper_joint_ids) != 2:
            raise RuntimeError(f"Expected 2 {arm} gripper joints, found {resolved_gripper_names}.")
        if len(ee_body_ids) != 1:
            raise RuntimeError(f"Could not uniquely resolve {arm} end effector: {resolved_body_names}.")
        if len(tip_1_ids) != 1 or len(tip_2_ids) != 1:
            raise RuntimeError(f"Could not resolve both {arm} Dex1 fingertip links.")

        self.ee_body_id = ee_body_ids[0]
        self.tip_body_ids = (tip_1_ids[0], tip_2_ids[0])
        self.ee_jacobian_id = self.ee_body_id - 1 if self.robot.is_fixed_base else self.ee_body_id
        self.contact_sensors = tuple(
            tuple(self.scene[f"{arm}_finger_{finger_index}_{segment_index}_contact"] for segment_index in (1, 2, 3))
            for finger_index in (1, 2)
        )

        ik_cfg = DifferentialIKControllerCfg(
            command_type="pose",
            use_relative_mode=False,
            ik_method="dls",
            ik_params={"lambda_val": 0.05},
        )
        self.ik = DifferentialIKController(ik_cfg, num_envs=1, device=self.device)

        # Measured on the existing Dex1 USD: negative opens and positive closes.
        # The previous demo had these signs reversed.
        self.open_gripper = -0.017
        self.closed_gripper = 0.022
        self.gripper_target = self.open_gripper
        self.fixed_joint_path = f"/World/DemoJoints/{arm}_grasp_joint"
        self.object_attached = False
        self.initial_ee_quat_w = None
        self.target_ee_quat_w = None

        self.full_joint_target = (
            shared_joint_target if shared_joint_target is not None else self.robot.data.default_joint_pos.clone()
        )
        self.arm_joint_ids_t = torch.tensor(self.arm_joint_ids, dtype=torch.long, device=self.device)
        self.gripper_joint_ids_t = torch.tensor(self.gripper_joint_ids, dtype=torch.long, device=self.device)
        all_arm_names = [f"{side}_{suffix}" for side in ("left", "right") for suffix in ARM_JOINT_SUFFIXES]
        self.all_arm_joint_ids, _ = self.robot.find_joints(all_arm_names, preserve_order=True)
        self.zero_all_arm_velocity = torch.zeros((1, len(self.all_arm_joint_ids)), device=self.device)

        print(f"[demo] arm joints: {resolved_arm_names}")
        print(f"[demo] gripper joints: {resolved_gripper_names}")
        print(f"[demo] end effector: {resolved_body_names[0]}")

    def ee_position_w(self) -> torch.Tensor:
        return self.robot.data.body_pos_w[:, self.ee_body_id].clone()

    def object_position_w(self) -> torch.Tensor:
        return self.object.data.root_pos_w.clone()

    def finger_positions_w(self) -> tuple[torch.Tensor, torch.Tensor]:
        return (
            self.robot.data.body_pos_w[:, self.tip_body_ids[0]].clone(),
            self.robot.data.body_pos_w[:, self.tip_body_ids[1]].clone(),
        )

    def finger_center_w(self) -> torch.Tensor:
        tip_1_w, tip_2_w = self.finger_positions_w()
        return 0.5 * (tip_1_w + tip_2_w)

    def rod_axis_w(self) -> torch.Tensor:
        return quat_apply(
            self.object.data.root_quat_w,
            torch.tensor([[0.0, 0.0, 1.0]], dtype=torch.float32, device=self.device),
        )

    def point_on_rod_w(self, axial_offset: float) -> torch.Tensor:
        return self.object_position_w() + self.rod_axis_w() * axial_offset

    def lock_current_orientation(self):
        self.initial_ee_quat_w = self.robot.data.body_quat_w[:, self.ee_body_id].clone()
        self.target_ee_quat_w = self.initial_ee_quat_w.clone()
        print(f"[demo] {self.arm} gripper keeps its initial orientation")

    def align_orientation_to_rod(self):
        """Rotate the initial grasp orientation with the rod's measured tilt."""
        base_quat_w = (
            self.target_ee_quat_w
            if self.target_ee_quat_w is not None
            else self.robot.data.body_quat_w[:, self.ee_body_id].clone()
        )
        vertical_w = torch.tensor([[0.0, 0.0, 1.0]], dtype=torch.float32, device=self.device)
        rod_axis_w = self.rod_axis_w()
        cross_w = torch.linalg.cross(vertical_w, rod_axis_w, dim=-1)
        dot = torch.sum(vertical_w * rod_axis_w, dim=-1, keepdim=True)
        tilt_quat_w = torch.nn.functional.normalize(torch.cat((1.0 + dot, cross_w), dim=-1), dim=-1)
        self.target_ee_quat_w = quat_mul(tilt_quat_w, base_quat_w)
        print(f"[demo] {self.arm} wrist aligns to rod axis {rod_axis_w[0].tolist()}")

    def restore_initial_orientation(self):
        if self.initial_ee_quat_w is not None:
            self.target_ee_quat_w = self.initial_ee_quat_w.clone()
            print(f"[demo] {self.arm} wrist returns upright during placement")

    def contact_forces(self) -> tuple[float, float]:
        forces = []
        for finger_sensors in self.contact_sensors:
            finger_force = 0.0
            for sensor in finger_sensors:
                force_matrix = sensor.data.force_matrix_w
                if force_matrix is not None:
                    finger_force = max(
                        finger_force,
                        torch.linalg.vector_norm(force_matrix, dim=-1).max().item(),
                    )
            forces.append(finger_force)
        return forces[0], forces[1]

    def grasp_geometry(self) -> tuple[float, float, float, float]:
        tip_1_w, tip_2_w = self.finger_positions_w()
        finger_center_w = 0.5 * (tip_1_w + tip_2_w)
        finger_gap = torch.linalg.vector_norm(tip_1_w - tip_2_w, dim=-1).item()
        delta_w = finger_center_w - self.object_position_w()
        rod_axis_w = self.rod_axis_w()
        axial_offset = torch.sum(delta_w * rod_axis_w, dim=-1)
        radial_error = torch.linalg.vector_norm(delta_w - axial_offset.unsqueeze(-1) * rod_axis_w, dim=-1).item()
        mean_gripper_joint = self.robot.data.joint_pos[0, self.gripper_joint_ids].mean().item()
        return finger_gap, radial_error, abs(axial_offset.item()), mean_gripper_joint

    def attach_object_after_contact(self, force_threshold: float = 0.10, handover: bool = False):
        finger_gap, radial_error, axial_offset, mean_gripper_joint = self.grasp_geometry()
        force_1, force_2 = self.contact_forces()
        joint_pos = self.robot.data.joint_pos[0, self.gripper_joint_ids].tolist()
        print(
            f"[demo] {self.arm} grasp check: contacts=({force_1:.2f}, {force_2:.2f}) N, "
            f"finger_gap={finger_gap:.3f} m, radial_error={radial_error:.3f} m, "
            f"axial_offset={axial_offset:.3f} m, joints={joint_pos}, "
            f"object={self.object_position_w()[0].tolist()}"
        )
        if force_1 < force_threshold or force_2 < force_threshold:
            raise RuntimeError(
                f"{self.arm} grasp rejected: both fingertips must contact the rod before lifting."
            )
        if handover:
            valid_geometry = finger_gap <= 0.090 and radial_error <= 0.100 and axial_offset <= 0.18
        else:
            valid_geometry = (
                finger_gap <= 0.060
                and mean_gripper_joint >= -0.002
                and radial_error <= 0.040
                and axial_offset <= 0.16
            )
        if not valid_geometry:
            raise RuntimeError(
                f"{self.arm} grasp rejected: contacts occurred outside a valid closed pinch geometry."
            )

        stage = omni.usd.get_context().get_stage()
        if stage.GetPrimAtPath(STAGING_JOINT_PATH).IsValid():
            stage.RemovePrim(STAGING_JOINT_PATH)
        if stage.GetPrimAtPath(self.fixed_joint_path).IsValid():
            stage.RemovePrim(self.fixed_joint_path)

        hand_pose_w = self.robot.data.body_pose_w[:, self.ee_body_id]
        object_pose_w = self.object.data.root_pose_w
        relative_pos, relative_quat = subtract_frame_transforms(
            hand_pose_w[:, :3], hand_pose_w[:, 3:7], object_pose_w[:, :3], object_pose_w[:, 3:7]
        )
        relative_pos = relative_pos[0].detach().cpu().tolist()
        relative_quat = relative_quat[0].detach().cpu().tolist()

        joint = UsdPhysics.FixedJoint.Define(stage, self.fixed_joint_path)
        robot_root = self.robot.root_physx_view.prim_paths[0].rsplit("/", 1)[0]
        object_path = self.object.root_physx_view.prim_paths[0]
        joint.CreateBody0Rel().SetTargets([Sdf.Path(f"{robot_root}/{self.arm}_hand_base_link")])
        joint.CreateBody1Rel().SetTargets([Sdf.Path(object_path)])
        joint.CreateLocalPos0Attr().Set(Gf.Vec3f(*relative_pos))
        joint.CreateLocalRot0Attr().Set(
            Gf.Quatf(relative_quat[0], Gf.Vec3f(relative_quat[1], relative_quat[2], relative_quat[3]))
        )
        joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0))
        joint.CreateLocalRot1Attr().Set(Gf.Quatf(1.0))
        self.object_attached = True
        print(f"[demo] {self.arm} physical grasp joint created after verified contact")

    def close_until_contact(
        self,
        name: str,
        seconds: float,
        force_threshold: float = 0.10,
        handover_from: ScriptedPickPlace | None = None,
    ):
        """Close dynamically and stop as soon as both fingertips contact the rod."""
        # Keep the fingers on the rod's own centerline while preserving the
        # selected axial grasp offset.  This also works after the left hand has
        # carried the rod to the handover point with a small tilt.
        center_delta_w = self.finger_center_w() - self.object_position_w()
        axial_offset = torch.sum(center_delta_w * self.rod_axis_w(), dim=-1, keepdim=True)
        target_center_w = self.object_position_w() + self.rod_axis_w() * axial_offset
        steps = max(1, int(seconds / self.dt))
        start_gripper = self.robot.data.joint_pos[:, self.gripper_joint_ids].clone()
        peak_forces = [0.0, 0.0]
        consecutive_contact_steps = 0
        print(
            f"[demo] {name}: monitoring both fingertip contacts for {steps} steps; "
            f"finger_center={target_center_w[0].tolist()}, object={self.object_position_w()[0].tolist()}"
        )

        for index in range(steps):
            alpha = (index + 1) / steps
            desired_gripper = start_gripper + (self.closed_gripper - start_gripper) * alpha
            self.gripper_target = desired_gripper
            # During handover the rod can rotate slightly while both hands are
            # touching it, so update the same axial point every physics step.
            target_center_w = self.object_position_w() + self.rod_axis_w() * axial_offset
            current_center_w = self.finger_center_w()
            command_ee_w = self.ee_position_w() + (target_center_w - current_center_w)
            self.step(command_ee_w)
            forces = self.contact_forces()
            peak_forces[0] = max(peak_forces[0], forces[0])
            peak_forces[1] = max(peak_forces[1], forces[1])
            if (
                handover_from is not None
                and handover_from.object_attached
                and forces[0] >= force_threshold
                and forces[1] >= force_threshold
            ):
                print(f"[demo] {self.arm} has two-finger contact; transferring grasp constraint")
                self.attach_object_after_contact(force_threshold, handover=True)
                handover_from.release_object()
                self.gripper_target = self.closed_gripper
                return
            finger_gap, radial_error, axial_offset, mean_gripper_joint = self.grasp_geometry()
            valid_geometry = (
                finger_gap <= 0.060
                and mean_gripper_joint >= -0.002
                and radial_error <= 0.040
                and axial_offset <= 0.16
            )
            if forces[0] >= force_threshold and forces[1] >= force_threshold and valid_geometry:
                consecutive_contact_steps += 1
                if consecutive_contact_steps >= 2:
                    self.attach_object_after_contact(force_threshold)
                    return
            else:
                consecutive_contact_steps = 0

        print(f"[demo] {self.arm} peak fingertip forces: {peak_forces}")
        self.attach_object_after_contact(force_threshold)

    def release_object(self):
        stage = omni.usd.get_context().get_stage()
        print(f"[demo] {self.arm} releases object at {self.object_position_w()[0].tolist()}")
        if stage.GetPrimAtPath(self.fixed_joint_path).IsValid():
            stage.RemovePrim(self.fixed_joint_path)
        self.object_attached = False
        print(f"[demo] {self.arm} physical grasp joint released")

    def step(self, target_ee_position_w: torch.Tensor):
        ee_pos_w = self.ee_position_w()
        ee_quat_w = self.robot.data.body_quat_w[:, self.ee_body_id]

        # Keep target pose, measured pose, and PhysX's geometric Jacobian in
        # the world frame.  The G1 asset has a rotated root pose, so mixing
        # world- and root-frame quantities sends the arm in the wrong direction.
        jacobian_w = self.robot.root_physx_view.get_jacobians()[
            :, self.ee_jacobian_id, :, self.arm_joint_ids
        ]
        joint_pos = self.robot.data.joint_pos[:, self.arm_joint_ids]

        target_quat_w = self.target_ee_quat_w if self.target_ee_quat_w is not None else ee_quat_w
        self.ik.set_command(torch.cat((target_ee_position_w, target_quat_w), dim=-1))
        computed_target = self.ik.compute(ee_pos_w, ee_quat_w, jacobian_w, joint_pos)

        # Limit each control update and respect the configured soft joint limits.
        computed_target = joint_pos + torch.clamp(computed_target - joint_pos, min=-0.04, max=0.04)
        limits = self.robot.data.soft_joint_pos_limits[:, self.arm_joint_ids]
        computed_target = torch.maximum(torch.minimum(computed_target, limits[..., 1]), limits[..., 0])

        self.full_joint_target[:, self.arm_joint_ids_t] = computed_target
        self.full_joint_target[:, self.gripper_joint_ids_t] = self.gripper_target
        self.robot.set_joint_position_target(self.full_joint_target)
        if self.kinematic_tracking:
            # Only the seven arm joints are written deterministically.  The
            # gripper remains actuator-driven so contacts can stop its fingers.
            self.robot.write_joint_state_to_sim(
                self.full_joint_target[:, self.all_arm_joint_ids],
                self.zero_all_arm_velocity,
                joint_ids=self.all_arm_joint_ids,
            )
        self.scene.write_data_to_sim()
        self.sim.step()
        self.scene.update(self.dt)
        recorder = getattr(self, "scene_recorder", None)
        if recorder is not None:
            recorder.tick()

    def move_to(self, name: str, target_w, seconds: float, gripper: float | None = None):
        if not simulation_app.is_running():
            return
        if gripper is not None:
            self.gripper_target = gripper

        target_w = torch.as_tensor(target_w, dtype=torch.float32, device=self.device).reshape(1, 3)
        start_w = self.ee_position_w()
        steps = max(1, int(seconds / self.dt))
        print(f"[demo] {name}: {steps} steps -> {target_w[0].tolist()}")

        for index in range(steps):
            if not simulation_app.is_running():
                break
            alpha = (index + 1) / steps
            # Smoothstep removes velocity discontinuities at waypoint boundaries.
            alpha = alpha * alpha * (3.0 - 2.0 * alpha)
            command_w = start_w + (target_w - start_w) * alpha
            self.step(command_w)

    def hold(self, name: str, seconds: float, gripper: float | None = None):
        self.move_to(name, self.ee_position_w(), seconds, gripper=gripper)

    def move_finger_center_to(self, name: str, target_w, seconds: float, gripper: float | None = None):
        """Move the midpoint of the two fingertips instead of the palm-base origin."""
        if gripper is not None:
            self.gripper_target = gripper
        target_w = torch.as_tensor(target_w, dtype=torch.float32, device=self.device).reshape(1, 3)
        start_w = self.finger_center_w()
        steps = max(1, int(seconds / self.dt))
        print(f"[demo] {name}: {steps} fingertip-center steps -> {target_w[0].tolist()}")

        for index in range(steps):
            if not simulation_app.is_running():
                break
            alpha = (index + 1) / steps
            alpha = alpha * alpha * (3.0 - 2.0 * alpha)
            command_center_w = start_w + (target_w - start_w) * alpha
            current_center_w = self.finger_center_w()
            command_ee_w = self.ee_position_w() + (command_center_w - current_center_w)
            self.step(command_ee_w)

        # Continue closed-loop correction after the interpolated trajectory so
        # low-stiffness physical actuators converge instead of lagging behind.
        if not self.kinematic_tracking:
            for _ in range(max(1, int(0.40 / self.dt))):
                current_center_w = self.finger_center_w()
                command_ee_w = self.ee_position_w() + (target_w - current_center_w)
                self.step(command_ee_w)


def settle_scene(demo: ScriptedPickPlace, seconds: float):
    target = demo.ee_position_w()
    demo.gripper_target = demo.open_gripper
    steps = max(1, int(seconds / demo.dt))
    print(f"[demo] settling scene for {steps} steps")
    for _ in range(steps):
        if not simulation_app.is_running():
            break
        demo.step(target)


def create_object_staging_joint(env):
    """Hold the unsupported upright rod still until a verified pinch grasp."""
    stage = omni.usd.get_context().get_stage()
    if stage.GetPrimAtPath(STAGING_JOINT_PATH).IsValid():
        stage.RemovePrim(STAGING_JOINT_PATH)

    object_asset = env.scene["object"]
    object_path = object_asset.root_physx_view.prim_paths[0]
    object_pose_w = object_asset.data.root_pose_w[0].detach().cpu().tolist()
    joint = UsdPhysics.FixedJoint.Define(stage, STAGING_JOINT_PATH)
    joint.CreateBody1Rel().SetTargets([Sdf.Path(object_path)])
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(*object_pose_w[:3]))
    joint.CreateLocalRot0Attr().Set(
        Gf.Quatf(object_pose_w[3], Gf.Vec3f(object_pose_w[4], object_pose_w[5], object_pose_w[6]))
    )
    joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0))
    joint.CreateLocalRot1Attr().Set(Gf.Quatf(1.0))
    print("[demo] upright rod staging joint created; it will release after verified two-finger contact")


def run_demo(env, recorder=None):
    robot = env.scene["robot"]
    shared_joint_target = robot.data.default_joint_pos.clone()
    left = ScriptedPickPlace(
        env,
        "left",
        kinematic_tracking=not args_cli.dynamic_arm_control,
        shared_joint_target=shared_joint_target,
    )
    right = ScriptedPickPlace(
        env,
        "right",
        kinematic_tracking=not args_cli.dynamic_arm_control,
        shared_joint_target=shared_joint_target,
    )
    if recorder is not None:
        left.scene_recorder = right.scene_recorder = recorder
        recorder.grasp_owner = left
        recorder.mark("SETTLE", "双手抓放场景就绪")
    create_object_staging_joint(env)
    settle_scene(left, args_cli.settle_seconds)
    speed = max(0.1, float(args_cli.speed))

    def duration(seconds: float) -> float:
        return seconds / speed

    # Both arms start bent above the tabletop.  The left hand makes one direct
    # approach to the rod; no high pre-grasp or vertical descent is used.
    left.gripper_target = left.open_gripper
    right.gripper_target = right.open_gripper
    left.lock_current_orientation()
    right.lock_current_orientation()
    left_safe_w = left.finger_center_w()
    right_safe_w = right.finger_center_w()
    print(f"[demo] initial left fingertip center: {left_safe_w[0].tolist()}")
    print(f"[demo] initial right fingertip center: {right_safe_w[0].tolist()}")

    object_w = left.object_position_w()
    print(f"[demo] measured cylinder position: {object_w[0].tolist()}")

    left.move_finger_center_to("left hand goes straight to rod", object_w, duration(2.0), gripper=left.open_gripper)
    if recorder is not None:
        recorder.mark("GRASP", "左手抓取物品")
    left.close_until_contact("left gripper closes on rod", duration(2.5))

    # Move the grasped rod to the robot's center.  The right hand grasps the
    # upper half of the long rod so the two grippers do not occupy the same spot.
    handover_object_w = torch.tensor([[-0.15, 0.28, 1.08]], dtype=torch.float32, device=left.device)
    left_handover_w = left.finger_center_w() + (handover_object_w - left.object_position_w())
    left.move_finger_center_to("left hand brings rod to center", left_handover_w, duration(1.8))

    right.align_orientation_to_rod()
    right_grasp_w = right.point_on_rod_w(0.10)
    right.move_finger_center_to(
        "right hand goes straight to handover point", right_grasp_w, duration(2.0), gripper=right.open_gripper
    )
    if recorder is not None:
        recorder.grasp_owner = right
        recorder.mark("GRASP", "右手接收物品")
    right.close_until_contact("right gripper receives rod", duration(2.5), handover_from=left)
    right.hold("right hand secures handover", duration(0.4), gripper=right.closed_gripper)
    secured_gap, secured_radial, secured_axial, _ = right.grasp_geometry()
    secured_forces = right.contact_forces()
    secured_joints = robot.data.joint_pos[0, right.gripper_joint_ids].tolist()
    print(
        f"[demo] right secured grasp: contacts=({secured_forces[0]:.2f}, {secured_forces[1]:.2f}) N, "
        f"finger_gap={secured_gap:.3f} m, radial_error={secured_radial:.3f} m, "
        f"axial_offset={secured_axial:.3f} m, joints={secured_joints}"
    )

    # The right grasp constraint now owns the rod.  Release and retract the left
    # hand before the right hand performs one direct placement motion.
    if left.object_attached:
        left.release_object()
    left.hold("left gripper opens after handover", duration(0.5), gripper=left.open_gripper)
    left.move_finger_center_to("left hand returns to safe pose", left_safe_w, duration(1.2))

    drop_object_w = torch.tensor([args_cli.drop_position], dtype=torch.float32, device=right.device)
    right_drop_w = right.finger_center_w() + (drop_object_w - right.object_position_w())
    right.restore_initial_orientation()
    if recorder is not None:
        recorder.mark("PLACE", "右手将物品放入托盘")
    right.move_finger_center_to("right hand places rod directly in tray", right_drop_w, duration(2.2))
    right.release_object()
    right.hold("right gripper opens", duration(0.6), gripper=right.open_gripper)
    right.move_finger_center_to("right hand returns to safe pose", right_safe_w, duration(1.2))
    right.hold("show result", args_cli.hold_seconds)

    final_object_w = right.object_position_w()[0]
    target = torch.tensor(args_cli.drop_position, dtype=torch.float32, device=right.device)
    horizontal_error = torch.linalg.vector_norm(final_object_w[:2] - target[:2]).item()
    # Bounds measured from the tray embedded in the existing PackingTable USD.
    in_tray = (
        0.05 <= final_object_w[0].item() <= 0.80
        and 0.20 <= final_object_w[1].item() <= 0.71
        and final_object_w[2].item() > 0.70
    )
    print(f"[demo] final cylinder position: {final_object_w.tolist()}")
    print(f"[demo] horizontal distance from requested drop point: {horizontal_error:.3f} m")
    if in_tray:
        print("[demo] SUCCESS: cylinder is within the tray area")
        if recorder is not None:
            recorder.mark("SUCCESS", "物品已放入托盘")
    else:
        print("[demo] WARNING: cylinder missed the tray; tune --drop-position if the table asset changed")
        if recorder is not None:
            recorder.mark("FAILED", "物品没有落入托盘")
    if recorder is not None:
        recorder.tick(force=True)


def configure_minimal_scene(env_cfg):
    """Keep only the demo assets and replace the warehouse with a clean room."""
    # The shared task scene contains a warehouse and five distant duplicate
    # tables.  Disable them only for this script so other repository tasks are
    # unaffected.
    env_cfg.scene.room_walls = None

    # The repository preset is tuned for teleoperation and lets the arms sag
    # substantially under gravity.  Use firmer, still-dynamic gains for this
    # slow manipulation demo.  The original shared robot preset is untouched.
    arm_actuator = env_cfg.scene.robot.actuators["arms"]
    arm_actuator.stiffness = {
        ".*_shoulder_.*_joint": 220.0,
        ".*_elbow_joint": 260.0,
        ".*_wrist_.*_joint": 120.0,
    }
    arm_actuator.damping = {
        ".*_shoulder_.*_joint": 12.0,
        ".*_elbow_joint": 14.0,
        ".*_wrist_.*_joint": 8.0,
    }
    hand_actuator = env_cfg.scene.robot.actuators["hands"]
    hand_actuator.stiffness = 400.0
    hand_actuator.damping = 12.0
    hand_actuator.friction = 5.0

    # Both arms begin in the symmetric forward pose.  In this asset a positive
    # right elbow angle folds that hand down below the table, so keep both
    # elbows at zero and perform no start-up arm sweep.
    env_cfg.scene.robot.init_state.joint_pos.update(
        {
            "left_shoulder_pitch_joint": 0.0,
            "left_shoulder_roll_joint": 0.0,
            "left_shoulder_yaw_joint": 0.0,
            "left_elbow_joint": 0.0,
            "left_wrist_roll_joint": 0.0,
            "left_wrist_pitch_joint": 0.0,
            "left_wrist_yaw_joint": 0.0,
            "right_shoulder_pitch_joint": 0.0,
            "right_shoulder_roll_joint": 0.0,
            "right_shoulder_yaw_joint": 0.0,
            "right_elbow_joint": 0.0,
            "right_wrist_roll_joint": 0.0,
            "right_wrist_pitch_joint": 0.0,
            "right_wrist_yaw_joint": 0.0,
            "left_hand_Joint1_1": -0.017,
            "left_hand_Joint2_1": -0.017,
            "right_hand_Joint1_1": -0.017,
            "right_hand_Joint2_1": -0.017,
        }
    )
    env_cfg.scene.robot.init_state.pos = (-0.15, 0.0, 0.76)
    env_cfg.scene.packing_table.init_state.pos = (-0.20, 0.55, -0.20)
    # Spawn the rod already resting upright on the tabletop.  The repository
    # default drops it from above, which injects enough energy to topple it
    # before a contact-driven grasp can begin.
    env_cfg.scene.object.init_state.pos = (-0.35, 0.40, 0.969)
    env_cfg.scene.object.init_state.rot = (1.0, 0.0, 0.0, 0.0)
    env_cfg.scene.object.spawn.rigid_props = sim_utils.RigidBodyPropertiesCfg(
        linear_damping=2.0,
        angular_damping=8.0,
        max_depenetration_velocity=0.5,
    )

    duplicate_tables = (
        "packing_table_2",
        "packing_table_3",
        "packing_table_4",
        "packing_table_5",
        "packing_table_6",
    )
    for table_name in duplicate_tables:
        if hasattr(env_cfg.scene, table_name):
            setattr(env_cfg.scene, table_name, None)

    env_cfg.scene.ground = AssetBaseCfg(
        prim_path="/World/GroundPlane",
        spawn=sim_utils.GroundPlaneCfg(size=(8.0, 8.0), color=(0.24, 0.25, 0.27)),
        collision_group=-1,
    )

    def wall_cfg(prim_path: str, position: tuple[float, float, float], size: tuple[float, float, float]):
        return AssetBaseCfg(
            prim_path=prim_path,
            init_state=AssetBaseCfg.InitialStateCfg(pos=position),
            spawn=sim_utils.CuboidCfg(
                size=size,
                collision_props=sim_utils.CollisionPropertiesCfg(),
                visual_material=sim_utils.PreviewSurfaceCfg(
                    diffuse_color=(0.68, 0.70, 0.74),
                    roughness=0.9,
                ),
            ),
            collision_group=-1,
        )

    # Three walls leave the camera side open while presenting a clean room.
    env_cfg.scene.back_wall = wall_cfg("/World/MinimalRoom/BackWall", (0.0, -2.0, 1.5), (6.0, 0.10, 3.0))
    env_cfg.scene.left_wall = wall_cfg("/World/MinimalRoom/LeftWall", (-3.0, 0.5, 1.5), (0.10, 5.0, 3.0))
    env_cfg.scene.right_wall = wall_cfg("/World/MinimalRoom/RightWall", (3.0, 0.5, 1.5), (0.10, 5.0, 3.0))

    # Each finger has three collision-bearing links. Filtered reporting is only
    # reliable when one ContactSensor maps to one rigid body per environment.
    for arm in ("left", "right"):
        for finger_index in (1, 2):
            for segment_index in (1, 2, 3):
                sensor_name = f"{arm}_finger_{finger_index}_{segment_index}_contact"
                setattr(
                    env_cfg.scene,
                    sensor_name,
                    ContactSensorCfg(
                        prim_path=f"{{ENV_REGEX_NS}}/Robot/{arm}_hand_Link{finger_index}_{segment_index}",
                        update_period=0.0,
                        history_length=3,
                        filter_prim_paths_expr=["{ENV_REGEX_NS}/Object"],
                    ),
                )


def main():
    env_cfg = parse_env_cfg(args_cli.task, device=args_cli.device, num_envs=1)
    env_cfg.seed = 42
    if args_cli.transport:
        from scenarios.transport.scene import configure_transport_scene
        configure_transport_scene(env_cfg, args_cli)
    else:
        configure_minimal_scene(env_cfg)
        if args_cli.record_dir:
            from visualization.isaac_scene_recorder import add_recording_camera
            add_recording_camera(env_cfg)

    # AppLauncher only enables RTX camera support when --enable_cameras is
    # supplied.  Removing camera configs here makes headless control-only runs
    # much faster while preserving the normal visual demo path.
    if not args_cli.enable_cameras:
        for camera_name in ("world_camera", "front_camera", "left_wrist_camera", "right_wrist_camera"):
            if hasattr(env_cfg.scene, camera_name):
                setattr(env_cfg.scene, camera_name, None)
        if hasattr(env_cfg.observations.policy, "camera_image"):
            env_cfg.observations.policy.camera_image = None

    if args_cli.sensor_dashboard or args_cli.record_dir:
        env_cfg.sim.enable_scene_query_support = True
    env = gym.make(args_cli.task, cfg=env_cfg).unwrapped

    recorder = None
    try:
        # ManagerBasedEnv starts the simulator and initializes all scene handles
        # inside gym.make().  Calling sim.reset() again here would run every
        # initialization callback twice (especially expensive for the cameras).
        if not args_cli.headless:
            if args_cli.transport:
                env.sim.set_camera_view(eye=(3.6, 3.0, 2.4) if args_cli.design_id == 'D006' else (3.1, 2.8, 2.1),
                    target=(0.15, -args_cli.transport_distance if args_cli.design_id == 'D006'
                            else -args_cli.transport_distance / 2, 0.8))
            else:
                env.sim.set_camera_view(eye=(2.0, 2.5, 1.8), target=(0.0, 0.35, 0.95))
        if args_cli.transport:
            from scenarios.transport.actions import run_transport
            # Apply the floating-base policy's crouched joint/root defaults.
            # gym.make initializes handles but does not perform an episode reset.
            env.reset()
            robot = env.scene["robot"]
            robot.write_joint_state_to_sim(robot.data.default_joint_pos, robot.data.default_joint_vel)
            env.sim.forward()
            env.scene.update(0.0)
            create_object_staging_joint(env)
            run_transport(env, args_cli, ScriptedPickPlace, simulation_app)
        else:
            if args_cli.record_dir or args_cli.sensor_dashboard:
                from visualization.isaac_scene_recorder import IsaacSceneRecorder
                recorder = IsaacSceneRecorder(env, args_cli.record_dir, scenario="原固定底座双手抓放",
                                              port=args_cli.dashboard_port,
                                              destination=args_cli.drop_position)
            run_demo(env, recorder)
    finally:
        try:
            if recorder is not None:
                recorder.close()
        finally:
            env.close()


if __name__ == "__main__":
    try:
        main()
    except Exception:
        if args_cli.transport:
            import sys
            import traceback
            traceback.print_exc()
            # Kit intercepts sys.exit to preserve this code during fast shutdown.
            sys.exit(1)
        raise
    finally:
        simulation_app.close()
