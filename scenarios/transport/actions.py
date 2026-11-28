"""Run the walking, grasping, sensing and placement action sequence."""
from pathlib import Path
import math
import time

import cv2
import torch
from isaaclab.utils.math import quat_apply_inverse, quat_mul

from controllers.policy_controller import GaitPolicyAdapter
from controllers.gait_policy import waypoint_command
from sensors.lidar import TransportLidar
from visualization.dashboard import TransportDashboard, TelemetryLog
from scenarios.registry import ROOT


def run_transport(env, args, grasp_base, app):
    class Transport(grasp_base):
        def __init__(self):
            super().__init__(env, "left", kinematic_tracking=False)
            if self.robot.is_fixed_base:
                raise RuntimeError("Transport requires the floating-base G1 asset")
            model = Path(args.model_path)
            if not model.is_absolute():
                model = ROOT / model
            self.walker = GaitPolicyAdapter(self.robot, model)
            self.command = [0.0, 0.0, 0.0, 0.8]
            self.manipulation_anchor = None
            self.phase, self.message = "INITIALIZING", ""
            self.machine = None
            self.count = 0
            self.destination = [0.65, 0.18 - args.transport_distance, 0.896]
            self.previous_velocity = None
            self.acceleration = torch.zeros((1, 3), device=self.device)
            self.log = TelemetryLog(args.telemetry_file)
            self.dashboard = None
            try:
                self.dashboard = TransportDashboard(None if args.no_dashboard else args.dashboard_port)
            except Exception:
                self.log.close()
                raise
            self.start_wall = time.monotonic()
            self.images = {}
            self.recording = None
            self.lidar = TransportLidar()
            self.last_snapshot = None
            self.lock_current_orientation()
            self.gripper_target = self.open_gripper
            # D006 approaches with the resting arm and reaches for the part
            # directly after docking, without a separate startup arm lift.
            # Other transport demos retain their validated approach posture.
            if args.design_id != 'D006':
                self.full_joint_target[:, self.arm_joint_ids] = 0.0
            # Only set targets: the floating base and arms remain fully dynamic.
            right_ids, _ = self.robot.find_joints(["right_hand_Joint1_1", "right_hand_Joint2_1"])
            self.full_joint_target[:, right_ids] = self.open_gripper

        def set_phase(self, phase):
            self.phase = phase
            print(f"[transport] {self.count * self.dt:.2f}s {phase}", flush=True)
            self.publish()

        def contact_forces(self):
            return tuple(sum(float(torch.linalg.vector_norm(sensor.data.force_matrix_w, dim=-1).sum())
                             for sensor in finger if sensor.data.force_matrix_w is not None)
                         for finger in self.contact_sensors)

        def publish(self, images=False):
            data = self.robot.data
            values = lambda t: t.detach().cpu().reshape(-1).tolist()
            if images:
                for name in ("front_camera", "left_wrist_camera", "right_wrist_camera"):
                    if name in self.scene.sensors:
                        try:
                            rgb = self.scene[name].data.output.get("rgb")
                        except Exception as exc:
                            raise RuntimeError(
                                f"{name}: camera read failed. Check NVIDIA driver / RTX renderer initialization; "
                                "omit --enable_cameras for the numeric-only dashboard."
                            ) from exc
                        if rgb is not None and rgb.numel():
                            frame = rgb[0, ..., :3].detach().cpu().numpy()
                            ok, encoded = cv2.imencode(".jpg", cv2.cvtColor(frame, cv2.COLOR_RGB2BGR),
                                                      [cv2.IMWRITE_JPEG_QUALITY, 75])
                            if ok:
                                self.images[name] = encoded.tobytes()
            position = values(data.root_pos_w)
            contacts = self.scene["contact_forces"]
            feet = {name: values(contacts.data.net_forces_w[0, index])
                    for index, name in enumerate(contacts.body_names) if "ankle_roll" in name}
            snapshot = dict(
                phase=self.phase, message=self.message, time=round(self.count * self.dt, 3),
                scenario=f"G1 · {args.design_id or '抓取搬运'}", object_available=True,
                grasp_available=True,
                robot_position=position, quaternion=values(data.root_quat_w),
                gyro=values(data.root_ang_vel_b), acceleration=values(self.acceleration),
                object_position=values(self.object_position_w()), destination=self.destination,
                fingertip_center=values(self.finger_center_w()),
                grasp_geometry=list(self.grasp_geometry()),
                distance=math.dist(position[:2], self.destination[:2]),
                forces=list(self.contact_forces()), gripper=values(data.joint_pos[:, self.gripper_joint_ids]),
                attached=self.object_attached, command=list(self.command), cameras=list(self.images),
                foot_forces=feet,
                scenario_state=self.machine.current_state.value if self.machine else self.phase,
                lidar=self.lidar.sample(self.count * self.dt, position, values(data.root_quat_w)),
                joints=dict(names=list(data.joint_names), q=values(data.joint_pos),
                            dq=values(data.joint_vel), tau=values(data.applied_torque)),
                vla=dict(language_instruction=(self.machine.language_instruction if self.machine else
                    'Pick up the workpiece and carry it to the destination table.'),
                    image_streams=list(self.images), base_state=position + values(data.root_quat_w),
                    object_state=values(self.object_position_w()),
                    action_joint_target=values(self.full_joint_target),
                    reward=math.exp(-4.0 * math.dist(values(self.object_position_w()), self.destination)),
                    success=self.machine.is_success() if self.machine else self.phase == 'DONE'),
            )
            self.dashboard.publish(snapshot, dict(self.images))
            self.log.write(snapshot)
            self.last_snapshot = snapshot
            if images and self.recording:
                rgb = self.scene['recording_camera'].data.output['rgb'][0, ..., :3]
                self.recording.capture(rgb.detach().cpu().numpy(), snapshot)

        def step(self, target_ee_position_w=None):
            if not app.is_running():
                raise KeyboardInterrupt("Simulation window closed")
            if self.count * self.dt >= args.max_seconds:
                raise RuntimeError(f"Simulation timeout ({args.max_seconds}s) in {self.phase}")
            data = self.robot.data
            if not torch.isfinite(data.root_state_w).all() or not torch.isfinite(data.joint_pos).all():
                raise RuntimeError("Non-finite robot state")
            if data.root_pos_w[0, 2] < 0.50 or data.projected_gravity_b[0, 2] > -0.65:
                raise RuntimeError("Robot lost balance; transport stopped")
            if self.object_attached and torch.linalg.vector_norm(self.object_position_w() - self.ee_position_w()) > 0.45:
                raise RuntimeError("Object moved outside the grasp envelope")
            if target_ee_position_w is not None:
                if self.manipulation_anchor is not None:
                    self.command, _ = waypoint_command(
                        data.root_pos_w[0].tolist(), data.root_quat_w[0].tolist(),
                        self.manipulation_anchor, max_speed=0.25, gain=1.5)
                # Floating-base Jacobians have six root DOF columns before joints.
                columns = self.arm_joint_ids_t + 6
                jacobian = self.robot.root_physx_view.get_jacobians()[:, self.ee_body_id, :, columns]
                q = data.joint_pos[:, self.arm_joint_ids]
                orientation = self.target_ee_quat_w
                self.ik.set_command(torch.cat((target_ee_position_w, orientation), dim=-1))
                result = self.ik.compute(self.ee_position_w(), data.body_quat_w[:, self.ee_body_id], jacobian, q)
                # A tiny error relative to measured q caps PD effort below the
                # torque needed to lift the arm against gravity.
                result = q + (result - q).clamp(-0.12, 0.12)
                self.full_joint_target[:, self.arm_joint_ids] = result
            self.full_joint_target[:, self.gripper_joint_ids] = self.gripper_target
            if self.count % 4 == 0:
                self.walker.apply(self.full_joint_target, self.command)
            limits = data.soft_joint_pos_limits
            self.full_joint_target.copy_(torch.maximum(torch.minimum(self.full_joint_target, limits[..., 1]), limits[..., 0]))
            if not torch.isfinite(self.full_joint_target).all():
                raise RuntimeError("Non-finite joint command")
            self.robot.set_joint_position_target(self.full_joint_target)
            self.scene.write_data_to_sim()
            self.sim.step(render=False)
            self.scene.update(self.dt)
            self.count += 1
            velocity = data.root_lin_vel_w.clone()
            acceleration_w = torch.zeros_like(velocity) if self.previous_velocity is None else (velocity - self.previous_velocity) / self.dt
            acceleration_w[:, 2] += 9.81
            self.acceleration = quat_apply_inverse(data.root_quat_w, acceleration_w)
            self.previous_velocity = velocity
            if self.count % 4 == 0:
                self.sim.render()
            if self.count % 20 == 0:
                self.publish(images=args.enable_cameras)
            # Run at approximately real time so the viewer remains readable.
            remaining = self.count * self.dt - (time.monotonic() - self.start_wall)
            if remaining > 0 and not args.fast:
                time.sleep(min(remaining, self.dt))

        def stand(self, seconds):
            self.command = [0.0, 0.0, 0.0, 0.8]
            for _ in range(max(1, int(seconds / self.dt))):
                self.step()

        def walk_to(self, target, phase, speed=0.18):
            self.set_phase(phase)
            begin = self.count
            stable = 0
            while True:
                self.command, distance = waypoint_command(
                    self.robot.data.root_pos_w[0].tolist(), self.robot.data.root_quat_w[0].tolist(), target, speed,
                    gain=2.5,
                    heading=-math.pi / 2 if phase == "TRANSPORT" else 0.0)
                self.command[3] = 0.72
                # The gait oscillates laterally. Require a short arrival window,
                # then let the zero-velocity policy settle before manipulating.
                tolerance = 0.08 if phase in ("APPROACH", "DOCK") else 0.13
                stable = stable + 1 if distance < tolerance else 0
                if stable >= 4:
                    break
                if (self.count - begin) * self.dt > 40:
                    raise RuntimeError(f"Waypoint timeout in {phase}; remaining {distance:.3f} m")
                self.step()
            self.stand(1.5)
            self.manipulation_anchor = self.robot.data.root_pos_w[0, :2].tolist()

        def face_heading(self, heading):
            self.set_phase("TURN")
            for _ in range(int(20.0 / self.dt)):
                w, x, y, z = self.robot.data.root_quat_w[0].tolist()
                yaw = math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
                error = math.atan2(math.sin(heading - yaw), math.cos(heading - yaw))
                if abs(error) < 0.10:
                    self.stand(0.8)
                    return
                # The bundled gait settles into a standing equilibrium for
                # very small yaw commands; keep a turn command until arrival.
                yaw_rate = math.copysign(min(1.2, max(0.9, 2.0 * abs(error))), error)
                self.command = [0.0, 0.0, yaw_rate, 0.72]
                self.step()
            raise RuntimeError("Turn timeout: heading did not converge")

        def carry_posture(self):
            """Use a simple, raised carrying posture compatible with the gait."""
            self.set_phase("CARRY")
            self.command = [0.0, 0.0, 0.0, 0.8]
            start = self.full_joint_target[:, self.arm_joint_ids].clone()
            target = torch.zeros_like(start)
            target[:, 0] = -0.35  # shoulder pitch lifts the rod clear of table edges
            target[:, 5] = 0.35   # wrist pitch keeps the rod approximately upright
            for index in range(int(2.0 / self.dt)):
                alpha = min(1.0, (index + 1) * self.dt / 2.0)
                alpha = alpha * alpha * (3.0 - 2.0 * alpha)
                self.full_joint_target[:, self.arm_joint_ids] = start + (target - start) * alpha
                self.step()
            self.stand(1.0)

        def withdraw(self):
            """Fold the open arm back without crossing an IK elbow singularity."""
            self.set_phase("WITHDRAW")
            self.command = [0.0, 0.0, 0.0, 0.8]
            start = self.robot.data.joint_pos[:, self.arm_joint_ids].clone()
            target = self.robot.data.default_joint_pos[:, self.arm_joint_ids]
            for index in range(int(3.0 / self.dt)):
                alpha = min(1.0, (index + 1) * self.dt / 3.0)
                alpha = alpha * alpha * (3.0 - 2.0 * alpha)
                self.full_joint_target[:, self.arm_joint_ids] = start + (target - start) * alpha
                self.step()

        def reach(self, target, phase, seconds=3.0):
            self.set_phase(phase)
            self.command = [0.0, 0.0, 0.0, 0.8]
            self.move_finger_center_to(phase, target, seconds)
            target = torch.as_tensor(target, device=self.device).reshape(1, 3)
            # Let the arm and balancing controller converge together after the
            # path finishes; waypoint duration alone is not an arrival signal.
            for _ in range(int(3.0 / self.dt)):
                error = torch.linalg.vector_norm(self.finger_center_w() - target).item()
                if error < 0.025:
                    break
                self.step(self.ee_position_w() + target - self.finger_center_w())
            error = torch.linalg.vector_norm(self.finger_center_w() - target).item()
            if error > 0.045:
                raise RuntimeError(f"{phase}: fingertip tracking error {error:.3f} m exceeds 0.045 m; center={self.finger_center_w()[0].tolist()}")

        def grasp(self):
            self.set_phase("GRASP")
            start = self.robot.data.joint_pos[:, self.gripper_joint_ids].clone()
            steps = int(4.0 / self.dt)
            contacts = 0
            for index in range(steps):
                alpha = min(1.0, (index + 1) * self.dt / 1.5)
                self.gripper_target = start + (self.closed_gripper - start) * alpha
                target = self.ee_position_w() + self.object_position_w() - self.finger_center_w()
                self.step(target)
                force = self.contact_forces()
                gap, radial, axial, mean_q = self.grasp_geometry()
                valid = min(force) >= 0.10 and gap <= 0.06 and radial <= 0.04 and axial <= 0.16 and mean_q >= -0.002
                contacts = contacts + 1 if valid else 0
                if contacts >= 3:
                    self.attach_object_after_contact()
                    self.gripper_target = self.closed_gripper
                    return
            raise RuntimeError("Grasp failed: no stable two-finger contact with valid pinch geometry")

        def run(self):
            self.set_phase("SETTLE")
            self.stand(2.0)
            if args.design_id == 'D003':
                self.set_phase('SQUAT')
                self.command = [0.0, 0.0, 0.0, 0.72]
                for _ in range(int(.6 / self.dt)):
                    self.step()
                self.stand(.6)
            self.walk_to((0.25, 0.0), "APPROACH", 0.35)
            self.set_phase("ALIGN")
            self.stand(1.0)
            self.lock_current_orientation()
            clearance = self.finger_center_w().clone()
            clearance[:, 2] = 1.16
            self.reach(clearance, "REACH", 2.0)
            pregrasp = self.object_position_w().clone()
            pregrasp[:, 0] -= 0.15
            above = pregrasp.clone()
            above[:, 2] = 1.16
            self.reach(above, "REACH", 2.0)
            self.reach(pregrasp, "REACH", 2.0)
            self.reach(self.object_position_w().clone(), "REACH")
            self.grasp()
            self.reach(self.finger_center_w() + torch.tensor([[0.0, 0.0, 0.18]], device=self.device), "LIFT")
            # During walking, hold the arm joint targets relative to the body.
            self.walk_to((-0.25, 0.0), "RETREAT", 0.30)
            self.carry_posture()
            self.face_heading(-math.pi / 2)
            self.walk_to((-0.25, -args.transport_distance), "TRANSPORT", 0.30)
            self.face_heading(0.0)
            self.walk_to((0.25, -args.transport_distance), "DOCK", 0.35)
            destination = torch.tensor([self.destination], dtype=torch.float32, device=self.device)
            offset = destination - self.object_position_w()
            self.reach(self.finger_center_w() + offset + torch.tensor([[0.0, 0.0, 0.12]], device=self.device), "PLACE")
            self.reach(self.finger_center_w() + destination - self.object_position_w(), "PLACE", 2.0)
            self.set_phase("RELEASE")
            self.release_object()
            self.gripper_target = self.open_gripper
            self.hold("open gripper", 0.8)
            self.withdraw()
            self.stand(2.0)
            obj = self.object_position_w()[0].tolist()
            # Table bounds include cylinder radius; object must rest on the table.
            if not (0.52 < obj[0] < 1.18 and abs(obj[1] - self.destination[1]) < 0.28 and 0.73 < obj[2] < 0.96):
                raise RuntimeError(f"Placement failed: object is outside destination table bounds: {obj}")
            if torch.linalg.vector_norm(self.object.data.root_lin_vel_w).item() > 0.10:
                raise RuntimeError("Placement failed: object has not settled")
            self.set_phase("DONE")
            self.stand(args.hold_seconds)

        def run_machine(self):
            """Load with one grasp; optionally complete the two-grasp unload cycle."""
            from scenarios.transport.machine_loading import MachineLoadingState as S, MachineLoadingStateMachine
            from controllers.wholebody_controller import ScriptedWholebodyController

            source_y = .18
            machine_y = source_y - args.transport_distance
            output_y = machine_y - args.transport_distance
            self.machine = MachineLoadingStateMachine(source_y, machine_y, output_y,
                                                     load_only=not args.full_cycle)
            control = ScriptedWholebodyController(self)

            def mark(state, **evidence):
                self.machine.step(dict(completed_state=state, attached=self.object_attached, **evidence))
                self.set_phase(state.value)

            def pickup(y):
                # Approach at the workpiece height instead of raising the hand
                # to a separate overhead waypoint before every pickup.
                # The resting wrist points down. Rotate toward the Dex1
                # upright pinch orientation while reaching, rather than locking
                # that resting orientation and driving the palm into the table.
                pinch_rotation = torch.tensor([[-math.sqrt(.5), 0., 0., math.sqrt(.5)]],
                                              dtype=torch.float32, device=self.device)
                self.target_ee_quat_w = quat_mul(self.robot.data.root_quat_w, pinch_rotation)
                pregrasp = self.object_position_w().clone()
                pregrasp[:, 0] -= .05
                control.reach(pregrasp, 'REACH')
                control.reach(self.object_position_w().clone(), 'REACH')

            def place(y):
                self.destination = [.65, y, .896]
                destination = torch.tensor([self.destination], dtype=torch.float32, device=self.device)
                offset = destination - self.object_position_w()
                control.reach(self.finger_center_w() + offset +
                              torch.tensor([[0., 0., .12]], device=self.device), 'PLACE')
                control.reach(self.finger_center_w() + destination - self.object_position_w(), 'PLACE')

            def verify_at(y):
                obj = self.object_position_w()[0].tolist()
                speed = torch.linalg.vector_norm(self.object.data.root_lin_vel_w).item()
                if not (.52 < obj[0] < 1.18 and abs(obj[1] - y) < .20 and .73 < obj[2] < .96
                        and speed < .10 and not self.object_attached):
                    raise RuntimeError(f'Workpiece did not settle at station y={y}: pos={obj}, speed={speed:.3f}')

            self.set_phase(S.RESET.value)
            control.stand(2.0)
            mark(S.APPROACH_RAW_BIN)
            control.navigate((.25, 0.), S.APPROACH_RAW_BIN.value)
            mark(S.ALIGN_RAW_BIN)
            control.stand(1.)
            mark(S.REACH_RAW_PART)
            pickup(source_y)
            mark(S.GRASP_RAW_PART)
            control.grasp()
            mark(S.LIFT_RAW_PART)
            control.reach(self.finger_center_w() + torch.tensor([[0., 0., .18]], device=self.device), 'LIFT')
            mark(S.RETREAT_RAW_BIN)
            control.navigate((-.25, 0.), S.RETREAT_RAW_BIN.value)
            self.carry_posture()
            self.face_heading(-math.pi / 2)
            mark(S.NAVIGATE_TO_MACHINE)
            control.navigate((-.25, -args.transport_distance), S.NAVIGATE_TO_MACHINE.value)
            self.face_heading(0.)
            mark(S.ALIGN_MACHINE)
            control.navigate((.25, -args.transport_distance), S.ALIGN_MACHINE.value)
            mark(S.INSERT_WORKPIECE)
            place(machine_y)
            mark(S.RELEASE_WORKPIECE)
            control.release()
            mark(S.RETREAT_MACHINE)
            self.withdraw()
            control.stand(2.)
            verify_at(machine_y)
            mark(S.MACHINE_PROCESSING, part_in_machine=True)
            control.stand(2.)
            if not args.full_cycle:
                verify_at(machine_y)
                mark(S.SUCCESS, part_in_machine=True)
                control.stand(args.hold_seconds)
                return
            mark(S.APPROACH_MACHINE)
            control.navigate((.25, machine_y), S.APPROACH_MACHINE.value)
            # The first cycle's safe withdrawn pose has a bent elbow and low
            # fingertips. Return to the proven above-table pick posture before
            # asking IK to raise the hand; otherwise the arm can destabilize G1.
            start = self.robot.data.joint_pos[:, self.arm_joint_ids].clone()
            target = torch.zeros_like(start)
            self.command = [0.0, 0.0, 0.0, 0.8]
            for index in range(int(3.0 / self.dt)):
                alpha = min(1.0, (index + 1) * self.dt / 3.0)
                alpha = alpha * alpha * (3.0 - 2.0 * alpha)
                self.full_joint_target[:, self.arm_joint_ids] = start + (target - start) * alpha
                self.step()
            control.stand(.5)
            mark(S.GRASP_FINISHED_PART)
            pickup(machine_y)
            control.grasp()
            mark(S.REMOVE_FINISHED_PART)
            control.reach(self.finger_center_w() + torch.tensor([[0., 0., .18]], device=self.device), 'LIFT')
            control.navigate((-.25, machine_y), 'RETREAT')
            self.carry_posture()
            self.face_heading(-math.pi / 2)
            mark(S.NAVIGATE_TO_FINISHED_BIN)
            control.navigate((-.25, output_y), S.NAVIGATE_TO_FINISHED_BIN.value)
            self.face_heading(0.)
            control.navigate((.25, output_y), 'DOCK')
            mark(S.PLACE_FINISHED_PART)
            place(output_y)
            mark(S.RETREAT)
            control.release()
            # Clear the gripper from the upright part before folding the arm.
            # A direct joint-space withdrawal can sweep the fingertip across
            # the part and knock it off the output table after a good release.
            self.reach(self.finger_center_w() +
                       torch.tensor([[-.18, 0., .08]], device=self.device), 'CLEAR', 2.0)
            self.withdraw()
            control.stand(2.)
            verify_at(output_y)
            mark(S.SUCCESS, part_in_finished_bin=True)
            control.stand(args.hold_seconds)

        def preview(self):
            """D004/D005 first-stage environment validation, no false success."""
            self.set_phase('SCENE_READY')
            self.stand(min(args.hold_seconds, 10.0))

    demo = Transport()
    try:
        with torch.inference_mode():
            if args.record_dir:
                from visualization.recording import TransportRecording
                camera = demo.scene['recording_camera']
                camera.set_world_poses_from_view(
                    eyes=torch.tensor([[3.6, 3.0, 2.4] if args.design_id == 'D006'
                                       else [3.1, 2.8, 2.1]], device=demo.device),
                    targets=torch.tensor([[0.15, -args.transport_distance if args.design_id == 'D006'
                                           else -args.transport_distance / 2, 0.8]], device=demo.device))
                demo.recording = TransportRecording(args.record_dir, args.dashboard_port)
                # Browser startup should not consume the real-time pacing budget.
                demo.start_wall = time.monotonic()
            if args.design_id == 'D006':
                demo.run_machine()
            elif args.design_id in ('D004', 'D005') and args.preview_only:
                demo.preview()
            else:
                demo.run()
    except KeyboardInterrupt:
        demo.phase, demo.message = "STOPPED", "Simulation stopped by user"
        demo.publish()
    except Exception as exc:
        demo.phase, demo.message = "FAILED", str(exc)
        if demo.machine is not None and not demo.machine.is_failure():
            demo.machine.fail(str(exc))
        demo.command = [0.0, 0.0, 0.0, 0.8]
        # Retain the last valid sample if the failure itself is a non-finite state.
        if demo.last_snapshot is not None:
            snapshot = dict(demo.last_snapshot, phase="FAILED", message=str(exc),
                            scenario_state=demo.machine.current_state.value if demo.machine else "FAILED")
            demo.dashboard.publish(snapshot)
            demo.log.write(snapshot)
        print(f"[transport] FAILED: {exc}", flush=True)
        if not args.no_dashboard and not args.fast:
            # Allow browser polling to receive the terminal status before close.
            time.sleep(2.0)
        raise
    finally:
        try:
            if demo.recording:
                demo.recording.close(demo.phase)
        finally:
            demo.dashboard.close()
            demo.log.close()
