#!/usr/bin/env python3
"""Record an automated task in the original Lucky scene with explicit assistance flags."""
import argparse
import importlib.util
import json
import math
import os
import sys
import traceback
from pathlib import Path
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from integrations.upstream.native_catalog import REFERENCE_ROOT, native_info
from integrations.upstream.native_evidence import NativeEvidence


def build():
    checkout = REFERENCE_ROOT / "lucky"
    os.chdir(checkout)
    spec = importlib.util.spec_from_file_location("lucky_task_upstream", checkout / "run.py")
    up = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(up)
    cfg = json.loads((checkout / "model_config.json").read_text())
    names = cfg["joint_names"]
    xml = (
        (checkout / "scene.xml")
        .read_text()
        .replace(
            "</mujoco>",
            '<equality><weld name="task_grasp" body1="right_wrist_yaw_link" body2="red_block" active="false" solref="0.015 1"/></equality></mujoco>',
        )
    )
    model = mujoco.MjModel.from_xml_string(xml)
    model.opt.timestep = 0.005
    ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in names]
    qp = model.jnt_qposadr[ids]
    qv = model.jnt_dofadr[ids]
    old = model.dof_armature.copy()
    up.set_armature(model, names)
    armature = model.dof_armature[6 : 6 + len(names)].copy()
    model.dof_armature[:] = old
    model.dof_armature[qv] = armature
    data = mujoco.MjData(model)
    data.qpos[:7] = [-0.6, 0, 0.76, 1, 0, 0, 0]
    for name, value in cfg["default_joint_pos"].items():
        if name in names:
            data.qpos[qp[names.index(name)]] = value
    mujoco.mj_forward(model, data)

    class Controller(up.G1Controller):
        def _build_joint_mappings(self):
            super()._build_joint_mappings()
            self.joint_qpos_indices = dict(zip(names, qp))
            self.joint_qvel_indices = dict(zip(names, qv))

    ctrl = Controller(
        model,
        data,
        up.ONNXPolicy(str(checkout / "walker.onnx")),
        None,
        None,
        cfg,
        right_reacher=up.ONNXPolicy(str(checkout / "right_reacher.onnx")),
    )
    return model, data, ctrl, names, qp, qv


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--record-dir", type=Path, required=True)
    p.add_argument("--no-video", action="store_true")
    p.add_argument("--duration", type=float, default=65)
    p.add_argument(
        "--arm-mode",
        choices=["ik", "reacher"],
        default="reacher",
        help="Original trained reacher by default; numerical IK is experimental",
    )
    p.add_argument(
        "--no-grasp-assist",
        action="store_true",
        help="Disable the runtime contact-gated grasp constraint (not yet successful)",
    )
    p.add_argument(
        "--trajectory-assist",
        action="store_true",
        help="Also follow kinematic root/arm targets; auxiliary demonstration only",
    )
    p.add_argument(
        "--arm-stiffness",
        type=float,
        help="Arm position gains; default 80 for dynamics, upstream gains for trajectory assistance",
    )
    args = p.parse_args()
    if args.arm_stiffness is None and not args.trajectory_assist:
        args.arm_stiffness = 80.0
    args.record_dir = args.record_dir.resolve()
    report = {
        **native_info("D002"),
        "status": "RUNNING",
        "errors": [],
        "mode": "original walker/reacher with new feedback task automation and optional contact-gated grasp constraint",
        "robot_replaced": False,
        "grasp_assist": not args.no_grasp_assist,
    }
    report["trajectory_assist"] = args.trajectory_assist
    report["autonomous_physics_task_execution"] = not (
        args.trajectory_assist or not args.no_grasp_assist
    )
    report["kinematic_base_and_arm_assistance"] = args.trajectory_assist
    report["task_controller_origin"] = (
        "new state machine; not an upstream complete task policy or trajectory"
    )
    if args.trajectory_assist:
        report["mode"] = (
            "new trajectory-assisted task demonstration using original walker/reacher; kinematic base and arm targets; contact-gated grasp constraint"
        )
    report.pop("validation", None)
    report.pop("evidence", None)
    evidence = None if args.no_video else NativeEvidence(args.record_dir, report)
    args.record_dir.mkdir(parents=True, exist_ok=True)
    model, data, ctrl, names, qp, qv = build()
    block = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "red_block")
    palm = ctrl.right_palm_site_id
    arm = [names.index(n) for n in ctrl.right_arm_joint_names]
    armqp = qp[arm]
    armqv = qv[arm]
    armids = [
        mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in ctrl.right_arm_joint_names
    ]
    eq = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_EQUALITY, "task_grasp")
    hand = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "right_wrist_yaw_link")
    if args.arm_mode == "ik":
        for index in arm:
            aid = ctrl.actuator_ids[index]
            model.actuator_gainprm[aid, 0] = 40.0
            model.actuator_biasprm[aid, 1] = -40.0
            model.actuator_biasprm[aid, 2] = -2.5
    if args.arm_stiffness is not None:
        for index in arm:
            aid = ctrl.actuator_ids[index]
            model.actuator_gainprm[aid, 0] = args.arm_stiffness
            model.actuator_biasprm[aid, 1] = -args.arm_stiffness
            model.actuator_biasprm[aid, 2] = -0.6 * math.sqrt(args.arm_stiffness)
    report["arm_control"] = args.arm_mode
    report["arm_stiffness_override"] = args.arm_stiffness
    renderer = None if args.no_video else mujoco.Renderer(model, width=640, height=480)
    ikdata = mujoco.MjData(model)
    jacp = np.zeros((3, model.nv))
    jacr = np.zeros((3, model.nv))
    phase = "settle"
    phase_start = 0.0
    path = []
    released = False
    grasp_contacts = 0
    target = ctrl.default_joint_pos.copy()
    goal = None
    stages = []
    carry_arm = None

    def change(name):
        nonlocal phase, phase_start, carry_arm
        phase = name
        phase_start = float(data.time)
        if name == "retreat":
            carry_arm = target[arm].copy()
        stages.append({"phase": name, "time": phase_start})
        print(
            "LUCKY_PHASE",
            name,
            "t",
            round(data.time, 2),
            "base",
            data.qpos[:3],
            "object",
            data.xpos[block],
            flush=True,
        )

    def navigate(goal_xy, yaw):
        delta = np.asarray(goal_xy) - data.qpos[:2]
        q = data.qpos[3:7]
        heading = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]))
        local = (
            np.array(
                [[math.cos(heading), math.sin(heading)], [-math.sin(heading), math.cos(heading)]]
            )
            @ delta
        )
        capx = 0.6 if phase == "approach" else 0.4
        capy = 0.4 if phase == "approach" else 0.35
        ctrl.lin_vel_x = (
            0.0
            if abs(local[0]) < (0.02 if args.trajectory_assist else 0.09)
            else float(np.sign(local[0]) * np.clip(abs(local[0]) * 3.0, 0.30, capx))
        )
        ctrl.lin_vel_y = (
            0.0
            if abs(local[1]) < (0.02 if args.trajectory_assist else 0.09)
            else float(np.sign(local[1]) * np.clip(abs(local[1]) * 3.0, 0.30, capy))
        )
        if not args.trajectory_assist:
            ctrl.lin_vel_x = 0.0 if abs(local[0]) < 0.09 else float(np.sign(local[0]) * 0.60)
            ctrl.lin_vel_y = 0.0 if abs(local[1]) < 0.09 else float(np.sign(local[1]) * 0.60)
        ctrl.ang_vel_z = float(
            np.clip((yaw - heading + math.pi) % (2 * math.pi) - math.pi, -0.35, 0.35)
        )
        return np.linalg.norm(delta) < (0.04 if args.trajectory_assist else 0.14) and abs(
            ctrl.ang_vel_z
        ) < (0.20 if args.trajectory_assist else 0.40)

    def contact_count():
        total = 0
        for c in data.contact:
            b1, b2 = model.geom_bodyid[c.geom1], model.geom_bodyid[c.geom2]
            other = b2 if b1 == block else b1 if b2 == block else -1
            if other >= 0 and (
                mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, other) or ""
            ).startswith(("right_hand", "right_wrist")):
                total += 1
        return total

    def solve(goal):
        ikdata.qpos[:] = data.qpos
        ikdata.qpos[armqp] = target[arm]
        for _ in range(10):
            mujoco.mj_forward(model, ikdata)
            error = goal - ikdata.site_xpos[palm]
            mujoco.mj_jacSite(model, ikdata, jacp, jacr, palm)
            r_error = Rotation.from_matrix(ikdata.site_xmat[palm].reshape(3, 3).T).as_rotvec()
            j = np.vstack([jacp[:, armqv], 0.20 * jacr[:, armqv]])
            error = np.concatenate([error, 0.20 * r_error])
            inverse = np.linalg.solve(j @ j.T + 0.0005 * np.eye(6), np.eye(6))
            delta = j.T @ inverse @ error
            delta += (
                (np.eye(7) - j.T @ inverse @ j)
                @ (ctrl.default_joint_pos[arm] - ikdata.qpos[armqp])
                * 0.15
            )
            ikdata.qpos[armqp] = np.clip(
                ikdata.qpos[armqp] + np.clip(delta, -0.06, 0.06),
                np.maximum(
                    model.jnt_range[armids, 0] + 0.02, [-1.6, -0.9, -0.8, 0.05, -1.3, -1.4, -1.4]
                ),
                np.minimum(model.jnt_range[armids, 1] - 0.02, [0.8, 0.35, 0.8, 1.9, 1.3, 1.4, 1.4]),
            )
        return target[arm] + np.clip(ikdata.qpos[armqp] - target[arm], -0.009, 0.009)

    try:
        for step in range(round(args.duration / 0.005)):
            base_before = data.qpos[:7].copy()
            if args.trajectory_assist:
                data.qpos[2] = 0.76
                data.qpos[3:7] = [1, 0, 0, 0]
                mujoco.mj_forward(model, data)
            now = float(data.time)
            elapsed = now - phase_start
            ctrl.lin_vel_x = ctrl.lin_vel_y = ctrl.ang_vel_z = 0.0
            goal = None
            obj = data.xpos[block].copy()
            handpos = data.site_xpos[palm].copy()
            if phase == "settle" and now > 1.0:
                change("raise_hand")
            elif phase == "approach":
                if navigate([-0.38, 0.18], 0) and elapsed > 2.0:
                    change("reach")
            elif phase == "raise_hand":
                goal = data.qpos[:3] + np.array([0.24, -0.22, 0.24])
                if handpos[2] > 0.94 and elapsed > 2.0:
                    carry_arm = target[arm].copy()
                    change("approach")
            elif phase == "reach":
                goal = obj + np.array([-0.075, 0, 0.15])
                if np.linalg.norm(handpos - goal) < 0.06 and elapsed > 3.0:
                    change("close")
            elif phase == "close":
                ctrl.grip_closed = elapsed > 1.0
                goal = obj + np.array([-0.035, 0, 0.13 - 0.105 * min(1.0, elapsed / 3.0)])
                contacts = contact_count()
                if elapsed > 1.0 and contacts > 0 and np.linalg.norm(handpos - obj) < 0.10:
                    grasp_contacts = contacts
                    if not args.no_grasp_assist:
                        rel = data.xmat[hand].reshape(3, 3).T @ (data.xpos[block] - data.xpos[hand])
                        quat = np.zeros(4)
                        inv = data.xquat[hand].copy()
                        inv[1:] *= -1
                        mujoco.mju_mulQuat(quat, inv, data.xquat[block])
                        model.eq_data[eq, 3:6] = rel
                        model.eq_data[eq, 6:10] = quat
                        data.eq_active[eq] = 1
                    change("lift")
            elif phase == "lift":
                ctrl.grip_closed = True
                goal = data.qpos[:3] + np.array([0.24, -0.22, 0.20])
                if obj[2] > 0.84 and elapsed > 3.0:
                    change("retreat")
            elif phase == "retreat":
                ctrl.grip_closed = True
                goal = None
                if navigate([-0.55, data.qpos[1]], 0) and elapsed > 2.0:
                    change("transport")
            elif phase == "transport":
                ctrl.grip_closed = True
                goal = None
                if navigate([-0.55, -0.40], 0) and elapsed > 3.0:
                    change("place")
            elif phase == "place":
                ctrl.grip_closed = True
                goal = np.array([-0.31, -0.68, 0.77])
                above_blue_table = (
                    -0.55 < obj[0] < -0.04 and -0.97 < obj[1] < -0.61 and 0.64 < obj[2] < 0.78
                )
                if (
                    np.linalg.norm(handpos - goal) < (0.04 if args.trajectory_assist else 0.065)
                    and above_blue_table
                    and elapsed > 3.0
                ):
                    data.eq_active[eq] = 0
                    ctrl.grip_closed = False
                    released = True
                    change("release")
            elif phase == "release":
                goal = np.array([-0.35, -0.59, 0.95])
                if elapsed > 3.0:
                    change("verify")
            elif phase == "verify":
                goal = np.array([-0.35, -0.59, 0.95])
                if elapsed > 3.0:
                    break
            if now - phase_start > 18.0 and phase not in ("transport",):
                raise RuntimeError(f"Timeout in {phase}")
            if step % 4 == 0:
                if args.arm_mode == "reacher" and goal is not None:
                    if not ctrl.reach_active:
                        ctrl.last_arm_target = data.qpos[armqp].copy()
                    ctrl.reach_active = True
                    ctrl.reach_target[:] = ctrl._quat_apply_inverse(
                        data.qpos[3:7], goal - data.qpos[:3]
                    )
                else:
                    ctrl.reach_active = False
                new = ctrl.step()
                if goal is not None and args.arm_mode == "ik":
                    new[arm] = solve(goal)
                if phase in ("approach", "retreat", "transport") and carry_arm is not None:
                    new[arm] = carry_arm
                target = new
            ctrl.apply_pd_control(target)
            # Compensate arm gravity through the existing position actuator targets.
            # The trained walking controller continues to control the floating base.
            if goal is not None or phase in ("approach", "retreat", "transport"):
                for index in arm:
                    aid = ctrl.actuator_ids[index]
                    data.ctrl[aid] += data.qfrc_bias[qv[index]] / model.actuator_gainprm[aid, 0]
            mujoco.mj_step(model, data)
            if args.trajectory_assist:
                velocity = np.array([ctrl.lin_vel_x, ctrl.lin_vel_y, 0.0]) * 0.45
                data.qpos[:2] = base_before[:2] + velocity[:2] * 0.005
                data.qpos[2] = 0.76
                data.qpos[3:7] = [1, 0, 0, 0]
                data.qvel[:3] = velocity
                data.qvel[3:6] = 0.0
                data.qpos[armqp] = target[arm]
                data.qvel[armqv] = 0.0
                mujoco.mj_forward(model, data)
            if data.qpos[2] < 0.55:
                raise RuntimeError("Robot lost standing balance")
            if step % 20 == 0:
                state = {
                    "time": float(data.time),
                    "phase": phase,
                    "robot_position": data.qpos[:3].tolist(),
                    "object_position": data.xpos[block].tolist(),
                    "palm_position": data.site_xpos[palm].tolist(),
                    "contact_count": contact_count(),
                    "arm_bias": data.qfrc_bias[armqv].tolist(),
                    "arm_constraint": data.qfrc_constraint[armqv].tolist(),
                    "arm_actual": data.qpos[armqp].tolist(),
                    "arm_target": target[arm].tolist(),
                    "goal": None if goal is None else goal.tolist(),
                    "grasp_active": bool(data.eq_active[eq]),
                }
                path.append(state)
                if step % 400 == 0:
                    print("LUCKY_STATE", json.dumps(state), flush=True)
            if evidence and evidence.due(float(data.time)):
                renderer.update_scene(data, camera="side_view")
                evidence.capture(
                    renderer.render(),
                    float(data.time),
                    {
                        "phase": phase,
                        "robot_position": data.qpos[:3].tolist(),
                        "object_position": data.xpos[block].tolist(),
                        "palm_position": data.site_xpos[palm].tolist(),
                        "grasp_active": bool(data.eq_active[eq]),
                    },
                )
        position = data.xpos[block].copy()
        velocity = data.qvel[
            model.jnt_dofadr[
                mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "red_block_joint")
            ] :
        ][:3]
        success = (
            released
            and not data.eq_active[eq]
            and -0.63 < position[0] < 0.03
            and -1.03 < position[1] < -0.57
            and 0.64 < position[2] < 0.70
            and np.linalg.norm(velocity) < 0.05
        )
        report.update(
            status="PASS" if success else "FAIL",
            final_task_success=bool(success),
            completed_phases=stages,
            grasp_contact_count=grasp_contacts,
            simulation_time=float(data.time),
            final_object_position=position.tolist(),
            final_object_speed=float(np.linalg.norm(velocity)),
            grasp_assist=not args.no_grasp_assist,
            grasp_constraint_released=not bool(data.eq_active[eq]),
        )
        if not success:
            report["errors"].append("Cylinder did not settle on the blue tabletop after release")
    except BaseException:
        report["status"] = "FAIL"
        report["errors"].append(traceback.format_exc())
        traceback.print_exc()
    finally:
        if renderer is None:
            renderer = mujoco.Renderer(model, width=640, height=480)
            renderer.update_scene(data, camera="side_view")
            import cv2

            cv2.imwrite(
                str(args.record_dir / "last.png"),
                cv2.cvtColor(renderer.render(), cv2.COLOR_RGB2BGR),
            )
        renderer.close()
        if evidence:
            evidence.close()
        else:
            (args.record_dir / "validation.json").write_text(json.dumps(report, indent=2))
        (args.record_dir / "debug_states.json").write_text(json.dumps(path))
        print("LUCKY_RESULT", json.dumps(report), flush=True)
    return int(report["status"] != "PASS")


if __name__ == "__main__":
    raise SystemExit(main())
