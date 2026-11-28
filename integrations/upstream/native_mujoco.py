"""Original MuJoCo scenes; use their own standing controllers and robot models."""
import importlib.util
import json
import math
import sys
import time


def lucky(args, checkout, evidence):
    import mujoco
    import numpy as np
    source = checkout / "run.py"
    spec = importlib.util.spec_from_file_location("lucky_native_source", source)
    upstream = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = upstream
    spec.loader.exec_module(upstream)
    config = json.loads((checkout / "model_config.json").read_text())
    model = mujoco.MjModel.from_xml_path(str(checkout / "scene.xml"))
    model.opt.timestep = .005  # The original run.py's 200 Hz setting.
    names = config["joint_names"]
    ids = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name) for name in names]
    if any(index < 0 for index in ids):
        raise RuntimeError("Original Lucky config has a joint absent from its MJCF")
    qpos_ids = [int(model.jnt_qposadr[index]) for index in ids]
    qvel_ids = [int(model.jnt_dofadr[index]) for index in ids]
    # Preserve the upstream armature values but apply them to the named joints.
    # Dex3 fingers occur before the right arm in MJCF and invalidate 6+i/7+i.
    original_armature = model.dof_armature.copy()
    upstream.set_armature(model, names)
    armature = model.dof_armature[6:6 + len(names)].copy()
    model.dof_armature[:] = original_armature
    model.dof_armature[qvel_ids] = armature
    data = mujoco.MjData(model)
    data.qpos[:7] = [-.6, 0, .76, 1, 0, 0, 0]
    for name, value in config["default_joint_pos"].items():
        if name in names:
            data.qpos[qpos_ids[names.index(name)]] = value
    mujoco.mj_forward(model, data)

    class NamedJointController(upstream.G1Controller):
        def _build_joint_mappings(self):
            super()._build_joint_mappings()
            self.joint_qpos_indices = dict(zip(names, qpos_ids))
            self.joint_qvel_indices = dict(zip(names, qvel_ids))

    walker = upstream.ONNXPolicy(str(checkout / "walker.onnx"))
    controller = NamedJointController(model, data, walker, None, None, config)
    renderer = mujoco.Renderer(model, width=640, height=480)
    camera_name = args.camera or "side_view"
    viewer = None
    if not args.headless:
        import mujoco.viewer
        viewer = mujoco.viewer.launch_passive(model, data)
    steps = args.steps if args.steps is not None else (math.ceil(args.duration / .005) if args.duration else None)
    report = evidence.report
    report.update(original_xml=str(checkout / "scene.xml"), original_robot_xml=str(checkout / "g1.xml"),
                  camera=camera_name, timestep=.005, bodies=model.nbody, actuators=model.nu,
                  compatibility_fixes=["Use MJCF jnt_qposadr/jnt_dofadr instead of upstream's erroneous contiguous body-joint indices"],
                  joint_qpos_indices=dict(zip(names, qpos_ids)))
    block = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "red_block")
    count = 0
    target = controller.default_joint_pos.copy()
    wall_start = time.monotonic()
    try:
        while (steps is None or count < steps) and (viewer is None or viewer.is_running()):
            if count % 4 == 0:
                target = controller.step()
            controller.apply_pd_control(target)
            mujoco.mj_step(model, data)
            count += 1
            if not np.isfinite(data.qpos).all():
                raise RuntimeError("Nonfinite native MuJoCo state")
            if evidence.due(float(data.time)):
                renderer.update_scene(data, camera=camera_name)
                evidence.capture(renderer.render(), float(data.time),
                                 {"robot_position": data.qpos[:3].tolist(), "robot_quaternion": data.qpos[3:7].tolist(),
                                  "joint_names": names, "joint_positions": data.qpos[qpos_ids].tolist(),
                                  "object_position": data.xpos[block].tolist()})
            if viewer is not None:
                viewer.sync()
                time.sleep(max(0, wall_start + count * .005 - time.monotonic()))
        report.update(steps=count, physics_steps=count, simulation_time=float(data.time),
                      robot_position=data.qpos[:3].tolist(), control_mode="original walker with zero navigation",
                      original_geometry=True, robot_replaced=False, root_fixed=False)
    finally:
        renderer.close()
        if viewer is not None:
            viewer.close()


def hmg(args, checkout, evidence):
    import numpy as np
    sys.path.insert(0, str(checkout))
    source = checkout / "scripts/demo_random_action.py"
    spec = importlib.util.spec_from_file_location("hmg_native_demo_source", source)
    upstream = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = upstream
    spec.loader.exec_module(upstream)
    from humanoidmimicgen.dataset_playback import ActionEnv, PlaybackConfig
    from humanoidmimicgen.wbc_runtime import get_env, get_policies, get_robot_type_and_model
    from humanoidmimicgen.wbc_constants import DEFAULT_BASE_HEIGHT
    config = PlaybackConfig(task_name="LMDrillPnP90", robot="G1", control_frequency=50,
                            enable_offscreen=True, enable_onscreen=not args.headless)
    camera_name = args.camera or "frontview"  # Original SyncEnv's default named camera.
    robot_type, robot_model = get_robot_type_and_model(config.robot, config.enable_waist)
    sync_env = get_env(config, onscreen=not args.headless, offscreen=True, render_camera=[camera_name],
                       translucent_robot=not args.opaque_robot)
    policy, _, _ = get_policies(config, robot_type, robot_model, activate_keyboard_listener=False)
    env = ActionEnv(sync_env, policy, default_base_height=DEFAULT_BASE_HEIGHT)
    rng = np.random.default_rng(42)
    steps = args.steps if args.steps is not None else (math.ceil(args.duration * 50) if args.duration else None)
    count = 0
    try:
        obs, _ = env.reset(seed=42)
        pose = obs["q"][robot_model.get_joint_group_indices("upper_body")].copy()
        base = env.base_env
        start_time = float(base.sim.data.time)
        while steps is None or count < steps:
            action = upstream.make_action(pose, robot_model, "arms", rng, "hold", 0.0,
                                          np.zeros(3, dtype=np.float32), DEFAULT_BASE_HEIGHT, 50)
            obs, _, terminated, truncated, _ = env.step(action)
            count += 1
            now = float(base.sim.data.time) - start_time
            if not np.isfinite(obs["q"]).all():
                raise RuntimeError("Nonfinite original HMG state")
            if evidence.due(now):
                frame = base.sim.render(width=640, height=480, camera_name=camera_name)
                evidence.capture(np.flipud(frame), now,
                                 {"robot_position": np.asarray(obs["floating_base_pose"][:3]).tolist(),
                                  "joint_positions": np.asarray(obs["q"]).tolist()})
            if not args.headless:
                env.render()
            if terminated or truncated:
                break
        evidence.report.update(steps=count, physics_steps=round(now * config.sim_frequency),
                               simulation_time=now, camera=camera_name, task="LMDrillPnP90", seed=42,
                               upstream_visual_options={"translucent_robot": not args.opaque_robot},
                               original_geometry=True, robot_replaced=False, root_fixed=False,
                               control_mode="upstream standing WBC; hold reset upper-body pose; zero navigation",
                               robot_position=np.asarray(obs["floating_base_pose"][:3]).tolist())
        import cv2
        for named_camera in ("frontview", "sideview", "birdview", "agentview"):
            frame = base.sim.render(width=640, height=480, camera_name=named_camera)
            cv2.imwrite(str(evidence.directory / f"camera_{named_camera}.png"),
                        cv2.cvtColor(np.flipud(frame), cv2.COLOR_RGB2BGR))
    finally:
        env.close()
