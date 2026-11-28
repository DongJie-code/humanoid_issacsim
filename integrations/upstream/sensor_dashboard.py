"""Live sensor adapters for original MuJoCo, Isaac Lab and factory demos."""
import math
import time
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np

from sensors.lidar import TransportLidar, rotation_matrix
from visualization.dashboard import TransportDashboard, TelemetryLog


def resolve_views(names):
    """Resolve actual wrist links; never silently replace a missing wrist view."""
    result = []
    for side, short in [('left', 'l'), ('right', 'r')]:
        candidates = [i for i, name in enumerate(names) if
                      (side in name.lower() or name.lower().startswith(short+'_') or
                       'zarm_'+short in name.lower()) and
                      any(part in name.lower() for part in ('wrist', 'hand_base', 'hand_palm', 'hand_pitch', 'r7_finger', 'l7_finger'))]
        if not candidates:
            raise ValueError(f'No {side} wrist/hand body in original robot: {names}')
        # Prefer terminal wrist yaw, then palm/base, rather than a finger segment.
        candidates.sort(key=lambda i: (not any(x in names[i].lower() for x in
                                               ('wrist_yaw', 'hand_base', 'hand_palm', '7_finger')), names[i]))
        result.append(candidates[0])
    return result


class SensorDashboard:
    def __init__(self, directory, source, port=8765, realtime=False, hold=0):
        self.directory = Path(directory) / 'sensors'
        if (self.directory / 'telemetry.jsonl').exists() or any(self.directory.glob('*.mp4')):
            raise FileExistsError(f'Sensor output already exists: {self.directory}')
        self.directory.mkdir(parents=True, exist_ok=True)
        self.dashboard = TransportDashboard(port)
        self.log = TelemetryLog(self.directory / 'telemetry.jsonl')
        self.source, self.realtime, self.hold = source, realtime, hold
        self.started = None
        self.last_time = -math.inf
        self.last_velocity = None
        self.writers = {}
        self.closed = False
        self.latest = None

    def due(self, now):
        return now - self.last_time >= .1 - 1e-5

    def publish(self, now, position, quaternion, names, q, dq, tau, velocity, gyro, scan, frames, phase):
        images = {}
        for name, rgb in frames.items():
            rgb = np.ascontiguousarray(rgb[..., :3], dtype=np.uint8)
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            ok, jpg = cv2.imencode('.jpg', bgr)
            if not ok:
                raise RuntimeError(f'Cannot encode {name}')
            images[name] = jpg.tobytes()
            if name not in self.writers:
                self.writers[name] = cv2.VideoWriter(str(self.directory / (name+'.mp4')),
                    cv2.VideoWriter_fourcc(*'mp4v'), 10, (rgb.shape[1], rgb.shape[0]))
                if not self.writers[name].isOpened():
                    raise RuntimeError(f'Cannot record {name}')
                cv2.imwrite(str(self.directory / (name+'_first.jpg')), bgr)
            self.writers[name].write(bgr)
        velocity = np.asarray(velocity)
        dt = now - self.last_time
        acceleration = ((velocity-self.last_velocity)/dt).tolist() if self.last_velocity is not None and dt>0 else [0.]*3
        snapshot = dict(time=round(now, 4), phase=phase, scenario=f'{self.source} · 原生任务传感器',
            message='原任务运动 + 附加观察相机与理想几何雷达', cameras=list(images),
            camera_labels={'front_camera':'前方 RGB', 'left_wrist_camera':'左腕观察 RGB', 'right_wrist_camera':'右腕观察 RGB'},
            robot_position=[float(x) for x in position], quaternion=[float(x) for x in quaternion], gyro=[float(x) for x in gyro],
            gyro_frame='world', acceleration_kind='world_linear', acceleration=acceleration,
            grasp_available=False, object_available=False, foot_forces={},
            joints=dict(names=list(names), q=[float(x) for x in q], dq=[float(x) for x in dq], tau=[None if x is None else float(x) for x in tau]), lidar=scan)
        if self.realtime:
            if self.started is None:
                self.started = time.monotonic()-now
            delay = self.started+now-time.monotonic()
            if delay>0:
                time.sleep(delay)
        self.dashboard.publish(snapshot, images)
        self.log.write(snapshot)
        self.latest = snapshot
        self.last_time, self.last_velocity = now, velocity

    def close(self):
        if self.closed:
            return
        self.closed = True
        try:
            if self.latest is not None:
                import json
                (self.directory/'summary.json').write_text(json.dumps(dict(
                    source=self.source, cameras=self.latest['cameras'],
                    joints=len(self.latest['joints']['names']),
                    lidar_points=len(self.latest['lidar']['points']),
                    simulation_time=self.latest['time']), indent=2))
            for writer in self.writers.values():
                writer.release()
            if self.hold:
                print(f'[sensors] Final sample visible for {self.hold:g}s', flush=True)
                deadline = time.monotonic()+self.hold
                while time.monotonic()<deadline:
                    time.sleep(min(.2, max(0, deadline-time.monotonic())))
        finally:
            self.log.close()
            self.dashboard.close()


class IsaacSensors(SensorDashboard):
    def __init__(self, env, directory, source, **kwargs):
        super().__init__(directory, source, **kwargs)
        self.env = env
        self.factory = not hasattr(env, 'scene') or not hasattr(env.scene, 'sensors')
        self.robot = env.scene.get_object('loading_robot') if self.factory else env.scene['robot']
        from isaacsim.core.utils.extensions import enable_extension
        enable_extension("isaacsim.sensors.camera")
        from isaacsim.sensors.camera import Camera
        self.cameras = {}
        try:
            for name in ('front_camera', 'left_wrist_camera', 'right_wrist_camera'):
                camera = Camera(prim_path='/World/NativeSensors/'+name, resolution=(640,480))
                camera.initialize()
                camera.set_clipping_range(.02, 100.)
                camera.set_focal_length(1.2)
                camera.set_horizontal_aperture(2.4)
                self.cameras[name] = camera
            names = self.robot._articulation_view.body_names if self.factory else self.robot.body_names
            self.wrists = resolve_views(names)
            self.head = next((i for i,name in enumerate(names) if "head" in name.lower()), None)
            robot_path = self.robot.prim_path if self.factory else self.robot.root_physx_view.prim_paths[0]
            self.lidar = TransportLidar(robot_paths=[robot_path])
        except BaseException:
            self.close()
            raise

    def sample(self, now, phase='REPLAY'):
        if not self.due(now):
            return
        if self.factory:
            robot = self.robot
            position, quaternion = robot.get_world_pose()
            transforms = robot._articulation_view._physics_view.get_link_transforms()[0]
            body_pos = transforms[:, :3]
            names, q, dq = robot.dof_names, robot.get_joint_positions(), robot.get_joint_velocities()
            # The upstream factory explicitly uses kinematic motion; no effort measurement.
            tau = [None]*len(names)
            velocity = robot.get_linear_velocity()
            gyro = robot.get_angular_velocity()
            render = self.env.render
        else:
            data = self.robot.data
            array = lambda x:x.detach().cpu().numpy()
            position, quaternion = array(data.root_pos_w[0]), array(data.root_quat_w[0])
            body_pos = array(data.body_pos_w[0])
            names = self.robot.joint_names
            q,dq,tau = [array(x[0]).tolist() for x in (data.joint_pos,data.joint_vel,data.applied_torque)]
            velocity,gyro = array(data.root_lin_vel_w[0]),array(data.root_ang_vel_w[0])
            render = self.env.sim.render
        from isaacsim.core.utils.viewports import set_camera_view
        rotation = rotation_matrix(quaternion)
        forward = rotation @ np.array([1.,0,0])
        head_position = np.asarray(body_pos[self.head]) if self.head is not None else np.asarray(position)+rotation@np.array([0,0,1.3 if self.factory else .5])
        eyes = [head_position+forward*.15]
        eyes += [np.asarray(body_pos[i])+np.array([0,0,.12])-forward*.08 for i in self.wrists]
        for (name,camera),eye in zip(self.cameras.items(),eyes):
            target = eye+forward*.6+np.array([0,0,-.15])
            set_camera_view(eye=eye, target=target, camera_prim_path=camera.prim_path)
        render()
        if self.latest is None:
            for _ in range(3):render()
        for attempt in range(30):
            frames = {name:camera.get_rgba()[...,:3] for name,camera in self.cameras.items()}
            if all(frame.ndim == 3 and frame.shape == (480, 640, 3) for frame in frames.values()):
                break
            render()
        else:
            raise RuntimeError('Native sensor cameras did not produce three RGB buffers')
        self.publish(now, position, quaternion, names, q, dq, tau, velocity, gyro,
                     self.lidar.sample(now, position, quaternion), frames, phase)


class MujocoSensors(SensorDashboard):
    def __init__(self, base, directory, source, **kwargs):
        super().__init__(directory, source, **kwargs)
        import mujoco
        self.mj = mujoco
        self.model,self.data = base.sim.model._model,base.sim.data._data
        self.renderer = mujoco.Renderer(self.model, width=640,height=480)
        names = [mujoco.mj_id2name(self.model,mujoco.mjtObj.mjOBJ_BODY,i) or '' for i in range(self.model.nbody)]
        self.wrists = resolve_views(names)
        roots = [int(self.model.jnt_bodyid[i]) for i in range(self.model.njnt) if self.model.jnt_type[i]==mujoco.mjtJoint.mjJNT_FREE]
        self.root = next(r for r in roots if all(self._descendant(i,r) for i in self.wrists))
        self.masked = [i for i in range(self.model.ngeom) if self._descendant(int(self.model.geom_bodyid[i]),self.root)
                       or not (self.model.geom_contype[i] or self.model.geom_conaffinity[i])]
        self.lidar = TransportLidar(query=self)

    def _descendant(self, body, root):
        while body:
            if body==root:return True
            body=int(self.model.body_parentid[body])
        return body==root

    def raycast_all(self, origin, direction, max_distance, report):
        geom = np.array([-1],dtype=np.int32)
        distance = self.mj.mj_ray(self.model,self.data,np.asarray(origin),np.asarray(direction),
                                np.array([1,1,1,1,1,0],dtype=np.uint8),1,-1,geom)
        if 0<=distance<=max_distance:
            report(SimpleNamespace(distance=distance,collision=f'/MuJoCo/geom_{geom[0]}'))

    def sample(self, now, phase='REPLAY'):
        if not self.due(now):return
        mj,m,d=self.mj,self.model,self.data
        position,quaternion=d.xpos[self.root].copy(),d.xquat[self.root].copy()
        forward=rotation_matrix(quaternion)@np.array([1.,0,0])
        eyes=[position+rotation_matrix(quaternion)@np.array([.15,0,.5])]
        eyes += [d.xpos[i]+np.array([0,0,.12])-forward*.08 for i in self.wrists]
        frames={}
        for name,eye in zip(('front_camera','left_wrist_camera','right_wrist_camera'),eyes):
            camera=mj.MjvCamera();camera.type=mj.mjtCamera.mjCAMERA_FREE
            target=eye+forward*.6+np.array([0,0,-.15]);delta=eye-target
            camera.lookat[:]=target;camera.distance=np.linalg.norm(delta)
            camera.azimuth=math.degrees(math.atan2(delta[1],delta[0]))+180;camera.elevation=-math.degrees(math.asin(delta[2]/camera.distance))
            self.renderer.update_scene(d,camera=camera)
            frames[name]=self.renderer.render().copy()
        original=m.geom_group[self.masked].copy()
        try:
            m.geom_group[self.masked]=5
            scan=self.lidar.sample(now,position,quaternion)
        finally:m.geom_group[self.masked]=original
        ids=[i for i in range(m.njnt) if self._descendant(int(m.jnt_bodyid[i]),self.root) and m.jnt_type[i] in (mj.mjtJoint.mjJNT_HINGE,mj.mjtJoint.mjJNT_SLIDE)]
        names=[mj.mj_id2name(m,mj.mjtObj.mjOBJ_JOINT,i) or str(i) for i in ids]
        q=[float(d.qpos[m.jnt_qposadr[i]]) for i in ids];dq=[float(d.qvel[m.jnt_dofadr[i]]) for i in ids]
        vel=np.zeros(6);mj.mj_objectVelocity(m,d,mj.mjtObj.mjOBJ_BODY,self.root,vel,0)
        # Saved-state replay does not measure live actuator torque.
        self.publish(now,position,quaternion,names,q,dq,[None]*len(ids),vel[3:],vel[:3],scan,frames,phase)

    def close(self):
        try:
            if hasattr(self,'renderer'):self.renderer.close()
        finally:super().close()
