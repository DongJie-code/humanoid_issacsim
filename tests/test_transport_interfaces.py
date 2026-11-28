"""CPU tests: real ONNX inference, frame transforms, telemetry HTTP and logs."""
import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from urllib.error import HTTPError
from urllib.request import urlopen

import torch
import numpy as np

from visualization.dashboard import TransportDashboard, TelemetryLog
from controllers.gait_policy import HISTORY_NAMES, WalkingPolicy, waypoint_command
from sensors.lidar import TransportLidar, rotation_matrix


class TransportInterfacesTest(unittest.TestCase):
    def test_lidar_hits_world_plane_after_sensor_rotation(self):
        class PlaneQuery:
            calls = 0

            def raycast_all(self, origin, direction, distance, report):
                self.calls += 1
                # Infinite horizontal ground, plus an ignored robot collider.
                report(SimpleNamespace(distance=.05, collision='/World/envs/env_0/Robot/torso'))
                if direction[2] < 0:
                    d = -origin[2] / direction[2]
                    if d <= distance:
                        report(SimpleNamespace(distance=d, collision='/World/GroundPlane'))

        query = PlaneQuery()
        lidar = TransportLidar(query)
        quat = [math.cos(.3), math.sin(.3), 0, 0]
        scan = lidar.sample(0, [1, 2, .8], quat)
        self.assertGreater(len(scan['points']), 500)
        world = np.asarray(scan['points']) @ rotation_matrix(quat).T + scan['position_world']
        np.testing.assert_allclose(world[:, 2], 0, atol=1e-4)
        self.assertTrue(any(d is None for d in scan['ranges']))
        self.assertIs(lidar.sample(.1, [1, 2, .8], quat), scan)
        self.assertEqual(query.calls, 2880)
        self.assertIsNot(lidar.sample(.2, [1, 2, .8], quat), scan)
        json.dumps(scan, allow_nan=False)

    def test_lidar_nearest_hit_and_blind_zone_occlusion(self):
        class Query:
            near = .05

            def raycast_all(self, origin, direction, distance, report):
                # PhysX callbacks are not sorted; the near wall blocks the far wall.
                for d in (3., self.near, 2.):
                    report(SimpleNamespace(distance=d, collision='/World/source_table/mesh'))

        query = Query()
        lidar = TransportLidar(query)
        self.assertEqual(lidar.sample(0, [0, 0, 0], [1, 0, 0, 0])['points'], [])
        query.near = 1.
        scan = lidar.sample(.2, [0, 0, 0], [1, 0, 0, 0])
        self.assertEqual(scan['ranges'], [1.] * 2880)
        self.assertEqual(scan['hit_counts']['source_table'], 2880)

    def test_waypoint_rotates_world_command_into_body(self):
        command, distance = waypoint_command([0, 0, 0.8], [math.sqrt(.5), 0, 0, math.sqrt(.5)], [1, 0])
        self.assertAlmostEqual(distance, 1)
        self.assertAlmostEqual(command[0], 0, places=6)
        self.assertAlmostEqual(command[1], -.18)
        self.assertLess(command[2], 0)
        command, distance = waypoint_command([1, 0, .8], [1, 0, 0, 0], [1, 0])
        self.assertEqual(command, [0, 0, 0, .8])

    def test_real_policy_with_reordered_articulation(self):
        names = list(reversed(HISTORY_NAMES)) + ['left_hand_Joint1_1', 'left_hand_Joint2_1']
        zeros = torch.zeros(1, len(names))
        data = SimpleNamespace(joint_names=names, default_joint_pos=zeros.clone(),
                               default_joint_vel=zeros.clone(), joint_pos=zeros.clone(),
                               joint_vel=zeros.clone(), root_ang_vel_b=torch.zeros(1, 3),
                               projected_gravity_b=torch.tensor([[0., 0., -1.]]))
        robot = SimpleNamespace(data=data, device='cpu')
        model = Path(__file__).resolve().parents[1] / 'assets/policies/policy.onnx'
        policy = WalkingPolicy(robot, model)
        targets = torch.full_like(zeros, .1)
        for _ in range(12):
            policy.apply(targets, [.1, 0, 0, .8])
        self.assertTrue(torch.isfinite(targets).all())
        self.assertEqual(len(policy.history), 10)
        for index in set(range(len(names))) - set(policy.legs):
            self.assertAlmostEqual(float(targets[0, index]), .1, places=6)
        self.assertEqual(policy.previous.shape, (1, 29))

    def test_dashboard_serves_published_state_and_frames(self):
        dashboard = TransportDashboard(0)
        base = f'http://127.0.0.1:{dashboard.server.server_port}'
        try:
            snapshot = {'phase': 'TRANSPORT', 'time': 1.25}
            dashboard.publish(snapshot, {'front_camera': b'jpeg-test'})
            with urlopen(base + '/api/state') as response:
                self.assertEqual(json.load(response), snapshot)
            with urlopen(base + '/api/history') as response:
                self.assertEqual(json.load(response), [snapshot])
            with urlopen(base + '/camera/front_camera?t=123') as response:
                self.assertEqual(response.read(), b'jpeg-test')
            with urlopen(base) as response:
                self.assertIn('实时传感器', response.read().decode())
            dashboard.publish(dict(snapshot, lidar={'points': [[1, 2, 3]]}))
            with urlopen(base + '/api/state') as response:
                self.assertEqual(json.load(response)['lidar']['points'], [[1, 2, 3]])
            with urlopen(base + '/api/history') as response:
                self.assertEqual(json.load(response), [snapshot])
            with self.assertRaises(HTTPError):
                urlopen(base + '/camera/missing')
            with self.assertRaises(ValueError):
                dashboard.publish({'time': float('nan')})
        finally:
            dashboard.close()

    def test_log_records_terminal_failure(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'nested' / 'telemetry.jsonl'
            log = TelemetryLog(path)
            log.write({'phase': 'FAILED', 'message': 'Grasp failed'})
            log.close()
            self.assertEqual(json.loads(path.read_text())['phase'], 'FAILED')


if __name__ == '__main__':
    unittest.main()
