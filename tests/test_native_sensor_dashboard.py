"""Native adapter contracts: explicit link mapping, missing data and robot masking."""
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from urllib.request import urlopen

import numpy as np

from integrations.upstream.sensor_dashboard import SensorDashboard, resolve_views
from sensors.lidar import TransportLidar


class NativeSensorTests(unittest.TestCase):
    def test_native_wrists_are_resolved_and_missing_links_fail(self):
        for names in [
            ['pelvis','left_wrist_yaw_link','right_wrist_yaw_link'],
            ['base_link','left_hand_pitch_link','right_hand_pitch_link'],
            ['base_link','zarm_l7_finger_link','zarm_r7_finger_link'],
            ['robot0_base','robot0_left_hand_palm_link','robot0_right_hand_palm_link'],
        ]:
            self.assertEqual(resolve_views(names),[1,2])
        with self.assertRaisesRegex(ValueError,'right'):
            resolve_views(['base','left_wrist_yaw_link'])

    def test_factory_robot_is_excluded_and_numpy_pose_is_json_serializable(self):
        class Query:
            def raycast_all(self, origin, direction, distance, report):
                report(SimpleNamespace(distance=.2,collision='/World/Factory/Robots/Robot_00/arm'))
                report(SimpleNamespace(distance=2.,collision='/World/Factory/Machine/mesh'))
        scan=TransportLidar(Query(),robot_paths=['/World/Factory/Robots/Robot_00']).sample(
            0,np.zeros(3,dtype=np.float32),np.array([1,0,0,0],dtype=np.float32))
        self.assertEqual(scan['ranges'],[2.]*2880)
        json.dumps(scan,allow_nan=False)

    def test_three_real_images_and_unavailable_effort_are_published_and_saved(self):
        with tempfile.TemporaryDirectory() as directory:
            dashboard=SensorDashboard(directory,'factory',port=0)
            try:
                frames={name:np.full((48,64,3),80,dtype=np.uint8) for name in
                        ['front_camera','left_wrist_camera','right_wrist_camera']}
                dashboard.publish(.1,np.zeros(3,dtype=np.float32),[1,0,0,0],['joint'],
                                  [np.float32(.2)],[0],[None],[0,0,0],[0,0,0],
                                  dict(points=[[1,0,0]],ranges=[1],max_range=8,ray_count=1,time=.1),frames,'REPLAY')
                url=f'http://127.0.0.1:{dashboard.dashboard.server.server_port}'
                with urlopen(url+'/api/state') as response:state=json.load(response)
                self.assertEqual(len(state['cameras']),3)
                self.assertEqual(state['joints']['tau'],[None])
                for name in frames:
                    with urlopen(url+'/camera/'+name) as response:self.assertTrue(response.read().startswith(b'\xff\xd8'))
            finally:dashboard.close()
            summary=json.loads((Path(directory)/'sensors/summary.json').read_text())
            self.assertEqual(summary['lidar_points'],1)
            self.assertEqual(len(list((Path(directory)/'sensors').glob('*.mp4'))),3)
            with self.assertRaises(FileExistsError):
                SensorDashboard(directory,'factory',port=0)
