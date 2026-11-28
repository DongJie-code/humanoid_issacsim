"""Exercise real H.264 encoding and the actual browser recording page."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

import numpy as np

from visualization.dashboard import TransportDashboard
from visualization.recording import DashboardCapture, VideoWriter


@unittest.skipUnless(shutil.which('ffmpeg') and shutil.which('ffprobe'), 'requires FFmpeg')
class VideoTest(unittest.TestCase):
    def test_encoder_finalizes_playable_video_and_rejects_wrong_frame(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'test.mp4'
            writer = VideoWriter(path, 64, 48)
            try:
                self.assertNotEqual(os.getpgid(writer.process.pid), os.getpgrp())
                with self.assertRaises(ValueError):
                    writer.write(np.zeros((10, 10, 3), dtype=np.uint8))
                for value in (0, 80, 160, 240):
                    writer.write(np.full((48, 64, 3), value, dtype=np.uint8))
            finally:
                writer.close()
            probe = json.loads(subprocess.check_output([
                'ffprobe', '-v', 'error', '-show_streams', '-of', 'json', str(path)]))['streams'][0]
            self.assertEqual(probe['codec_name'], 'h264')
            self.assertEqual(int(probe['nb_frames']), 4)
            self.assertAlmostEqual(float(probe['duration']), .4)


@unittest.skipUnless(shutil.which('google-chrome'), 'requires Google Chrome')
class DashboardTest(unittest.TestCase):
    def test_recording_page_renders_requested_snapshot_without_polling(self):
        server = TransportDashboard(0)
        snapshot = dict(phase='TRANSPORT', time=3., mode='live', distance=1., message='',
                        joints=dict(names=['joint'], q=[0.], dq=[0.], tau=[0.]),
                        robot_position=[0., 0., .8], object_position=[.5, 0., .9],
                        destination=[.6, -1., .9], quaternion=[1., 0., 0., 0.],
                        gyro=[0., 0., 0.], acceleration=[0., 0., 9.81],
                        forces=[0., 0.], gripper=[0., 0.], cameras=[], attached=True)
        try:
            with tempfile.TemporaryDirectory() as directory:
                browser = DashboardCapture(f'http://127.0.0.1:{server.server.server_port}', directory)
                try:
                    self.assertNotEqual(os.getpgid(browser.process.pid), os.getpgrp())
                    frame = browser.capture(snapshot)
                    self.assertEqual(frame.shape, (1800, 1600, 3))
                    self.assertGreater(float(frame.std()), 10)
                    self.assertEqual(browser.evaluate("document.getElementById('phase').textContent"), '持物步行')
                    # Exercise three real image endpoints and sparse sensor payloads.
                    import cv2
                    ok, jpeg = cv2.imencode('.jpg', np.full((48, 64, 3), 120, dtype=np.uint8))
                    self.assertTrue(ok)
                    cameras = ['front_camera', 'left_wrist_camera', 'right_wrist_camera']
                    server.publish(snapshot, {name: jpeg.tobytes() for name in cameras})
                    scan = dict(points=[[1., 0., 0.]], ranges=[1.], ray_count=1,
                                time=3., max_range=8.)
                    browser.capture(dict(snapshot, cameras=cameras, lidar=scan))
                    self.assertTrue(browser.evaluate("['front_camera','left_wrist_camera','right_wrist_camera'].every(id=>document.getElementById(id).naturalWidth===64 && !document.getElementById(id).hidden)"))
                    self.assertIn('有效点 1', browser.evaluate("document.getElementById('lidarStats').textContent"))
                    browser.capture(dict(time=3.5, phase='INITIALIZING', cameras=[]))
                    self.assertTrue(browser.evaluate("document.getElementById('front_camera').hidden"))
                    browser.capture(dict(snapshot, phase='DONE', time=4.))
                    self.assertEqual(browser.evaluate("document.getElementById('phase').textContent"), '搬运完成')
                finally:
                    browser.close()
        finally:
            server.close()


if __name__ == '__main__':
    unittest.main()
