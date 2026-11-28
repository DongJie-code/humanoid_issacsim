"""Ideal geometric 3-D lidar querying live PhysX colliders (no RTX required).

One instantaneous 16 x 180 scan at 5 Hz. Robot colliders are excluded.
Coordinates: sensor x forward, y left, z up; distances in meters.
"""
import math
import numpy as np


def rotation_matrix(quaternion):
    w, x, y, z = np.asarray(quaternion, dtype=float) / np.linalg.norm(quaternion)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


class TransportLidar:
    def __init__(self, query=None, robot_paths=()):
        if query is None:
            from omni.physx import get_physx_scene_query_interface
            query = get_physx_scene_query_interface()
        self.query = query
        self.robot_paths = tuple(str(path).rstrip("/") for path in robot_paths)
        azimuth, elevation = np.meshgrid(np.deg2rad(np.arange(0, 360, 2)),
                                        np.deg2rad(np.linspace(-45, 15, 16)))
        self.directions = np.stack((np.cos(elevation)*np.cos(azimuth),
                                    np.cos(elevation)*np.sin(azimuth),
                                    np.sin(elevation)), axis=-1).reshape(-1, 3)
        self.scan = None

    def sample(self, time, position, quaternion):
        if self.scan is not None and time - self.scan['time'] < 0.2 - 1e-8:
            return self.scan
        rotation = rotation_matrix(quaternion)
        origin = np.asarray(position) + rotation @ np.array([0.08, 0.0, 0.45])
        points, ranges, indices, hit_counts = [], [], [], {}
        for index, direction in enumerate(self.directions @ rotation.T):
            closest = [math.inf, None]

            def report(hit):
                path = hit.collision
                if ('/Robot/' not in path and not path.endswith('/Robot') and
                        not any(path == root or path.startswith(root + '/') for root in self.robot_paths)):
                    if hit.distance < closest[0]:
                        closest[:] = [float(hit.distance), path]
                return True

            self.query.raycast_all(tuple(origin), tuple(direction), 8.0, report)
            distance, path = closest
            valid = 0.10 <= distance <= 8.0
            ranges.append(round(distance, 4) if valid else None)
            if valid:
                points.append(np.round(self.directions[index] * distance, 4).tolist())
                indices.append(index)
                category = next((name for name in ('source_table', 'destination_table', 'Object')
                                 if f'/{name}/' in path or path.endswith('/' + name)), 'ground_or_other')
                hit_counts[category] = hit_counts.get(category, 0) + 1
        self.scan = dict(time=round(time, 3), frame='sensor', source='PhysX collision raycast',
                         position_world=origin.tolist(), quaternion_wxyz=[float(value) for value in quaternion],
                         channels=16, azimuth_samples=180, vertical_fov_deg=[-45, 15],
                         rate_hz=5, min_range=0.1, max_range=8.0, ray_count=len(ranges),
                         points=points, ranges=ranges, ray_indices=indices, hit_counts=hit_counts)
        return self.scan
