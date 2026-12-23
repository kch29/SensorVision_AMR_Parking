"""ROS 2 node: take parked cars out of the scan before AMCL compares it with the map.

The map has only walls and pillars. In a full car park nearly every point is a tire, and AMCL fitted tires
near a pillar to that pillar, which pulled the position more than a metre away. Points that lie inside a
bay, seen from the present position, are therefore dropped. Pillars and walls stand outside the bays.
A car parked outside a bay is not recognised.

In:   /scan, TF map -> odom (AMCL) and odom -> base_link (scan_odometry.py)
Out:  /scan_fixed
"""
from math import cos, sin

import numpy as np

from save_map import read_bays

BAY = (4.9, 2.46)                   # m; the nearest pillar face is 2.73 m from the middle of a bay


def in_bay(points, bays):
    """points: N x 2 on the map; bays: rows of x, y, heading. True where a point lies inside a bay."""
    bays = np.asarray(bays, float)
    d = np.asarray(points, float)[:, None] - bays[None, :, :2]
    c, s = np.cos(bays[:, 2]), np.sin(bays[:, 2])
    along, across = d[..., 0] * c + d[..., 1] * s, d[..., 1] * c - d[..., 0] * s
    return ((np.abs(along) < BAY[0] / 2) & (np.abs(across) < BAY[1] / 2)).any(1)


def without_cars(ranges, angles, pose, bays):
    """Ranges with inf where the point lies inside a bay; pose: x, y, heading of the robot on the map."""
    out = np.array(ranges, float)
    seen = np.flatnonzero(np.isfinite(out))
    a = np.asarray(angles)[seen] + pose[2]
    points = np.stack([pose[0] + out[seen] * np.cos(a), pose[1] + out[seen] * np.sin(a)], 1)
    out[seen[in_bay(points, bays)]] = np.inf
    return out


def main():
    from collections import deque
    from math import atan2

    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage

    class BayFilter(Node):
        def __init__(self):
            super().__init__('bay_filter')
            self.bays = read_bays()
            self.on_map = None              # odom frame on the map; unknown until AMCL has used a scan
            self.scans, self.places = deque(maxlen=20), deque(maxlen=20)
            self.out = self.create_publisher(LaserScan, '/scan_fixed', 10)
            self.create_subscription(LaserScan, '/scan', self.on_scan, 20)
            self.create_subscription(TFMessage, '/tf', self.on_tf, QoSProfile(depth=100))

        def on_scan(self, scan):
            self.scans.append(scan)
            self.work()

        def on_tf(self, message):
            for m in message.transforms:
                t, q = m.transform.translation, m.transform.rotation
                pose = t.x, t.y, 2 * atan2(q.z, q.w)
                if m.child_frame_id == 'odom':
                    self.on_map = pose
                elif m.child_frame_id == 'base_link':
                    self.places.append(((m.header.stamp.sec, m.header.stamp.nanosec), pose))
                    self.work()

        def work(self):
            # scan_odometry.py sends one position for every scan, with the same time stamp
            places = dict(self.places)
            for scan in list(self.scans):
                x = places.get((scan.header.stamp.sec, scan.header.stamp.nanosec))
                if x is None:
                    continue
                self.scans.remove(scan)
                if self.on_map is not None:     # before that AMCL gets the whole scan
                    a, b, h = self.on_map
                    pose = a + cos(h) * x[0] - sin(h) * x[1], b + sin(h) * x[0] + cos(h) * x[1], h + x[2]
                    angles = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
                    scan.ranges = without_cars(scan.ranges, angles, pose, self.bays).astype(np.float32).tolist()
                self.out.publish(scan)

    rclpy.init()
    try:
        rclpy.spin(BayFilter())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
