"""ROS 2 node: join the front and rear LiDAR into one 360 degree scan for SLAM and localisation.

In:   /front_lidar/scan, /rear_lidar/scan
Out:  /scan   LaserScan in base_link (robot centre), 720 rays of 0.5 degrees

Both LiDARs measure at the same moment. Each point is moved to the robot centre; where several
points fall on one ray, the nearest one counts.
"""
from math import pi

import numpy as np

from sensors import LIDARS

RAYS = 720
STEP = 2 * pi / RAYS
# Farther points are not used. From about 15 m the simulated LiDAR also reports points where nothing
# stands, even while the robot is still. A real LiDAR this low would see the floor there.
USE_RANGE = 14.
SAME_TIME = .02         # seconds between two scans that belong together
MOUNTS = {m.frame: m for m in LIDARS}


def to_robot(ranges, angle_min, step, mount, near, far):
    """Points (N x 2) of one LiDAR in base_link."""
    r = np.asarray(ranges, float)
    a = angle_min + np.arange(len(r)) * step + mount.yaw
    ok = np.isfinite(r) & (r > near) & (r < far)
    return np.stack([mount.x + r[ok] * np.cos(a[ok]), mount.y + r[ok] * np.sin(a[ok])], 1)


def merge(points):
    """Ranges of the joined scan; inf where nothing was seen. Ray k points to -180 + k/2 degrees."""
    out = np.full(RAYS, np.inf)
    k = np.rint((np.arctan2(points[:, 1], points[:, 0]) + pi) / STEP).astype(int) % RAYS
    np.minimum.at(out, k, np.hypot(points[:, 0], points[:, 1]))
    return out


def main():
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    class ScanMerger(Node):
        def __init__(self):
            super().__init__('scan_merger')
            self.last = {}
            self.out = self.create_publisher(LaserScan, '/scan', 10)
            for m in LIDARS:
                self.create_subscription(LaserScan, f'/{m.name}/scan', self.on_scan, qos_profile_sensor_data)

        def on_scan(self, scan):
            self.last[scan.header.frame_id] = scan
            pair = [self.last.get(frame) for frame in MOUNTS]
            if None in pair:
                return
            times = [s.header.stamp.sec + 1e-9 * s.header.stamp.nanosec for s in pair]
            if abs(times[0] - times[1]) > SAME_TIME:
                return                      # the other one is still on its way
            self.last.clear()
            points = np.concatenate([to_robot(s.ranges, s.angle_min, s.angle_increment,
                                              MOUNTS[s.header.frame_id], s.range_min, min(s.range_max, USE_RANGE)) for s in pair])
            m = LaserScan()
            m.header.stamp, m.header.frame_id = scan.header.stamp, 'base_link'
            m.angle_min, m.angle_max, m.angle_increment = -pi, pi - STEP, STEP
            m.scan_time = .1
            m.range_min, m.range_max = .1, USE_RANGE + max(abs(k.x) for k in LIDARS)
            m.ranges = merge(points).astype(np.float32).tolist()
            self.out.publish(m)

    rclpy.init()
    try:
        rclpy.spin(ScanMerger())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
