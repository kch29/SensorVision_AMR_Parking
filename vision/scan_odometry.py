"""ROS 2 node: measure how the robot really moved by comparing LiDAR scans.

The wheels lie when they slip: against a wall they count metres while the robot stands still, and at the
start of a turn they count 10 degrees for 8. Every scan is therefore fitted to a scan taken shortly
before. Walls, pillars and the tires of parked cars all help. The wheels only give the first guess and
fill in where the scan shows no movement, for example along a bare wall.

In:   /scan, /odom (wheels)
Out:  TF odom -> base_link at the time of every scan (10 Hz). In locate mode it replaces the TF of the wheels.
"""
from math import cos, sin

import numpy as np

from map_refiner import between, surfaces, wrap

REACH = (.6, .4, .25, .15, .1, .1, .1)     # how far apart two views of a point may be, per round
POINT_ERROR = .02                   # m
WHEEL_ERROR = (.003, .03, .01, .3)   # trust in the wheels: m, part of the way, rad, part of the turn
NEW_REFERENCE = (1.5, .5, .6)       # m, rad, part of the points that still fit
OWN_CAR = (2.0, 1.15)               # points this close (m) may belong to the car on the lift: not used
MIN_POINTS = 25
USED_POINTS = 260                   # of each scan
GOOD_FIT = .9
# So much more of the scan must fit before the wheels are not believed. Driving along a bare wall reached
# 0.095 by chance, wheels spinning at a wall 0.30 and more.
WHEELS_WRONG = .2


def compose(a, b):
    """Pose b, given as seen from pose a, in the frame of a."""
    c, s = cos(a[2]), sin(a[2])
    return np.array((a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])))


class ScanOdometry:
    def __init__(self):
        self.pose = np.zeros(3)         # robot in the odom frame
        self.reference = None           # points, surface directions, pose
        self.wheels = None
        self.step = np.zeros(3)
        self.fit = 0.                   # part of the points that fit the reference
        self.slip = 0.                  # m the wheels were wrong by in the last step

    def update(self, points, wheels):
        """points: N x 2 in base_link; wheels: x, y, heading from the wheels at the same moment."""
        points = points[(np.abs(points) > OWN_CAR).any(1)]
        wheels = np.asarray(wheels, float)
        moved = np.zeros(3) if self.wheels is None else between(self.wheels, wheels)
        self.wheels = wheels
        if self.reference is None:
            self.pose = wheels.copy()
        elif len(points) < MIN_POINTS:
            self.pose, self.fit = compose(self.pose, moved), 0.
        else:
            size = np.hypot(*moved[:2])
            trust = 1 / np.array((WHEEL_ERROR[0] + WHEEL_ERROR[1] * size,) * 2
                                 + (WHEEL_ERROR[2] + WHEEL_ERROR[3] * abs(moved[2]),))
            before = between(self.reference[2], self.pose)
            expected = compose(before, moved)
            # Start from what the wheels say; if that does not fit well, also from standing still and from
            # going on as before
            self.fit, now = self.match(points, expected, expected, trust)
            for m in (np.zeros(3), self.step) if self.fit < GOOD_FIT else ():
                fit, other = self.match(points, compose(before, m), compose(before, m), trust)
                if fit > self.fit + WHEELS_WRONG:
                    self.fit, now = fit, other
            old = self.pose
            self.pose = compose(self.reference[2], now)
            self.step = between(old, self.pose)
            self.slip = float(np.hypot(*(self.step - moved)[:2]))
        if self.reference is not None:
            away = between(self.reference[2], self.pose)
            if np.hypot(*away[:2]) < NEW_REFERENCE[0] and abs(away[2]) < NEW_REFERENCE[1] and self.fit > NEW_REFERENCE[2]:
                return self.pose
        if len(points) >= MIN_POINTS:
            across = surfaces(points)
            self.reference = points, np.nan_to_num(across), self.pose.copy(), np.isnan(across[:, 0])
        return self.pose

    def match(self, points, guess, expected, trust):
        """Fitted position and the part of the points that lie within 5 cm of a reference point or line."""
        target, across, _, single = self.reference
        if len(points) > USED_POINTS:
            points = points[np.linspace(0, len(points) - 1, USED_POINTS).astype(int)]
        points, near = points.astype(np.float32), target.astype(np.float32)
        length = (near ** 2).sum(1)[None]

        def pairs(now):
            c, s = cos(now[2]), sin(now[2])
            p = points @ np.array(((c, s), (-s, c)), np.float32) + now[:2].astype(np.float32)
            d = (p ** 2).sum(1)[:, None] + length - 2 * p @ near.T
            k = d.argmin(1)
            return p.astype(float), k, d[np.arange(len(k)), k]

        now = guess.copy()
        for reach in REACH:
            p, k, d = pairs(now)
            ok = d < reach ** 2
            if ok.sum() < MIN_POINTS // 2:
                break
            p, k = p[ok], k[ok]
            a, gap = p - now[:2], p - target[k]
            # Points on a surface may slide along it; single points (pillar corners, far tires) may not
            one = single[k]
            m = np.concatenate([across[k][~one], np.tile((1., 0.), (one.sum(), 1)), np.tile((0., 1.), (one.sum(), 1))])
            a = np.concatenate([a[~one], a[one], a[one]])
            e = (np.concatenate([gap[~one], gap[one], gap[one]]) * m).sum(1)
            J = np.stack([m[:, 0], m[:, 1], a[:, 0] * m[:, 1] - a[:, 1] * m[:, 0]], 1)
            w = 1 / (1 + (e / (reach / 3)) ** 2) ** 2 / POINT_ERROR ** 2
            w[(~one).sum():] /= 4           # a single point is seen at a slightly different place every time
            away = now - expected
            away[2] = wrap(away[2])
            step = np.linalg.solve((J * w[:, None]).T @ J + np.diag(trust ** 2),
                                   (J * w[:, None]).T @ e + trust ** 2 * away)
            now = now - step
            if reach <= .15 and np.abs(step).max() < .001:
                break
        p, k, d = pairs(now)
        gap = np.abs(((p - target[k]) * across[k]).sum(1))
        return float(np.where(single[k], d < .05 ** 2, (gap < .05) & (d < .2 ** 2)).mean()), now


def main():
    from collections import deque
    from math import atan2

    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan
    from tf2_ros import TransformBroadcaster

    def seconds(stamp):
        return stamp.sec + 1e-9 * stamp.nanosec

    class ScanOdometryNode(Node):
        def __init__(self):
            super().__init__('scan_odometry')
            self.odometry = ScanOdometry()
            self.wheels, self.waiting = deque(maxlen=100), deque(maxlen=20)
            self.tf = TransformBroadcaster(self)
            self.create_subscription(Odometry, '/odom', self.on_wheels, 50)
            self.create_subscription(LaserScan, '/scan', self.on_scan, 20)

        def on_wheels(self, m):
            p, q = m.pose.pose.position, m.pose.pose.orientation
            a = 2 * atan2(q.z, q.w)
            if self.wheels:
                a = self.wheels[-1][3] + wrap(a - self.wheels[-1][3])       # no jump at 180 degrees
            self.wheels.append((seconds(m.header.stamp), p.x, p.y, a))
            self.work()

        def on_scan(self, scan):
            self.waiting.append(scan)
            self.work()

        def work(self):
            # A scan waits until the wheels have reported up to its time
            while self.waiting and self.wheels and self.wheels[-1][0] >= seconds(self.waiting[0].header.stamp):
                scan = self.waiting.popleft()
                w, t = np.array(self.wheels), seconds(scan.header.stamp)
                r = np.array(scan.ranges)
                a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
                ok = np.isfinite(r)
                x, y, h = self.odometry.update(np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1),
                                               [np.interp(t, w[:, 0], w[:, k]) for k in (1, 2, 3)])
                m = TransformStamped()
                m.header.stamp, m.header.frame_id, m.child_frame_id = scan.header.stamp, 'odom', 'base_link'
                m.transform.translation.x, m.transform.translation.y = float(x), float(y)
                m.transform.rotation.z, m.transform.rotation.w = sin(h / 2), cos(h / 2)
                self.tf.sendTransform(m)

    rclpy.init()
    try:
        rclpy.spin(ScanOdometryNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
