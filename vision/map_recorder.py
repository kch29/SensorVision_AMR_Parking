"""ROS 2 node: keep the scans of a mapping drive for save_map.py.

In:   /scan, TF (map -> odom -> base_link)
Out:  results/map_drive.npz, updated every few seconds. A new mapping run starts a new file.
"""
from collections import deque
from math import atan2
import os
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from map_refiner import Drive

FILE = Path(__file__).resolve().parent.parent / 'results/map_drive.npz'


class MapRecorder(Node):
    def __init__(self):
        super().__init__('map_recorder')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.waiting = deque(maxlen=50)     # scans whose position is not known yet
        self.drive, self.saved = Drive(), 0
        self.create_subscription(LaserScan, '/scan', self.on_scan, 20)
        self.create_timer(.1, self.collect)
        self.create_timer(5., self.save)

    def on_scan(self, scan):
        self.waiting.append(scan)

    def position(self, frame, stamp):
        t = self.tf.lookup_transform(frame, 'base_link', stamp).transform
        return t.translation.x, t.translation.y, 2 * atan2(t.rotation.z, t.rotation.w)

    def collect(self):
        while self.waiting:
            scan = self.waiting[0]
            stamp = Time.from_msg(scan.header.stamp)
            try:
                odometry, slam = self.position('odom', stamp), self.position('map', stamp)
            except TransformException:
                return                      # try again; the oldest scan is dropped when the queue is full
            self.waiting.popleft()
            r = np.array(scan.ranges)
            a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
            ok = np.isfinite(r)
            self.drive.add(np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1), odometry, slam)

    def save(self):
        if len(self.drive.points) == self.saved:
            return
        self.saved = len(self.drive.points)
        FILE.parent.mkdir(exist_ok=True)
        part = FILE.with_name('map_drive_part.npz')
        self.drive.save(part)
        os.replace(part, FILE)              # never leaves a half written file


def main():
    rclpy.init()
    try:
        rclpy.spin(MapRecorder())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
