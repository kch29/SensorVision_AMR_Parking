"""ROS 2 node: propose how to drive to the bay that was clicked on the map. Runs in locate mode.

The empty robot stops in front of the bay. With a car on the lift it goes on into the bay if it is empty.

In:   /clicked_point            PointStamped, RViz tool "Publish Point"
      /route/active             Bool, repeated by scripts/drive.py while the robot may drive by itself
      /route/job                String, step of the job (scripts/job_logic.py), empty without one
      /map, /scan, /scan_fixed  walls, everything the LiDARs see, the same without parked cars
      /odom, TF map -> odom -> base_link
      /lift/joints              JointState, a raised lift means that a car is on it
Out:  /route/cmd_vel            Twist, a proposal only. Zero unless /route/active is fresh and true
      /route/state              String: phase, bay, metres left, at-car if the robot is in the bay of the car to move, [step of the job]
      /route/markers            robot, chosen bay and way for RViz
      /route/bays               outlines and names of all bays for RViz, sent once

It never commands the robot itself. scripts/drive.py forwards the proposal and keeps the safety checks.
"""
from collections import deque
import csv
from math import atan2, cos, sin
from pathlib import Path

from geometry_msgs.msg import Point, PointStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Bool, String
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

from route_logic import OLD, Memory, Router, View, WallMap, goal_pose, nearest_bay, plan, to_map
from save_map import read_bays

KEY_TIMEOUT = .5        # seconds
RAISED = .1             # m, scripts/drive.py lets the robot drive only with the lift fully down or up
IN_PLACE = .5           # m from the middle of a bay; the next one is 2.7 m away
LOOKED = 5.5            # seconds of standing without G: a person has looked, things beside the car are forgotten
GREEN, BLUE, RED, SLATE, ORANGE = (.1, .75, .25), (.05, .35, 1.), (.9, .1, .1), (.3, .38, .5), (1., .5, 0.)
TO_CAR = 'GO', 'ALIGN', 'LIFT'          # steps of a job that belong to the bay where the car stands
NAMES = [r['bay'] for r in csv.DictReader(open(Path(__file__).resolve().parent.parent / 'data/bays.csv'))]


def seconds(stamp):
    return stamp.sec + 1e-9 * stamp.nanosec


def marker(name, kind, colour, size, points=(), at=(0., 0., 0.), text='', number=0):
    """size: line width, text height or (x, y, z); at: x, y, heading on the map"""
    m = Marker()
    m.header.frame_id, m.ns, m.id, m.type, m.text = 'map', name, number, kind, text
    m.scale.x, m.scale.y, m.scale.z = map(float, size if isinstance(size, tuple) else (size, size, size))
    m.color.r, m.color.g, m.color.b = map(float, colour)
    m.color.a = 1.
    m.pose.position.x, m.pose.position.y, m.pose.position.z = float(at[0]), float(at[1]), .2
    m.pose.orientation.z, m.pose.orientation.w = sin(at[2] / 2), cos(at[2] / 2)
    m.points = [Point(x=float(x), y=float(y)) for x, y in points]
    return m


def outline(x, y):
    return [(x + 1.3 * i, y + 2.5 * j) for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1), (-1, -1))]


def points_of(scan):
    r = np.array(scan.ranges)
    a = scan.angle_min + np.arange(len(r)) * scan.angle_increment
    ok = np.isfinite(r)
    return np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1)


class RouteController(Node):
    def __init__(self):
        super().__init__('route_controller')
        self.logic, self.bays = Router(), np.array(read_bays(), float)
        self.job = ''                       # step of the job
        self.source = None                  # bay clicked before the goal: the car that M moves
        self.goal = self.walls = self.on_map = self.scan = self.fit = None
        self.places = deque(maxlen=20)      # time, x, y, heading in odom, one for every scan
        self.speed = 0., 0.
        self.held, self.drawn = -1e9, -1e9
        self.lift = -1e9, 0.                # received, height
        self.moved = 0.                     # last time that the robot moved or was allowed to
        self.create_subscription(OccupancyGrid, '/map', self.on_grid,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(LaserScan, '/scan', self.on_scan, 5)
        self.create_subscription(LaserScan, '/scan_fixed', self.on_fixed, 5)
        self.create_subscription(TFMessage, '/tf', self.on_tf, QoSProfile(depth=100))
        self.create_subscription(Odometry, '/odom', self.on_odom, 5)
        self.create_subscription(JointState, '/lift/joints', self.on_lift, 5)
        self.create_subscription(PointStamped, '/clicked_point', self.on_click, 5)
        self.create_subscription(Bool, '/route/active', self.on_active, 5)
        self.create_subscription(String, '/route/job', self.on_job, 20)
        self.command = self.create_publisher(Twist, '/route/cmd_vel', 5)
        self.state = self.create_publisher(String, '/route/state', 5)
        self.markers = self.create_publisher(MarkerArray, '/route/markers', 5)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.plan_view = self.create_publisher(MarkerArray, '/route/bays', latched)
        self.plan_view.publish(self.all_bays())
        self.create_timer(.05, self.update)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_grid(self, m):
        grid = np.array(m.data, np.int8).reshape(m.info.height, m.info.width)
        # The map is shifted by half a cell for AMCL (maps/README.md), far less than NEAR_WALL
        self.walls = WallMap(grid > 50, m.info.resolution, (m.info.origin.position.x, m.info.origin.position.y))

    def on_scan(self, m):
        self.scan = seconds(m.header.stamp), points_of(m)

    def on_fixed(self, m):
        place = next((p for p in self.places if abs(p[0] - seconds(m.header.stamp)) < .001), None)
        if self.walls and self.on_map and place:
            self.fit = self.walls.fit(points_of(m), self.to_map(place[1:]))
        if self.on_map and place and self.scan and abs(self.scan[0] - place[0]) < .001:
            if self.loaded():
                self.logic.memory.see(self.scan[1], self.to_map(place[1:]))
            else:
                self.logic.memory = Memory()

    def on_tf(self, message):
        for m in message.transforms:
            t, q = m.transform.translation, m.transform.rotation
            pose = t.x, t.y, 2 * atan2(q.z, q.w)
            if m.child_frame_id == 'odom':
                self.on_map = pose
            elif m.child_frame_id == 'base_link':
                self.places.append((seconds(m.header.stamp), *pose))

    def on_odom(self, m):
        self.speed = m.twist.twist.linear.x, m.twist.twist.angular.z

    def on_lift(self, m):
        self.lift = self.now(), sum(m.position)

    def loaded(self):
        return self.lift[1] > RAISED

    def on_active(self, m):
        self.held = self.now() if m.data else -1e9

    def on_job(self, m):
        if m.data != self.job:
            self.job = m.data
            self.logic.idle()               # every step starts anew; ARRIVED of the last one must not count
            self.drawn = -1e9

    def target(self):
        return self.source if self.job in TO_CAR else self.goal

    def on_click(self, m):
        if self.logic.phase != 'IDLE' or self.job:
            return self.answer(m.point, 'stop first')
        k = nearest_bay(m.point.x, m.point.y, self.bays)
        if k is None:
            return self.answer(m.point, 'no bay here')
        if k != self.goal:
            self.source, self.goal, self.drawn = self.goal, k, -1e9

    def answer(self, point, text):
        """Show for a moment next to a click why it was not taken"""
        m = marker('answer', Marker.TEXT_VIEW_FACING, RED, 2., at=(point.x, point.y, 0.), text=text)
        m.lifetime.sec = 4
        self.markers.publish(MarkerArray(markers=[m]))

    def all_bays(self):
        lines = [p for x, y, _ in self.bays for a, b in zip(outline(x, y), outline(x, y)[1:]) for p in (a, b)]
        return MarkerArray(markers=[marker('bays', Marker.LINE_LIST, SLATE, .12, lines)] + [
            marker('names', Marker.TEXT_VIEW_FACING, SLATE, 1.1, at=(x, y, 0.), text=name.removeprefix('F1-'), number=k)
            for k, (name, (x, y, _)) in enumerate(zip(NAMES, self.bays))])

    def to_map(self, place):
        a, b, h = self.on_map
        return a + cos(h) * place[0] - sin(h) * place[1], b + sin(h) * place[0] + cos(h) * place[1], h + place[2]

    def view(self):
        now = self.now()
        if not (self.walls and self.on_map and self.places and self.scan) or \
                not (-OLD < now - self.places[-1][0] < OLD and -OLD < now - self.scan[0] < OLD):
            return View(now, None, np.zeros((0, 2)), None)
        t, x, y, a = self.places[-1]
        age, (v, w) = max(0., now - t), self.speed      # carry the position on from the time of the scan
        a += w * age / 2
        return View(now, self.to_map((x + v * age * cos(a), y + v * age * sin(a), a + w * age / 2)),
                    self.scan[1], self.fit)

    def update(self):
        view, speed, turn = self.view(), 0., 0.
        bay = self.target()
        name = NAMES[bay] if bay is not None else '-'
        allowed = 0 <= self.now() - self.held < KEY_TIMEOUT
        if allowed or abs(self.speed[0]) + abs(self.speed[1]) > .02 or self.moved > self.now():
            self.moved = self.now()
        elif self.now() - self.moved > LOOKED:
            self.logic.memory = Memory()
        if not allowed:
            self.logic.idle()
            text = f'IDLE {name}' + ('' if view.pose else '  no position')
        elif bay is None:
            text = 'NOGOAL -'
        elif not 0 <= self.now() - self.lift[0] < 1.:
            self.logic.idle()
            text = f'WAIT {name}  no lift height'
        else:
            if self.logic.phase == 'IDLE' and view.pose:
                self.logic.start(view, self.bays[bay], self.loaded())
            if self.logic.phase == 'IDLE':
                text = f'WAIT {name}  no position'
            else:
                speed, turn = self.logic.step(view)
                text = self.logic.text(view, name)
        m = Twist()
        m.linear.x, m.angular.z = float(speed), float(turn)
        self.command.publish(m)
        if view.pose and self.source is not None and max(np.abs(self.bays[self.source][:2] - view.pose[:2])) < IN_PLACE:
            text += '  at-car'
        self.state.publish(String(data=text + (f' [{self.job}]' if self.job else '')))
        if not 0 <= self.now() - self.drawn < .2:
            self.drawn = self.now()
            self.markers.publish(MarkerArray(markers=self.robot(view.pose) + self.way(view.pose)))

    def robot(self, pose):
        """Body in true size, a longer arrow to the front that is easy to find, and a label"""
        if not pose:
            return [Marker(ns=n, action=Marker.DELETE) for n in ('load', 'robot', 'front', 'label')]
        x, y, a = pose
        car = np.array(((2.3, .94), (2.3, -.94), (-2.3, -.94), (-2.3, .94), (2.3, .94)))
        load = marker('load', Marker.LINE_STRIP, BLUE, .15, to_map(car, pose))
        if not self.loaded():
            load.action = Marker.DELETE
        return [load, marker('robot', Marker.CUBE, BLUE, (2.12, 1.12, .14), at=pose),
                marker('front', Marker.ARROW, BLUE, (5., .5, .3), at=pose),
                marker('label', Marker.TEXT_VIEW_FACING, BLUE, 2., text='AMR',
                       at=(x - 3. * cos(a), y - 2.4 * sin(a), 0.))]

    def way(self, pose):
        if self.goal is None or not pose:
            return []
        legs = self.logic.legs if self.logic.phase != 'IDLE' else plan(pose, self.bays[self.goal], self.loaded())
        x, y = self.bays[self.goal][:2]
        refused = isinstance(legs, str)
        line = marker('way', Marker.LINE_STRIP, GREEN, .25,
                      [pose[:2]] + [(g.x, g.y) for g in legs] if legs and not refused else ())
        if not line.points:
            line.action = Marker.DELETE
        name = NAMES[self.goal]
        car = [marker('car', Marker.LINE_STRIP, ORANGE, .35, outline(*self.bays[self.source][:2])),
               marker('car name', Marker.TEXT_VIEW_FACING, ORANGE, 2.2, text=f'{NAMES[self.source]} car',
                      at=(self.bays[self.source][0], self.bays[self.source][1] + .7 * (
                          goal_pose(self.bays[self.source])[1] - self.bays[self.source][1]), 0.))
               ] if self.source is not None else []
        return car + [marker('goal', Marker.LINE_STRIP, GREEN, .35, outline(x, y)), line,
                marker('goal name', Marker.TEXT_VIEW_FACING, RED if refused else GREEN, 2.2,
                       at=(x, y + .7 * (goal_pose(self.bays[self.goal])[1] - y), 0.),
                       text=name + (' (cannot start here)' if refused else ''))]


def main():
    rclpy.init()
    try:
        rclpy.spin(RouteController())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                                # rclpy has already shut down


if __name__ == '__main__':
    main()
