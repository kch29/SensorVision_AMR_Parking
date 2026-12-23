"""Plan a way along the aisles to a bay and follow it. Pure logic, no ROS; it only proposes a speed.

The robot keeps to the middle of five aisles and two side lanes, stops at every corner and turns on the
spot. It ends STOP_AT in front of the middle of the bay, facing it, where the A key can take over.

TURN     turning on the spot towards the next part of the way
DRIVE    following the line
BLOCKED  something is in the way: stands still and goes on when it is gone. It never drives around
ARRIVED  in front of the bay
LOST     the position is missing or the scan does not fit the map: needs a person
FAILED   cannot start here, was pushed off the way or does not move: needs a person
"""
from collections import namedtuple
from math import atan2, copysign, cos, degrees, hypot, inf, pi, remainder, sin, sqrt

import numpy as np

AISLES = (-36., -18., 0., 18., 36.)     # y of the middle, from the building plan
LANES = (-37.9, 37.9)                   # x of the middle
STOP_AT = 5.4                           # m from the middle of the bay
SPEED, SLOWEST = 1.2, .05               # m/s
TURN = .8                               # rad/s
SPEED_UP, SLOW_DOWN = .8, .5            # m/s2; Gazebo allows 1.0, planning with less leaves a reserve
TURN_CHANGE = .8                        # rad/s2; the wheels slip when a turn starts suddenly
LENGTH, WIDTH = 1.07, .75               # m from the robot centre: its face, and half the way that must be free
BETWEEN_TIRES, SLOW = .65, .3           # the same half way and the speed when leaving a bay: the tires of a car are .71 m away
KEEP, GO_ON = .6, .9                    # m kept free in front, m that must be free to go on
CIRCLE = 1.35                           # m around the centre that must be free to turn (robot corners: 1.20)
CLEAR_FOR = 1.                          # seconds without obstacle before going on
OFF_WAY = .8                            # m beside the line
STUCK_AFTER = 4.                        # seconds of wanting to move without moving
OLD, LOST_AFTER = .6, 3.                # seconds without position or scan: stand still, give up
NEAR_WALL = .3                          # m between a scan point and the walls of the map
MIN_FIT, MIN_POINTS, BAD_FOR = .6, 8, 1.    # share of points that fit, points needed to judge, seconds
JUMP = .4                               # m; AMCL corrects by centimetres, a jump means it was lost before or is now
STRANGE = 10                            # so many points without a wall are allowed: people, things
TOO_CLOSE = 3.                          # m; closer points are people or things: walls and pillars are further from the way
INNER = (41.2, 44.2)                    # x and y inside the outer walls

# End of a straight part, direction of travel, tail first, leaving a bay
Leg = namedtuple('Leg', 'x y heading reverse bay', defaults=(False, False))
View = namedtuple('View', 'time pose points fit')   # pose on the map or None; points in base_link; fit or None


def wrap(a):
    return remainder(a, 2 * pi)


def nearest_bay(x, y, bays):
    """Index of the bay that contains a point of the map, or None. bays: rows of x, y, heading."""
    d = np.abs(np.asarray(bays, float)[:, :2] - (x, y))
    k = int(np.argmin(d.sum(1)))
    return k if d[k, 0] < 1.4 and d[k, 1] < 3.2 else None


def goal_pose(bay):
    """Where the robot stops for a bay: x, y, heading. The bay opens to the nearest aisle."""
    side = copysign(1, aisle_at(bay[1]) - bay[1])
    return bay[0], bay[1] + side * STOP_AT, -side * pi / 2


def aisle_at(y):
    return min(AISLES, key=lambda a: abs(a - y))


def plan(pose, bay):
    """Legs from the robot to the bay, or a text that tells why it cannot start here."""
    x, y, a = pose
    gx, gy, ga = goal_pose(bay)
    if hypot(gx - x, gy - y) < .08 and abs(wrap(ga - a)) < .03:
        return []
    legs, start, goal = [], aisle_at(y), aisle_at(bay[1])
    lane = min(LANES, key=lambda v: abs(v - x))
    along_bays = abs(remainder(a - pi / 2, pi)) < .15
    in_lane = abs(x - lane) < 1.5 and abs(y - start) > .3

    def go(to_x, to_y, *how):
        px, py = (legs[-1].x, legs[-1].y) if legs else line
        if hypot(to_x - px, to_y - py) > .3:
            legs.append(Leg(to_x, to_y, atan2(to_y - py, to_x - px), *how))

    line = x, y
    if in_lane:
        line = lane, y
    elif abs(y - start) > .3 and along_bays:        # in a bay or in front of one: straight to the aisle
        heading = copysign(pi / 2, start - y)
        go(x, start, abs(wrap(heading - a)) > pi / 2, True)
    elif abs(y - start) < 1.5:
        line = x, start
    else:
        return 'not in an aisle and not straight in a bay: drive to an aisle by hand'
    if in_lane or start != goal:
        px = legs[-1].x if legs else line[0]
        side = lane if in_lane else min(LANES, key=lambda v: abs(v - px) + abs(v - gx))
        go(side, start if not in_lane else y)
        go(side, goal)
    go(gx, goal)
    legs.append(Leg(gx, gy, ga))
    return legs


def length(pose, legs):
    points = [pose[:2]] + [(g.x, g.y) for g in legs]
    return sum(hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(points, points[1:]))


class WallMap:
    """Tells how well a scan fits the walls and pillars of the map."""

    def __init__(self, occupied, resolution, origin):
        """occupied: rows x columns, True for wall; origin: x, y of the lower left corner"""
        self.near, self.resolution, self.origin = np.array(occupied, bool), resolution, np.array(origin[:2], float)
        r = round(NEAR_WALL / resolution)
        rows, columns = np.nonzero(occupied)
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy <= r * r:
                    self.near[np.clip(rows + dy, 0, self.near.shape[0] - 1),
                              np.clip(columns + dx, 0, self.near.shape[1] - 1)] = True

    def fit(self, points, pose):
        """Share of points (N x 2 in base_link, without parked cars) close to a wall; None if too few.

        Points that should be pillars also count on their own: next to a long wall nearly all points fit
        even if the robot is metres further along it.
        """
        points = np.asarray(points, float).reshape(-1, 2)
        points = points[np.hypot(points[:, 0], points[:, 1]) > TOO_CLOSE]
        c, s = cos(pose[2]), sin(pose[2])
        p = points @ np.array(((c, s), (-s, c))) + pose[:2]
        k = np.floor((p - self.origin) / self.resolution).astype(int)
        inside = (k >= 0).all(1) & (k[:, 1] < self.near.shape[0]) & (k[:, 0] < self.near.shape[1])
        fits = np.zeros(len(p), bool)
        fits[inside] = self.near[k[inside, 1], k[inside, 0]]
        inner = (np.abs(p) < INNER).all(1)
        return min((float(fits[g].mean()) if (~fits[g]).sum() > STRANGE else 1.
                    for g in (inner, np.ones(len(p), bool)) if g.sum() >= MIN_POINTS), default=None)


def free_ahead(points, way, width=WIDTH):
    """Metres free in front of the robot face; way: 1 forward, -1 backward. One stray point does not count."""
    p = np.asarray(points, float).reshape(-1, 2)
    d = np.sort(p[(np.abs(p[:, 1]) < width) & (p[:, 0] * way > LENGTH), 0] * way)
    return float(d[1] - LENGTH) if len(d) > 1 else inf


def free_around(points):
    p = np.asarray(points, float).reshape(-1, 2)
    return bool((np.hypot(p[:, 0], p[:, 1]) < CIRCLE).sum() < 2)


class Router:
    """step() is called about 20 times a second while the robot may drive, idle() otherwise."""

    def __init__(self):
        self.legs, self.phase, self.note = None, 'IDLE', ''
        self.last = None

    def idle(self):
        self.legs, self.phase, self.note, self.last = None, 'IDLE', '', None
        return 0., 0.

    def start(self, view, bay):
        self.v = self.w = 0.
        self.last = self.seen = self.fits = self.moved = view.time
        self.place = self.before = view.pose
        self.blocked = -inf
        legs = plan(view.pose, bay)
        if isinstance(legs, str):
            return self.end('FAILED', legs)
        self.legs, self.phase = legs, 'TURN'
        return 0., 0.

    def end(self, phase, note):
        self.phase, self.note, self.v, self.w = phase, note, 0., 0.
        return 0., 0.

    def left(self, pose):
        """Metres still to drive"""
        return length(pose, self.legs) if self.legs else 0.

    def step(self, view):
        if self.phase in ('ARRIVED', 'LOST', 'FAILED'):
            return 0., 0.
        dt = min(.2, max(0., view.time - self.last))
        self.last = view.time
        if view.pose is None:
            self.v = self.w = 0.
            if view.time - self.seen > LOST_AFTER:
                return self.end('LOST', 'no position or no scan')
            return 0., 0.
        self.seen = view.time
        if self.before and hypot(view.pose[0] - self.before[0], view.pose[1] - self.before[1]) > JUMP + 2 * SPEED * dt:
            return self.end('LOST', 'the position jumped')
        self.before = view.pose
        if view.fit is None or view.fit >= MIN_FIT:
            self.fits = view.time
        elif view.time - self.fits > BAD_FOR:
            return self.end('LOST', f'only {view.fit * 100:.0f}% of the scan fits the map')
        if not self.legs:
            return self.end('ARRIVED', '')

        x, y, a = view.pose
        leg = self.legs[0]
        c, s = cos(leg.heading), sin(leg.heading)
        left = (leg.x - x) * c + (leg.y - y) * s
        side = (y - leg.y) * c - (x - leg.x) * s        # + is left of the line
        nose = leg.heading + (pi if leg.reverse else 0)
        way = -1 if leg.reverse else 1
        if self.phase != 'TURN' and left < .015:
            self.legs.pop(0)
            self.v = self.w = 0.
            if not self.legs:
                return self.end('ARRIVED', '')
            self.phase = 'TURN'
            return 0., 0.
        if abs(side) > OFF_WAY + (.7 if len(self.legs) > 1 and left > 3 else 0):
            return self.end('FAILED', f'{abs(side):.1f} m beside the way')

        off = wrap(nose - a)
        turning = abs(off) > (.012 if self.phase == 'TURN' else .5)
        gap = free_ahead(view.points, way, BETWEEN_TIRES if leg.bay else WIDTH)
        free = free_around(view.points) if turning else gap > (GO_ON if self.phase == 'BLOCKED' else KEEP)
        if not free:
            self.blocked = view.time
        if view.time - self.blocked < CLEAR_FOR:
            self.phase, self.v, self.w, self.moved = 'BLOCKED', 0., 0., view.time
            self.note = 'something close to the robot' if turning else f'something in the way, {gap:.1f} m'
            return 0., 0.
        self.note = ''
        if turning:
            self.phase, self.v = 'TURN', 0.
            aim = copysign(min(TURN, sqrt(TURN_CHANGE * abs(off)), 2 * abs(off) + .02), off)
        else:
            self.phase = 'DRIVE'
            aim = max(-.4, min(.4, 1.5 * wrap(nose - max(-.35, min(.35, .5 * side)) - a)))
            speed = max(SLOWEST, min(SLOW if leg.bay else SPEED, sqrt(2 * SLOW_DOWN * max(0., left - .04))))
            speed = min(speed, sqrt(2 * SLOW_DOWN * max(0., gap - KEEP)))
            self.v = min(speed, self.v + SPEED_UP * dt)
        change = TURN_CHANGE * dt * (1 if turning else 2)
        self.w += max(-change, min(change, aim - self.w))

        px, py, pa = self.place
        if hypot(x - px, y - py) > .03 or abs(wrap(a - pa)) > .02:
            self.place, self.moved = view.pose, view.time
        elif view.time - self.moved > STUCK_AFTER:
            return self.end('FAILED', 'does not move')
        return way * self.v, self.w

    def text(self, view, name):
        where = f'  {self.left(view.pose):.1f} m left' if view.pose and self.legs else ''
        return f'{self.phase} {name}{where}' + (f'  {self.note}' if self.note else '')


def describe(pose):
    return f'({pose[0]:.2f}, {pose[1]:.2f}, {degrees(pose[2]):.1f} deg)'
