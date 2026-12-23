"""Plan a way along the aisles to a bay and follow it. Pure logic, no ROS; it only proposes a speed.

The robot keeps to the middle of five aisles and two side lanes, stops at every corner and turns on the
spot. It ends STOP_AT in front of the middle of the bay, facing it, where the A key can take over.
With a car on the lift it is slower, keeps free the space of the car, and goes on into the bay if it is empty.

TURN     turning on the spot towards the next part of the way
DRIVE    following the line
BLOCKED  something is in the way: stands still and goes on when it is gone. It never drives around
CHECK    with a car, in front of the bay: looks whether the bay is empty
ARRIVED  in front of the bay, or with a car in the middle of it
FULL     something stands in the bay: does not drive in, another bay can be chosen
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

# With a car on the lift. The car reaches 2.30 m to the front and .94 m to the side of the robot centre
OWN_CAR = (2.0, 1.15)                   # m; points this close are the tires of the carried car (as in scan_odometry.py)
ENTER = .2                              # m/s into the bay
KEEP_IN, GO_ON_IN = .25, .35            # KEEP and GO_ON in the bay: a pillar behind it may be .41 m from the bumper
OFF_BAY, CROOKED = .25, .12             # m and rad off the line in a bay; the next car is about .75 m away
OFF_AISLE = 1.                          # m from the middle of the aisle where a turn may start
CHECK_FOR, IN_BAY = 1.5, 4              # seconds of looking, points that make a bay full (a car shows 26 and more)
BAY = (2.45, 1.23)                      # half length and width in which these points count
VISIBLE = .75                           # rad either side of straight ahead of each LiDAR, surely free of the own tires
LIDAR = 1.08                            # m from the robot centre
REMEMBER = 8.                           # m around the robot

Size = namedtuple('Size', 'length width speed turn speed_up slow_down turn_change circle')
EMPTY = Size(LENGTH, WIDTH, SPEED, TURN, SPEED_UP, SLOW_DOWN, TURN_CHANGE, CIRCLE)
LOADED = Size(2.35, 1.15, .8, .4, .4, .4, .4, 2.6)      # gentle, so that the car does not slip on the pads

# End of a straight part, direction of travel, tail first, leaving a bay, entering a bay
Leg = namedtuple('Leg', 'x y heading reverse bay enter', defaults=(False, False, False))
View = namedtuple('View', 'time pose points fit')   # pose on the map or None; points in base_link; fit or None


def wrap(a):
    return remainder(a, 2 * pi)


def nearest_bay(x, y, bays):
    """Index of the bay that contains a point of the map, or None. bays: rows of x, y, heading."""
    d = np.abs(np.asarray(bays, float)[:, :2] - (x, y))
    k = int(np.argmin(d.sum(1)))
    return k if d[k, 0] < 1.4 and d[k, 1] < 3.2 else None


def goal_pose(bay, loaded=False):
    """Where the robot stops for a bay: x, y, heading. With a car in the middle, otherwise in front of it.

    The bay opens to the nearest aisle.
    """
    side = copysign(1, aisle_at(bay[1]) - bay[1])
    return bay[0], bay[1] + (0 if loaded else side * STOP_AT), -side * pi / 2


def aisle_at(y):
    return min(AISLES, key=lambda a: abs(a - y))


def plan(pose, bay, loaded=False):
    """Legs from the robot to the bay, or a text that tells why it cannot start here."""
    x, y, a = pose
    gx, gy, ga = goal_pose(bay, loaded)
    if hypot(gx - x, gy - y) < .08 and abs(wrap(ga - a)) < .03:
        return []
    legs, start, goal = [], aisle_at(y), aisle_at(bay[1])
    reach = OFF_AISLE if loaded else 1.5
    lane = min(LANES, key=lambda v: abs(v - x))
    along_bays = abs(remainder(a - pi / 2, pi)) < .15
    in_lane = abs(x - lane) < reach and abs(y - start) > .3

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
    elif abs(y - start) < reach:
        line = x, start
    else:
        return 'not in an aisle and not straight in a bay: drive to an aisle by hand'
    if in_lane or start != goal:
        px = legs[-1].x if legs else line[0]
        side = lane if in_lane else min(LANES, key=lambda v: abs(v - px) + abs(v - gx))
        go(side, start if not in_lane else y)
        go(side, goal)
    go(gx, goal)
    legs.append(Leg(*goal_pose(bay)))
    if loaded:
        legs.append(Leg(gx, gy, ga, enter=True))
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


def free_ahead(points, way, width=WIDTH, length=LENGTH):
    """Metres free in front of the robot face or bumper; way: 1 forward, -1 backward. One stray point does not count."""
    p = np.asarray(points, float).reshape(-1, 2)
    d = np.sort(p[(np.abs(p[:, 1]) < width) & (p[:, 0] * way > length), 0] * way)
    return float(d[1] - length) if len(d) > 1 else inf


def free_around(points, circle=CIRCLE):
    p = np.asarray(points, float).reshape(-1, 2)
    return bool((np.hypot(p[:, 0], p[:, 1]) < circle).sum() < 2)


def to_map(points, pose):
    c, s = cos(pose[2]), sin(pose[2])
    return points @ np.array(((c, s), (-s, c))) + pose[:2]


def to_robot(points, pose):
    c, s = cos(pose[2]), sin(pose[2])
    return (points - pose[:2]) @ np.array(((c, -s), (s, c)))


def not_own(points):
    """Points without the tires of the carried car"""
    p = np.asarray(points, float).reshape(-1, 2)
    return p[(np.abs(p) > OWN_CAR).any(1)]


def in_bay(points, pose, bay):
    """Number of points inside a bay"""
    d = np.abs(to_map(np.asarray(points, float).reshape(-1, 2), pose) - bay[:2])
    return int(((d[:, 0] < BAY[1]) & (d[:, 1] < BAY[0])).sum())


def visible(points):
    """True where the LiDARs can see past the tires of the carried car. Beside the robot they never can."""
    ahead = np.abs(points[:, 0]) - LIDAR
    return (ahead > 0) & (np.abs(points[:, 1]) < np.tan(VISIBLE) * ahead)


class Memory:
    """Things seen around the robot, on the map, kept while the carried car hides them.

    A turn sweeps mostly over places that no LiDAR sees at that moment. A thing is forgotten only when its
    place is seen to be free. Someone who walks up from the side is still not noticed.
    """

    def __init__(self):
        self.points = np.zeros((0, 2))

    def see(self, points, pose):
        """points: the whole scan in base_link; pose: robot on the map at that moment"""
        points = not_own(points)
        nearest = np.full(360, inf)
        np.minimum.at(nearest, self.beam(points), np.hypot(*points.T))
        old = to_robot(self.points, pose)
        away, beam = np.hypot(*old.T), self.beam(old)
        nearest = np.minimum(nearest, np.minimum(np.roll(nearest, 1), np.roll(nearest, -1)))
        keep = (away < REMEMBER) & ~(visible(old) & (nearest[beam] > away - .2))
        new = points[visible(points) & (np.hypot(*points.T) < REMEMBER)]
        both = np.vstack([self.points[keep], to_map(new, pose)])
        self.points = np.unique(np.round(both / .05), axis=0) * .05

    @staticmethod
    def beam(points):
        return np.floor(np.degrees(np.arctan2(points[:, 1], points[:, 0]))).astype(int) % 360

    def around(self, pose):
        """Remembered points in base_link"""
        return not_own(to_robot(self.points, pose))


class Router:
    """step() is called about 20 times a second while the robot may drive, idle() otherwise."""

    def __init__(self):
        self.legs, self.phase, self.note = None, 'IDLE', ''
        self.last, self.turning = None, False
        self.memory = Memory()          # filled by the caller for every scan while a car is carried

    def idle(self):
        self.legs, self.phase, self.note, self.last = None, 'IDLE', '', None
        return 0., 0.

    def start(self, view, bay, loaded=False):
        self.v = self.w = 0.
        self.last = self.seen = self.fits = self.moved = view.time
        self.place = self.before = view.pose
        self.blocked = -inf
        self.bay, self.loaded, self.size = bay, loaded, LOADED if loaded else EMPTY
        legs = plan(view.pose, bay, loaded)
        if isinstance(legs, str):
            return self.end('FAILED', legs)
        # In a bay the car must not turn on the spot, there are cars beside it
        self.legs, self.phase = legs, 'DRIVE' if loaded and legs and legs[0].bay else 'TURN'
        return 0., 0.

    def end(self, phase, note):
        self.phase, self.note, self.v, self.w = phase, note, 0., 0.
        return 0., 0.

    def left(self, pose):
        """Metres still to drive"""
        return length(pose, self.legs) if self.legs else 0.

    def step(self, view):
        if self.phase in ('ARRIVED', 'FULL', 'LOST', 'FAILED'):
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

        size, points = self.size, not_own(view.points) if self.loaded else view.points
        if self.phase == 'CHECK':
            self.moved = view.time
            if view.time - self.arrived > .5:
                self.found = max(self.found, in_bay(points, view.pose, self.bay))
            if view.time - self.arrived < CHECK_FOR:
                return 0., 0.
            if self.found >= IN_BAY:
                return self.end('FULL', 'something stands in the bay')
            self.phase = 'TURN'

        x, y, a = view.pose
        leg = self.legs[0]
        narrow = self.loaded and (leg.bay or leg.enter)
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
            self.phase, self.arrived, self.found = 'CHECK' if self.legs[0].enter else 'TURN', view.time, 0
            return 0., 0.
        if abs(side) > (OFF_BAY if narrow else OFF_WAY + (.7 if len(self.legs) > 1 and left > 3 else 0)):
            return self.end('FAILED', f'{abs(side):.1f} m beside the way')

        off = wrap(nose - a)
        turning = self.turning = abs(off) > (.012 if self.phase == 'TURN' or self.phase == 'BLOCKED' and self.turning else .5)
        if narrow and abs(off) > CROOKED:
            return self.end('FAILED', f'{degrees(abs(off)):.0f} deg crooked in the bay')
        keep, go_on = (KEEP_IN, GO_ON_IN) if leg.enter else (KEEP, GO_ON)
        gap = free_ahead(points, way, BETWEEN_TIRES if leg.bay and not self.loaded else size.width, size.length)
        hidden = False
        if turning:
            free = free_around(points, size.circle)
            if free and self.loaded:
                hidden = not free_around(self.memory.around(view.pose), size.circle)
                free = not hidden
        else:
            free = gap > (go_on if self.phase == 'BLOCKED' else keep)
        if not free:
            self.blocked = view.time
        if view.time - self.blocked < CLEAR_FOR:
            self.phase, self.v, self.w, self.moved = 'BLOCKED', 0., 0., view.time
            if hidden:
                self.note = 'something was seen beside the car: look, press a key, G again after 6 s'
            elif free and self.note:
                pass                    # gone, waiting for CLEAR_FOR
            else:
                self.note = 'something close to the robot' if turning else f'something in the way, {gap:.1f} m'
            return 0., 0.
        self.note = ''
        if turning:
            self.phase, self.v = 'TURN', 0.
            aim = copysign(min(size.turn, sqrt(size.turn_change * abs(off)), 2 * abs(off) + .02), off)
        else:
            self.phase = 'DRIVE'
            aim = max(-.4, min(.4, 1.5 * wrap(nose - max(-.35, min(.35, .5 * side)) - a)))
            top = ENTER if leg.enter else SLOW if leg.bay else size.speed
            speed = max(SLOWEST, min(top, sqrt(2 * size.slow_down * max(0., left - .04))))
            speed = min(speed, sqrt(2 * size.slow_down * max(0., gap - keep)))
            self.v = min(speed, self.v + size.speed_up * dt)
        change = size.turn_change * dt * (1 if turning else 2)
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
