"""Decide how to drive under the tracked car. Pure logic, no ROS; it only proposes a speed.

ALIGN  follow the car's centre line to STAGE, in front of the car
CHECK  stand still until position, angle and four tires were good several times in a row
ENTER  drive in with small corrections, slowly at the end
DONE   car centre reached and confirmed
BACK   leave straight along the centre line, then ALIGN again (at most MAX_RETRIES times)
FAILED / LOST need a person
"""
from dataclasses import dataclass
from math import atan2, degrees, hypot, radians

STAGE = 3.6             # m from the car centre; the robot's nose is still in front of the bumper
RESTART = 5.4           # back out to here before trying again
SLOW = .30              # last metres at creep speed
SPEED, CREEP = .20, .05
ENTER_SIDE, ENTER_ANGLE, ENTER_COUNT = .015, radians(.5), 5
ABORT_SIDE, ABORT_ANGLE = .030, radians(1.5)
STOP_WITHIN, DONE_WITHIN = .010, .020
PAUSE_AFTER, LOST_AFTER = .6, 3.0      # seconds without seeing the car
MAX_HEADING = .30       # rad; well below MAX_ANGLE in tire_fit.py, or the car is lost while turned
MAX_RETRIES = 3
MOVED_BY_HAND = .10


def clip(v, limit):
    return max(-limit, min(limit, v))


@dataclass
class View:
    """What the controller knows right now."""
    t: float            # time
    distance: float     # to the car centre along its centre line
    side: float         # robot's offset from the centre line, + is left
    angle: float        # robot heading relative to the car, + is turned left
    tires: int          # tires in the last sighting
    sighting: float     # time stamp of the last sighting
    speed: float        # measured robot speed (m/s plus rad/s)
    clear_front: bool = True
    clear_rear: bool = True
    target: int = 0     # changes when the detector picked another car


class Aligner:
    def __init__(self):
        self.phase, self.note = 'ALIGN', ''
        self.retries = 0
        self.good = self.bad = 0
        self.checked = None
        self.left_at = None            # position when the key was released
        self.target = None             # car being approached
        self.blind_since = None

    def restart(self):
        self.__init__()

    def idle(self, view):
        """Key not held: propose nothing, but remember where we were."""
        self.blind_since = None
        if self.left_at is None:
            self.left_at = (view.distance, view.side) if view else (1e9, 0)
        return 0., 0.

    def blind(self, t):
        """Key held but there is no car position at all."""
        if self.blind_since is None:
            self.blind_since = t
        self.note = 'waiting to see the car'
        if t - self.blind_since > LOST_AFTER and self.phase != 'FAILED':
            self.go('LOST', 'car not seen')
        return 0., 0.

    def go(self, phase, note=''):
        self.phase, self.note = phase, note
        self.good = self.bad = 0
        self.checked = None

    def retry(self, why):
        if self.retries >= MAX_RETRIES:
            self.go('FAILED', f'{why}, {MAX_RETRIES} retries used')
        else:
            self.retries += 1
            self.go('BACK', f'{why}, retry {self.retries}')

    def step(self, v):
        """Key held. Returns proposed (forward speed, turn rate)."""
        if self.left_at is not None:
            moved = hypot(v.distance - self.left_at[0], v.side - self.left_at[1]) > MOVED_BY_HAND
            if moved or self.phase in ('FAILED', 'LOST'):
                self.restart()
            self.left_at = None
        self.blind_since = None
        if self.target is None:
            self.target = v.target
        if v.target != self.target and self.phase != 'FAILED':
            self.go('LOST', 'another car was detected')
        if self.phase in ('FAILED', 'LOST'):
            return 0., 0.
        age = v.t - v.sighting
        if age > LOST_AFTER:
            self.go('LOST', 'car not seen')
            return 0., 0.
        if age > PAUSE_AFTER:
            self.note = 'waiting to see the car'
            return 0., 0.
        speed, turn = getattr(self, self.phase.lower())(v)
        if speed > 0 and not v.clear_front or speed < 0 and not v.clear_rear:
            self.note = 'something in the way'
            return 0., 0.
        if self.note in ('something in the way', 'waiting to see the car'):
            self.note = ''
        return speed, turn

    @staticmethod
    def follow_line(v, speed, reach, max_heading, max_turn):
        """Turn towards the centre line; `reach` is the distance over which an offset fades."""
        direction = 1 if speed >= 0 else -1
        wanted = clip(-direction * atan2(v.side, reach), max_heading)
        return clip(1.5 * (wanted - v.angle), max_turn), wanted

    def align(self, v):
        if v.distance < STAGE - .15:
            self.go('BACK', 'too close to line up')
            return 0., 0.
        left = v.distance - STAGE
        if left < .01:
            self.go('CHECK')
            return 0., 0.
        # Straighten up over the last stretch so that the robot arrives parallel to the car
        reach = .45 if left > .5 else .7
        turn, wanted = self.follow_line(v, 1, reach, min(MAX_HEADING, .08 + left), .35)
        speed = min(SPEED, max(.04, .6 * left))
        if abs(wanted - v.angle) > .20:
            speed = 0.                                     # turn on the spot first
        return speed, turn

    def check(self, v):
        if v.speed > .01 or v.sighting == self.checked:
            turn = clip(-.8 * v.angle, .05) if abs(v.angle) > ENTER_ANGLE / 2 else 0.
            return 0., turn if abs(v.side) <= ENTER_SIDE else 0.
        self.checked = v.sighting
        if v.tires == 4 and abs(v.side) <= ENTER_SIDE and abs(v.angle) <= ENTER_ANGLE:
            self.good += 1
            if self.good >= ENTER_COUNT:
                self.go('ENTER')
        else:
            self.good = 0
            self.bad += 1
            if self.bad >= 25:
                self.retry(f'not lined up ({v.side * 1000:+.0f} mm, {degrees(v.angle):+.1f} deg, {v.tires} tires)')
        turn = clip(-.8 * v.angle, .05) if abs(v.angle) > ENTER_ANGLE / 2 else 0.
        return 0., turn if abs(v.side) <= ENTER_SIDE else 0.

    def enter(self, v):
        if abs(v.side) > ABORT_SIDE or abs(v.angle) > ABORT_ANGLE:
            self.retry(f'drifted off ({v.side * 1000:+.0f} mm, {degrees(v.angle):+.1f} deg)')
            return 0., 0.
        if abs(v.distance) < STOP_WITHIN:
            self.go('DONE')
            return 0., 0.
        turn, _ = self.follow_line(v, 1, 1.0, .015, .05)
        if v.distance < 0:
            return -CREEP, 0.
        return (SPEED if v.distance > SLOW else CREEP), turn

    def done(self, v):
        ok = abs(v.distance) < DONE_WITHIN and abs(v.side) < ABORT_SIDE and v.tires == 4
        if abs(v.distance) >= DONE_WITHIN:
            self.go('ENTER')
        self.note = 'ready to lift' if ok else 'confirming'
        return 0., 0.

    def back(self, v):
        if v.distance >= RESTART:
            self.go('ALIGN')
            return 0., 0.
        if v.distance < STAGE:                             # still under the car: stay parallel
            turn, _ = self.follow_line(v, -1, 1.0, .015, .05)
        else:
            turn, _ = self.follow_line(v, -1, .8, .15, .2)
        return -SPEED, turn
