"""Order of the steps when one press of M moves a car to another bay. Pure logic, no ROS or Gazebo.

GO     drive to the bay of the car              ALIGN  drive under it
LIFT   raise it, vision/lift_monitor.py judges  CARRY  drive into the empty bay
LOWER  put it down                              LEAVE  drive out from under it and stop in front

It only tells scripts/drive.py which step is due. A step starts when the one before has really ended;
anything unexpected ends the job with a word for the operator, and nothing goes on by itself.
"""
from collections import namedtuple

STEPS = ('GO', 'ALIGN', 'LIFT', 'CARRY', 'LOWER', 'LEAVE')
METHODS = dict(zip(STEPS, ('reach', 'align', 'lift', 'carry', 'lower', 'leave')))
DRIVES = ('GO', 'CARRY', 'LEAVE')       # follow vision/route_controller.py
READY_WITHIN = 6.                       # s, simulation time: under the car, but it may not be lifted
LIFT_WITHIN, LOWER_WITHIN = 40., 20.    # s; about 7 and 4 are needed
SETTLE = 1.                             # s on the floor before driving out

# route: phase of the route controller, only if it reports about this step, otherwise ''
# align, unseen: phase of the align controller, True if it gave up because it saw no car
# ready: the car above may be lifted; guard: phase of the lift monitor
# busy: the lift moves, is half way up, or something still rests on it although it is down
State = namedtuple('State', 'route align unseen ready guard stopped down carried busy')


class Job:
    def __init__(self):
        self.step = ''

    def start(self, t, carried, under=False):
        """under: stands ready to lift below the car that was chosen, for example after a halted lift and K"""
        self.go('CARRY' if carried else 'LIFT' if under else 'GO', t)

    def go(self, step, t):
        self.step, self.since, self.waiting = step, t, None

    def number(self):
        return f'{STEPS.index(self.step) + 1}/{len(STEPS)}'

    def longer(self, t, condition, seconds):
        """True once a condition has held without a break for some time"""
        if not condition:
            self.waiting = None
        elif self.waiting is None:
            self.waiting = t
        return condition and t - self.waiting > seconds

    def update(self, t, s):
        """Go to the next step if it is due. Returns a word when the job has ended, otherwise ''."""
        word = getattr(self, METHODS[self.step])(t, s)
        if word:
            self.step = ''
        return word

    def drive(self, t, s, then):
        if s.route == 'ARRIVED':
            if not then:
                return 'FINISHED'
            if s.stopped:
                self.go(then, t)
        elif s.route in ('FULL', 'LOST', 'FAILED', 'NOGOAL'):
            return s.route
        return ''

    def lying(self, s):
        """For steps with an empty lift"""
        return '' if s.down and not s.busy else 'LIFT'

    def reach(self, t, s):
        return self.lying(s) or self.drive(t, s, 'ALIGN')

    def align(self, t, s):
        if self.lying(s):
            return 'LIFT'
        if s.align in ('LOST', 'FAILED'):
            return 'NO-CAR' if s.unseen else s.align
        done = s.align == 'DONE'
        if done and s.ready and s.stopped:
            self.go('LIFT', t)
        elif self.longer(t, done, READY_WITHIN):
            return 'ALIGN'
        return ''

    def lift(self, t, s):
        if s.guard in ('REJECT', 'BADLOAD', 'SLIP'):
            return s.guard
        if s.carried and not s.busy:
            self.go('CARRY', t)
        elif t - self.since > LIFT_WITHIN:
            return 'FAILED'
        return ''

    def carry(self, t, s):
        if not s.carried or s.busy:
            return s.guard if s.guard in ('SLIP', 'BADLOAD') else 'FAILED'
        return self.drive(t, s, 'LOWER')

    def lower(self, t, s):
        if self.longer(t, s.down and not s.busy, SETTLE):
            self.go('LEAVE', t)
        elif t - self.since > LOWER_WITHIN:
            return 'FAILED'
        return ''

    def leave(self, t, s):
        return self.lying(s) or self.drive(t, s, '')
