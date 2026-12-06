'''scenarios.py

   each case is keyframes (time, fields), fields not set carry over from
   the keyframe before

      x y z     pelvis position from the bar (midpoint of the bars), m
      pitch     pelvis lean about world y, rad, + leans forward
      sl sr     left right shoulder roll goal, outward +
      ly lz     left grip offset, out along the bar and up, m
      ry rz     right grip offset, out along the bar and up, m

   each field is a cubic spline through its keyframes (Trajectories 2.3),
   interior knots get the average velocity of their neighbors, the ends
   and any knot that starts or ends a hold get velocity 0

'''

import inspect
import numpy as np

from utils.TransformHelpers     import *
from utils.TrajectoryUtils      import spline
from muscleup.robot             import *

FIELDS = ('x', 'y', 'z', 'pitch', 'sl', 'sr', 'ly', 'lz', 'ry', 'rz')

# body waypoints, center of mass kept under or over the bar
HANG    = dict(x=-0.03, y=0.0, z=-0.73, pitch= 0.00)
PULL    = dict(x=-0.11, y=0.0, z=-0.45, pitch=-0.20)
DIP     = dict(x=-0.10, y=0.0, z=-0.15, pitch= 0.00)
SUPPORT = dict(x=-0.09, y=0.0, z= 0.12, pitch= 0.30)

# both grips on one bar, elbows tucked
EVEN  = dict(sl=TUCK, sr=TUCK, ly=0.0, lz=0.0, ry=0.0, rz=0.0)

class Scenario():
    def __init__(self, name, knots, about, notes=()):
        # knots [(time, {field: value})], notes [(time, text)]
        self.name  = name
        self.about = about
        self.notes = list(notes)
        vals = dict(HANG, **EVEN)
        (self.T, rows) = ([], [])
        for (t, kf) in knots:
            vals = dict(vals, **kf)
            self.T.append(t)
            rows.append([vals[f] for f in FIELDS])
        self.P      = np.array(rows)
        self.period = self.T[-1]

        # slider support: knots the height sliders move, feedforward rates
        # of the sliders that move every knot, typewriter swing pattern
        self.bottom_knots = []
        self.top_knots    = []
        self.dzdot  = 0.0                      # bar offset rate
        self.wdot   = 0.0                      # hand spacing rate
        self.ydot   = 0.0                      # side-to-side amplitude rate
        self.yunit  = np.zeros(len(knots))     # pelvis y per unit amplitude, per knot
        self.sliders = []                      # (key, label, lo, hi, start) for the window

    def heights(self, bottom, top):
        # bottom and top knot heights
        z = FIELDS.index('z')
        self.P[self.bottom_knots, z] = bottom
        self.P[self.top_knots,    z] = top

    def offset(self, dz, dzdot=0.0):
        # bar offset, right bar dz/2 up and left dz/2 down, so pelvis
        # heights stay relative to the bars' midpoint
        self.P[:, FIELDS.index('lz')] = -dz/2
        self.P[:, FIELDS.index('rz')] =  dz/2
        self.dzdot = dzdot

    def spacing(self, w, wdot=0.0):
        # hand spacing, each hand w/2 from center along the bar
        self.P[:, FIELDS.index('ly')] = w/2 - WIDTH
        self.P[:, FIELDS.index('ry')] = w/2 - WIDTH
        self.wdot = wdot

    def shift(self, a, adot=0.0):
        # side-to-side amplitude, pelvis y = a * pattern (world y, + toward
        # the robot's left)
        self.P[:, FIELDS.index('y')] = a * self.yunit
        self.ydot = adot

    def knob(self, values, rates):
        # slider values into the keyframes, slider rates are feedforward
        if 'bottom' in values:
            self.heights(values['bottom'], values['top'])
        if 'offset' in values:
            self.offset(values['offset'], rates['offset'])
        if 'spacing' in values:
            self.spacing(values['spacing'], rates['spacing'])
        if 'sideways' in values:
            self.shift(values['sideways'], rates['sideways'])

    def vel(self, k, P):
        # knot velocity: average of the neighbors, 0 at the ends and holds
        T = self.T
        if k == 0 or k == len(T) - 1:
            return np.zeros(P.shape[1])
        v = (P[k+1] - P[k-1]) / (T[k+1] - T[k-1])
        hold = (P[k] == P[k-1]) | (P[k] == P[k+1])
        return np.where(hold, 0.0, v)

    def curve(self, t, P):
        # spline through the knot rows P at t, looping
        t = t % self.period
        k = next(k for k in range(len(self.T) - 1) if t <= self.T[k+1])
        return spline(t - self.T[k], self.T[k+1] - self.T[k],
                      P[k], P[k+1], self.vel(k, P), self.vel(k+1, P))

    def target(self, t):
        # ik targets at t
        (s, sdot) = self.curve(t, self.P)
        (f, fd) = (dict(zip(FIELDS, s)), dict(zip(FIELDS, sdot)))
        u = self.curve(t, self.yunit[:, None])[0][0] if self.ydot else 0.0
        hand  = {'left':  PBAR + pxyz(0,  WIDTH + f['ly'], f['lz']),
                 'right': PBAR + pxyz(0, -WIDTH - f['ry'], f['rz'])}
        vhand = {'left':  vxyz(0,  fd['ly'] + self.wdot/2, fd['lz'] - self.dzdot/2),
                 'right': vxyz(0, -fd['ry'] - self.wdot/2, fd['rz'] + self.dzdot/2)}
        return {'pd':    PBAR + pxyz(f['x'], f['y'], f['z']),
                'vd':    vxyz(fd['x'], fd['y'] + self.ydot * u, fd['z']),
                'Rd':    Roty(f['pitch']),
                'wd':    ny() * fd['pitch'],
                'hand':  hand, 'vhand': vhand,
                'qgoal': joint_goal(f['sl'], f['sr']),
                'bars':  bars(f)}

    def note(self, t0, t1):
        # notes in (t0, t1]
        (a, b) = (t0 % self.period, t1 % self.period)
        return [txt for (tn, txt) in self.notes if (a < tn <= b) or (b < a and (tn > a or tn <= b))]

def bars(f):
    # one bar if the grips are level, else one short bar per hand
    if abs(f['lz'] - f['rz']) < 1e-6:
        return [(PBAR + pxyz(0, 0, f['lz']), 1.2)]
    return [(PBAR + pxyz(0,  0.36, f['lz']), 0.56),
            (PBAR + pxyz(0, -0.36, f['rz']), 0.56)]

#
#   Muscle-up  (demo 1)
#
# pelvis heights where the elbows reach the lockout, measured offline
BOTTOM_REACH = -0.80
TOP_REACH    =  0.21

# default heights, arms near straight but in reach
BOTTOM = -0.78
TOP    =  0.19

# bar offset slider range, past this the joints start to oscillate
OFFSET_MAX = 0.40

# hand spacing slider range, total grip width, outside this the joints
# oscillate (narrow) or the grip itself can't be reached (wide)
SPACING_MIN = 0.25
SPACING_MAX = 0.85

# where the pelvis stops (bottom, top) vs hand spacing, measured offline
STOPW  = (0.25,   0.30,   0.35,   0.44,   0.50,   0.60,   0.70,   0.80,   0.85)
STOPLO = (-0.792, -0.792, -0.790, -0.780, -0.771, -0.746, -0.709, -0.651, -0.606)
STOPHI = (0.203,  0.203,  0.201,  0.193,  0.184,  0.161,  0.126,  0.072,  0.032)

def reach_limits(spacing=2*WIDTH, offset=0.0):
    # readout reach limits, shifted by the spacing's stop heights and in by
    # half the bar offset (the far bar)
    lo = BOTTOM_REACH + np.interp(spacing, STOPW, STOPLO) - np.interp(2*WIDTH, STOPW, STOPLO)
    hi = TOP_REACH    + np.interp(spacing, STOPW, STOPHI) - np.interp(2*WIDTH, STOPW, STOPHI)
    return (lo + abs(offset)/2, hi - abs(offset)/2)

def muscleup(bottom=BOTTOM, top=TOP, offset=0.0, spacing=2*WIDTH):
    '''muscle-up, bottom and top set hang and support heights, offset
       raises the right bar offset/2 and lowers the left bar offset/2,
       spacing is the distance between the hands along the bar'''
    sc = Scenario('muscleup', [
        (0.0, HANG), (1.5, HANG),                 # hold bottom
        (3.5, PULL), (5.0, DIP),                  # pull, transition
        (6.5, SUPPORT), (8.5, SUPPORT),           # press, hold top
        (10.0, DIP), (11.5, PULL), (13.0, HANG)], # lower
        'The muscle-up: hang, pull, transition, press to support, lower.',
        notes=[(1.5, 'pull'), (3.5, 'transition'), (5.0, 'press'),
               (6.5, 'support hold'), (8.5, 'lower')])
    sc.bottom_knots = [0, 1, 8]                   # hang knots
    sc.top_knots    = [4, 5]                      # support knots
    sc.heights(bottom, top)
    sc.offset(offset)
    sc.spacing(spacing)
    sc.sliders = [('bottom',  'bottom (hang) pelvis z, m',      -1.20,       -0.50,       bottom),
                  ('top',     'top (support) pelvis z, m',      -0.05,        0.60,       top),
                  ('offset',  'bar offset, m (+ right higher)', -OFFSET_MAX,  OFFSET_MAX, offset),
                  ('spacing', 'hand spacing on bar, m',         SPACING_MIN, SPACING_MAX, spacing)]
    sc.about += (f'  Bottom z={bottom:+.2f}, top z={top:+.2f}, bar offset {offset:+.2f}, '
                 f'hand spacing {spacing:.2f}.')
    return sc

#
#   Typewriter  (demo 2)
#
# straight-arm hang, the muscle-up's default bottom
STRAIGHT = dict(HANG, z=BOTTOM)

# amplitude slider range, side to side at the top of the pull
SIDEWAYS_MAX = 0.40

def typewriter(sideways=0.0):
    '''straight-arm hang, pull-up, side to side along the bar twice
       (left, right, left, right, + is robot's left), lower, sideways is
       the amplitude, 0 is a plain pull-up'''
    knots = [(0.0, STRAIGHT), (1.5, STRAIGHT),        # hold bottom
             (3.5, PULL), (4.0, PULL),                # pull, hold
             (5.0, PULL), (6.5, PULL),                # left, right
             (8.0, PULL), (9.5, PULL),                # left, right
             (10.5, PULL), (11.0, PULL),              # center, hold
             (13.0, STRAIGHT)]                        # lower
    sc = Scenario('typewriter', knots,
        'Typewriter: pull-up, side to side along the bar twice, lower.',
        notes=[(1.5, 'pull'), (4.0, 'side to side'), (10.5, 'lower')])
    sc.yunit = np.array([0, 0, 0, 0, 1, -1, 1, -1, 0, 0, 0], dtype=float)
    sc.shift(sideways)
    sc.sliders = [('sideways', 'side to side, m', 0.0, SIDEWAYS_MAX, sideways)]
    sc.about += f'  Amplitude {sideways:.2f}.'
    return sc

#
#   Chicken dance  (demo 3)
#
# shoulder roll goal the elbows flap out to, rad
FLAP = 1.2

def chicken():
    '''straight-arm hang, pull-up, chicken dance three times (the 7th DOF:
       elbows swivel, hands and torso fixed), lower'''
    (a, b) = (dict(sl=FLAP, sr=FLAP), dict(sl=TUCK, sr=TUCK))
    knots = [(0.0, STRAIGHT), (1.5, STRAIGHT),        # hold bottom
             (3.5, PULL), (4.0, PULL)]                # pull, hold
    for k in range(3):                                # flap out, in
        knots += [(5.0 + 2.0*k, a), (6.0 + 2.0*k, b)]
    knots += [(10.5, b), (12.5, STRAIGHT)]            # hold, lower
    return Scenario('chicken', knots,
        f'Chicken dance at the top of the pull-up: shoulder roll {TUCK:.2f} <-> {FLAP:.2f} rad; '
        'hands and torso fixed while flapping.',
        notes=[(1.5, 'pull'), (4.0, 'flapping'), (10.5, 'lower')])

SCENARIOS = {'muscleup': muscleup, 'typewriter': typewriter, 'chicken': chicken}

def make(name, **options):
    # build a case, options it doesn't take are ignored (the launch file
    # passes every slider option to every case)
    if name not in SCENARIOS:
        raise ValueError(f"unknown case '{name}': choose from {', '.join(SCENARIOS)}")
    f = SCENARIOS[name]
    known = inspect.signature(f).parameters
    return f(**{k: v for (k, v) in options.items() if k in known})
