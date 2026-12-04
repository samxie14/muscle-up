'''scenarios.py

   each test case is keyframes, unset fields carry over

      x y z            pelvis position from center bar, m
      roll pitch yaw   pelvis orientation, rad, pitch + leans forward
      hip knee         leg joint goal
      sl sr            left right shoulder roll center, outward +
      ly lz ry rz      left right grip offsets, out along bar and up, m

   each field is spline through keyframes, interior knots get
   average velocity unless field holds there

'''

import inspect
import numpy as np

from utils.TransformHelpers     import *
from utils.TrajectoryUtils      import spline
from muscleup.robot             import *

FIELDS = ('x', 'y', 'z', 'roll', 'pitch', 'yaw', 'hip', 'knee',
          'sl', 'sr', 'ly', 'lz', 'ry', 'rz')

# body waypoints, com kept under or over bar, legs hang straight
HANG    = dict(x=-0.03, y=0.0, z=-0.73, roll=0.0, pitch= 0.00, yaw=0.0, hip=0.0, knee=0.0)
PULL    = dict(x=-0.11, y=0.0, z=-0.45, roll=0.0, pitch=-0.20, yaw=0.0, hip=0.0, knee=0.0)
DIP     = dict(x=-0.10, y=0.0, z=-0.15, roll=0.0, pitch= 0.00, yaw=0.0, hip=0.0, knee=0.0)
SUPPORT = dict(x=-0.09, y=0.0, z= 0.12, roll=0.0, pitch= 0.30, yaw=0.0, hip=0.0, knee=0.0)

# both grips on one bar, elbows tucked
EVEN  = dict(sl=TUCK, sr=TUCK, ly=0.0, lz=0.0, ry=0.0, rz=0.0)

class Scenario():
    def __init__(self, name, knots, about, mode='full', notes=()):
        # knots [(time, {field: value})], notes [(time, text)]
        self.name  = name
        self.about = about
        self.mode  = mode
        self.notes = list(notes)
        vals = dict(HANG, **EVEN)
        (self.T, rows) = ([], [])
        for (t, kf) in knots:
            vals = dict(vals, **kf)
            self.T.append(t)
            rows.append([vals[f] for f in FIELDS])
        self.P      = np.array(rows)
        self.period = self.T[-1]
        self.dzdot  = 0.0                      # bar offset rate, sliders only
        self.wdot   = 0.0                      # hand spacing rate, sliders only
        self.ydot   = 0.0                      # side-to-side amplitude rate, sliders only
        self.yunit  = np.zeros(len(knots))     # side-to-side pattern, y per unit amplitude
        self.sliders = []                      # (key, label, lo, hi, start) for the window

    def heights(self, bottom, top):
        # bottom and top knot heights, muscleup only
        z = FIELDS.index('z')
        self.P[self.bottom_knots, z] = bottom
        self.P[self.top_knots,    z] = top

    def offset(self, dz, dzdot=0.0):
        # bar offset, muscleup only, right bar dz/2 up and left dz/2 down
        # so pelvis heights stay relative to the bars' midpoint
        self.P[:, FIELDS.index('lz')] = -dz/2
        self.P[:, FIELDS.index('rz')] =  dz/2
        self.dzdot = dzdot

    def spacing(self, w, wdot=0.0):
        # hand spacing, muscleup only, each hand w/2 from center along bar
        self.P[:, FIELDS.index('ly')] = w/2 - WIDTH
        self.P[:, FIELDS.index('ry')] = w/2 - WIDTH
        self.wdot = wdot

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

    def shift(self, a, adot=0.0):
        # side-to-side amplitude, typewriter only, pelvis y = a * pattern
        # (world y, + toward robot's left)
        self.P[:, FIELDS.index('y')] = a * self.yunit
        self.ydot = adot

    def vel(self, k, P):
        # knot velocity, 0 at ends and holds
        T = self.T
        if k == 0 or k == len(T) - 1:
            return np.zeros(len(FIELDS))
        v = (P[k+1] - P[k-1]) / (T[k+1] - T[k-1])
        hold = (P[k] == P[k-1]) | (P[k] == P[k+1])
        return np.where(hold, 0.0, v)

    def curve(self, t, P):
        # spline through the knot rows P at t, looping
        t = t % self.period
        k = next(k for k in range(len(self.T) - 1) if t <= self.T[k+1])
        return spline(t - self.T[k], self.T[k+1] - self.T[k],
                      P[k], P[k+1], self.vel(k, P), self.vel(k+1, P))

    def fields(self, t):
        # fields and rates at t
        (s, sdot) = self.curve(t, self.P)
        return (dict(zip(FIELDS, s)), dict(zip(FIELDS, sdot)))

    def target(self, t):
        # ik targets at t
        (f, fd) = self.fields(t)
        u = self.curve(t, self.yunit[:, None])[0][0] if self.ydot else 0.0
        Rd = Rotz(f['yaw']) @ Roty(f['pitch']) @ Rotx(f['roll'])
        wd = (fd['yaw'] * nz() + fd['pitch'] * (Rotz(f['yaw']) @ ny())
              + fd['roll'] * (Rotz(f['yaw']) @ Roty(f['pitch']) @ nx()))
        hand  = {'left':  PBAR + pxyz(0,  WIDTH + f['ly'], f['lz']),
                 'right': PBAR + pxyz(0, -WIDTH - f['ry'], f['rz'])}
        vhand = {'left':  vxyz(0,  fd['ly'] + self.wdot/2, fd['lz'] - self.dzdot/2),
                 'right': vxyz(0, -fd['ry'] - self.wdot/2, fd['rz'] + self.dzdot/2)}
        return {'pd':    PBAR + pxyz(f['x'], f['y'], f['z']),
                'vd':    vxyz(fd['x'], fd['y'] + self.ydot * u, fd['z']),
                'Rd':    Rd, 'wd': wd,
                'hand':  hand, 'vhand': vhand,
                'qgoal': joint_goal(f['hip'], f['knee'], f['sl'], f['sr']),
                'bars':  bars(f)}

    def note(self, t0, t1):
        # notes in (t0, t1]
        (a, b) = (t0 % self.period, t1 % self.period)
        return [txt for (tn, txt) in self.notes if (a < tn <= b) or (b < a and (tn > a or tn <= b))]

def bars(f):
    # one bar if grips level, else one per hand
    if abs(f['lz'] - f['rz']) < 1e-6:
        return [(PBAR + pxyz(0, 0, f['lz']), 1.2)]
    return [(PBAR + pxyz(0,  0.36, f['lz']), 0.56),
            (PBAR + pxyz(0, -0.36, f['rz']), 0.56)]

#
#   Test Cases
#
# elbow lockout heights, measured offline
BOTTOM_REACH = -0.80
TOP_REACH    =  0.21

# muscleup default, arms near straight but in range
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

def muscleup(bottom=BOTTOM, top=TOP, offset=0.0, spacing=2*WIDTH, **kw):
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
               (6.5, 'support hold'), (8.5, 'lower')],
        **kw)
    sc.bottom_knots = [0, 1, 8]                   # hang knots
    sc.top_knots    = [4, 5]                      # support knots
    sc.heights(bottom, top)
    sc.offset(offset)
    sc.spacing(spacing)
    sc.sliders = [('bottom',  'Bottom (hang) pelvis z, m',          -1.20, -0.50, bottom),
                  ('top',     'Top (support) pelvis z, m',          -0.05,  0.60, top),
                  ('offset',  'Bar offset, m (+ right bar higher, - left bar higher)',
                                                                   -OFFSET_MAX, OFFSET_MAX, offset),
                  ('spacing', 'Hand spacing on the bar, m',  SPACING_MIN, SPACING_MAX, spacing)]
    sc.about += (f'  Bottom z={bottom:+.2f}, top z={top:+.2f}, bar offset {offset:+.2f}, '
                 f'hand spacing {spacing:.2f}.')
    return sc

# straight-arm hang, the muscleup default bottom
STRAIGHT = dict(HANG, z=BOTTOM)

# typewriter slider range, side-to-side amplitude at the top of the pull
SIDEWAYS_MAX = 0.40

def typewriter(sideways=0.0, **kw):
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
        notes=[(1.5, 'pull'), (4.0, 'side to side'), (10.5, 'lower')], **kw)
    sc.yunit = np.array([0, 0, 0, 0, 1, -1, 1, -1, 0, 0, 0], dtype=float)
    sc.shift(sideways)
    sc.sliders = [('sideways', 'Side-to-side amplitude, m (0 = plain pull-up)',
                   0.0, SIDEWAYS_MAX, sideways)]
    sc.about += f'  Amplitude {sideways:.2f}.'
    return sc

def extend_low(target=-0.95, **kw):
    '''straight arms at bottom, past reach, back, pull-up'''
    LOW  = dict(HANG, z=-0.78)                 # arms about straight
    PAST = dict(HANG, z=target)
    return Scenario('extend_low', [
        (0.0, HANG), (1.0, HANG),
        (3.0, LOW),                            # full extension
        (5.0, PAST), (7.0, PAST),              # past reach, hold
        (9.0, LOW),                            # back in range
        (10.5, HANG), (11.0, HANG),
        (13.0, PULL), (13.5, PULL), (15.5, HANG), (16.0, HANG)],
        f'Bent-arm hang -> full extension (z=-0.78) -> command z={target} '
        '(out of reach) -> back in range -> pull-up.',
        notes=[(1.0, 'lowering to full extension'), (3.0, 'arms straight: commanding past reach'),
               (7.0, 'target coming back into range'), (9.0, 'target in range again'),
               (11.0, 'resume: pull-up'), (13.5, 'lower')], **kw)

def extend_high(target=0.40, **kw):
    '''straight arms at top, support pushed past lockout, back, lower'''
    UP = dict(SUPPORT, z=target)
    return Scenario('extend_high', [
        (0.0, HANG), (1.0, HANG), (3.0, PULL), (4.5, DIP),
        (6.0, SUPPORT), (6.5, SUPPORT),
        (8.5, UP), (10.5, UP),                 # past lockout, hold
        (12.5, SUPPORT), (13.0, SUPPORT),
        (14.5, DIP), (16.0, PULL), (18.0, HANG)],
        f'Muscle-up to support (z=+0.12), then press the pelvis to z={target} '
        '(past arm lockout), hold, return, lower.',
        notes=[(6.5, 'pressing past lockout'), (8.5, 'holding out of reach'),
               (10.5, 'target coming back'), (12.5, 'back in support'), (13.0, 'lower')], **kw)

def uneven(dz=0.20, **kw):
    '''uneven bars, right bar dz higher, pull-up'''
    kw.setdefault('mode', 'upright')
    H = dict(HANG, rz=dz, z=-0.70 + dz/2)
    P = dict(PULL, rz=dz, z=-0.44 + dz/2)
    return Scenario('uneven', [
        (0.0, H), (1.0, H), (3.0, P), (4.0, P), (6.0, H), (8.0, H)],
        f'Two bars: left at 1.60 m, right at {1.6+dz:.2f} m.  Hang, pull-up, lower.',
        notes=[(1.0, 'pull'), (3.0, 'top'), (4.0, 'lower')], **kw)

def asym(dz=0.45, low=-0.85, **kw):
    '''asymmetric grips, which arm runs out of reach first'''
    S0 = dict(HANG, z=-0.62, rz=0.10, ry=0.05)     # feasible start
    A1 = dict(S0, rz=dz)                             # right grip up
    A2 = dict(S0, z=low)                             # torso down
    return Scenario('asym', [
        (0.0, S0), (1.0, S0),
        (5.0, A1), (6.0, A1), (8.0, S0), (9.0, S0),
        (12.0, A2), (13.0, A2), (15.0, S0), (16.0, S0)],
        f'Feasible asymmetric grip (right +0.10 up, +0.05 out, pelvis z=-0.62); '
        f'then right grip raised to +{dz}; then pelvis lowered to z={low}.',
        notes=[(1.0, 'raising the right grip'), (5.0, 'holding max asymmetry'),
               (6.0, 'right grip coming back'), (9.0, 'lowering the torso'),
               (12.0, 'holding low'), (13.0, 'torso coming back')], **kw)

def reach(dz=0.40, **kw):
    '''hard reach to compare torso modes'''
    kw.setdefault('mode', 'full')
    H = dict(HANG, rz=0.0)
    R = dict(HANG, rz=dz, z=-0.70)
    return Scenario('reach', [
        (0.0, H), (1.0, H), (4.0, R), (8.0, R), (11.0, H), (12.0, H)],
        f'Right grip target rises to +{dz} m while the pelvis must stay at '
        'z=-0.70, centered.  Run with mode=full / upright / pos / height.',
        notes=[(1.0, 'right grip rising'), (4.0, 'holding the hard reach'), (8.0, 'back')],
        **kw)

def chicken(pose='pull', sync=True, out=1.2, **kw):
    '''straight-arm hang, pull-up (or other pose), chicken dance three
       times, elbows swivel with 7th dof, hands and torso fixed, lower'''
    base = {'hang': HANG, 'pull': PULL, 'support': SUPPORT, 'straight': STRAIGHT}[pose]
    (a, b) = (dict(sl=out, sr=out), dict(sl=TUCK, sr=TUCK))
    if not sync:
        (a, b) = (dict(sl=out, sr=TUCK), dict(sl=TUCK, sr=out))
    knots = [(0.0, dict(STRAIGHT, **EVEN)), (1.5, STRAIGHT),   # hold bottom
             (3.5, base), (4.0, base)]                         # pull, hold
    for k in range(3):                                         # flap
        knots += [(5.0 + 2.0*k, a), (6.0 + 2.0*k, b)]
    knots += [(10.0, EVEN), (10.5, EVEN), (12.5, STRAIGHT)]   # hold, lower
    return Scenario('chicken', knots,
        f'Chicken dance at the {pose} pose: shoulder roll {TUCK:.2f} <-> {out:.2f} rad '
        f'({"together" if sync else "alternating"}); hands and torso fixed while flapping.',
        notes=[(1.5, 'pull'), (4.0, 'flapping'), (10.5, 'lower')], **kw)

SCENARIOS = {'muscleup': muscleup, 'typewriter': typewriter, 'extend_low': extend_low, 'extend_high': extend_high,
             'uneven': uneven,
             'asym': asym, 'reach': reach, 'chicken': chicken}

def make(name, **options):
    # unknown options ignored, ik options read by caller
    if name not in SCENARIOS:
        raise ValueError(f"unknown case '{name}': choose from {', '.join(SCENARIOS)}")
    f = SCENARIOS[name]
    known = inspect.signature(f).parameters
    kw = {k: v for (k, v) in options.items() if k in known or k == 'mode'}
    return f(**kw)
