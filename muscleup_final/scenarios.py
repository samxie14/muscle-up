'''scenarios.py   (final)

   Every test case is a list of keyframes.  A keyframe sets some of these
   fields (the rest carry over from the keyframe before):

      x y z            pelvis position relative to the (center) bar, m
      roll pitch yaw   pelvis orientation, rad (pitch + = lean forward)
      hip knee         leg posture
      sl sr            left / right shoulder roll center (outward +, rad):
                       where the elbow sits on its swivel circle
      ly lz ry rz      left / right grip target offsets: outward along
                       the bar (ly, ry) and up (lz, rz), m

   Each field is a cubic spline through its keyframes (TrajectoryUtils
   spline).  An interior keyframe gets the average velocity of its two
   segments, unless the field holds there (same value as a neighbor), so
   a field stops only where it holds.

   SCENARIOS[name](**options) returns a Scenario; run.py and node.py
   evaluate it with scenario.target(t).
'''

import numpy as np

from utils.TransformHelpers     import *
from utils.TrajectoryUtils      import spline
from muscleup_final.robot       import *


FIELDS = ('x', 'y', 'z', 'roll', 'pitch', 'yaw', 'hip', 'knee',
          'sl', 'sr', 'ly', 'lz', 'ry', 'rz')

# Body waypoints (pelvis relative to the bar, plus legs).  Retuned for
# the final version so the body's center of mass stays over/under the bar
# (the hands roll freely on the bar, so they can't hold the body if the
# mass is in front of or behind it; update 2's waypoints put it up to
# 19 cm behind).  Lean back at the top of the pull, upright while the
# chest passes the bar, lean forward in support.  The legs hang straight
# down the whole time (hip = knee = 0): they are in no IK task, they just
# hold this posture.
HANG    = dict(x=-0.03, y=0.0, z=-0.73, roll=0.0, pitch= 0.00, yaw=0.0, hip=0.0, knee=0.0)
PULL    = dict(x=-0.11, y=0.0, z=-0.45, roll=0.0, pitch=-0.20, yaw=0.0, hip=0.0, knee=0.0)
DIP     = dict(x=-0.10, y=0.0, z=-0.15, roll=0.0, pitch= 0.00, yaw=0.0, hip=0.0, knee=0.0)
SUPPORT = dict(x=-0.09, y=0.0, z= 0.12, roll=0.0, pitch= 0.30, yaw=0.0, hip=0.0, knee=0.0)

# Both grips on the one bar, elbows tucked.
EVEN  = dict(sl=TUCK, sr=TUCK, ly=0.0, lz=0.0, ry=0.0, rz=0.0)


class Scenario():
    def __init__(self, name, knots, about, mode='full', notes=()):
        '''knots: [(time, {field: value})].  notes: [(time, text)] printed
        and logged when the motion reaches that time.'''
        self.name  = name
        self.about = about
        self.mode  = mode                    # default torso mode
        self.notes = list(notes)
        vals = dict(HANG, **EVEN)
        (self.T, rows) = ([], [])
        for (t, kf) in knots:
            vals = dict(vals, **kf)
            self.T.append(t)
            rows.append([vals[f] for f in FIELDS])
        self.P      = np.array(rows)
        self.period = self.T[-1]

    def heights(self, bottom, top):
        """Set the pelvis height of the bottom and top knots (muscleup
        only).  The splines are evaluated from P every step, so this
        takes effect at once; node.py rate-limits the slider values so
        the target never jumps."""
        z = FIELDS.index('z')
        self.P[self.bottom_knots, z] = bottom
        self.P[self.top_knots,    z] = top

    def vel(self, k):
        '''Knot velocity of every field: the average of its two segments,
        or 0 at the ends and wherever a field holds.'''
        (P, T) = (self.P, self.T)
        if k == 0 or k == len(T) - 1:
            return np.zeros(len(FIELDS))
        v = (P[k+1] - P[k-1]) / (T[k+1] - T[k-1])
        hold = (P[k] == P[k-1]) | (P[k] == P[k+1])
        return np.where(hold, 0.0, v)

    def fields(self, t):
        '''All fields and their rates at time t (looping).'''
        t = t % self.period
        k = next(k for k in range(len(self.T) - 1) if t <= self.T[k+1])
        (s, sdot) = spline(t - self.T[k], self.T[k+1] - self.T[k],
                           self.P[k], self.P[k+1], self.vel(k), self.vel(k+1))
        return (dict(zip(FIELDS, s)), dict(zip(FIELDS, sdot)))

    def target(self, t):
        '''Everything the IK needs at time t.'''
        (f, fd) = self.fields(t)
        Rd = Rotz(f['yaw']) @ Roty(f['pitch']) @ Rotx(f['roll'])
        wd = (fd['yaw'] * nz() + fd['pitch'] * (Rotz(f['yaw']) @ ny())
              + fd['roll'] * (Rotz(f['yaw']) @ Roty(f['pitch']) @ nx()))
        hand  = {'left':  PBAR + pxyz(0,  WIDTH + f['ly'], f['lz']),
                 'right': PBAR + pxyz(0, -WIDTH - f['ry'], f['rz'])}
        vhand = {'left':  vxyz(0,  fd['ly'], fd['lz']),
                 'right': vxyz(0, -fd['ry'], fd['rz'])}
        return {'pd':    PBAR + pxyz(f['x'], f['y'], f['z']),
                'vd':    vxyz(fd['x'], fd['y'], fd['z']),
                'Rd':    Rd, 'wd': wd,
                'hand':  hand, 'vhand': vhand,
                'qnom':  posture(f['hip'], f['knee'], f['sl'], f['sr']),
                'bars':  bars(f)}

    def note(self, t0, t1):
        '''Notes whose time falls in (t0, t1].'''
        (a, b) = (t0 % self.period, t1 % self.period)
        return [txt for (tn, txt) in self.notes if (a < tn <= b) or (b < a and (tn > a or tn <= b))]


def bars(f):
    '''The bar(s) to draw: [(center, length)].  One bar
    when both hands are at the same height, else one short bar per hand.'''
    if abs(f['lz'] - f['rz']) < 1e-6:
        return [(PBAR + pxyz(0, 0, f['lz']), 1.2)]
    return [(PBAR + pxyz(0,  0.36, f['lz']), 0.56),
            (PBAR + pxyz(0, -0.36, f['rz']), 0.56)]


# ======================================================================
#   The test cases
# ======================================================================
# The pelvis heights the muscle-up can reach: below BOTTOM_REACH the arms
# are straight in the hang, above TOP_REACH they are straight in support.
# (Measured with run.py; the slider window marks them.)
BOTTOM_REACH = -0.78
TOP_REACH    =  0.26


def muscleup(bottom=HANG['z'], top=SUPPORT['z'], **kw):
    """The symmetric muscle-up: hang, pull, transition, press to support,
    lower.  bottom / top are the pelvis heights of the hang and of the
    support; set either past reach (bottom < -0.78, top > +0.26) to test
    both straight-arm limits in one motion.  The node's slider window
    changes them while it runs (Scenario.heights)."""
    sc = Scenario('muscleup', [
        (0.0, HANG), (1.5, HANG),                 # hold at the bottom
        (3.5, PULL), (5.0, DIP),                  # pull, transition
        (6.5, SUPPORT), (8.5, SUPPORT),           # press, hold at the top
        (10.0, DIP), (11.5, PULL), (13.0, HANG)], # lower
        'The symmetric muscle-up: hang, pull, transition, press to support, lower.',
        notes=[(1.5, 'pull'), (3.5, 'transition'), (5.0, 'press'),
               (6.5, 'support hold'), (8.5, 'lower')],
        **kw)
    sc.bottom_knots = [0, 1, 8]                   # the HANG knots
    sc.top_knots    = [4, 5]                      # the SUPPORT knots
    sc.heights(bottom, top)
    sc.about += f'  Bottom z={bottom:+.2f}, top z={top:+.2f}.'
    return sc


def extend_low(target=-0.95, **kw):
    '''Bottom straight-arm boundary: lower to full extension, ask for more,
    bring the target back, then do a pull-up to show it resumes.'''
    LOW  = dict(HANG, z=-0.78)                 # arms just about straight
    PAST = dict(HANG, z=target)
    return Scenario('extend_low', [
        (0.0, HANG), (1.0, HANG),
        (3.0, LOW),                            # reach full extension
        (5.0, PAST), (7.0, PAST),              # command beyond reach, hold
        (9.0, LOW),                            # target back in range
        (10.5, HANG), (11.0, HANG),
        (13.0, PULL), (13.5, PULL), (15.5, HANG), (16.0, HANG)],
        f'Bent-arm hang -> full extension (z=-0.78) -> command z={target} '
        '(out of reach) -> back in range -> pull-up.',
        notes=[(1.0, 'lowering to full extension'), (3.0, 'arms straight: commanding past reach'),
               (7.0, 'target coming back into range'), (9.0, 'target in range again'),
               (11.0, 'resume: pull-up'), (13.5, 'lower')], **kw)


def extend_high(target=0.40, **kw):
    '''Top straight-arm boundary: muscle-up to support, then push the
    pelvis up past arm lockout, hold, come back and lower.'''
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


def side(target=0.40, **kw):
    '''Side-to-side: at the top of the pull, slide the pelvis toward the
    left hand past reach, then all the way to the right, then back.'''
    L = dict(PULL, y= target)
    R = dict(PULL, y=-target)
    return Scenario('side', [
        (0.0, HANG), (1.0, HANG), (3.0, PULL), (3.5, PULL),
        (5.5, L), (7.0, L),                    # far left, hold
        (10.0, R), (11.5, R),                  # sweep to far right, hold
        (13.5, PULL), (14.0, PULL), (16.0, HANG)],
        f'Top of the pull, then pelvis y=+{target} (left), sweep to y=-{target} (right), back.',
        notes=[(3.5, 'sliding left'), (5.5, 'holding left'), (7.0, 'sweeping right'),
               (10.0, 'holding right'), (11.5, 'back to center'), (14.0, 'lower')], **kw)


def swing(target=0.35, **kw):
    '''Front-to-back: from the hang, push the pelvis forward of the bar
    and then behind it, past reach both ways.'''
    F = dict(HANG, x= target)
    B = dict(HANG, x=-target)
    return Scenario('swing', [
        (0.0, HANG), (1.0, HANG),
        (3.0, F), (4.5, F), (7.5, B), (9.0, B), (11.0, HANG)],
        f'Hang, pelvis x=+{target} (in front of the bar), then x=-{target} (behind), back.',
        notes=[(1.0, 'forward'), (3.0, 'holding forward'), (4.5, 'swinging back'),
               (7.5, 'holding back'), (9.0, 'return')], **kw)


def twist(target=1.6, **kw):
    '''Torso yaw: hands stay on the bar while the pelvis turns about the
    vertical, past what the arms and waist can follow.'''
    L = dict(PULL, yaw= target)
    R = dict(PULL, yaw=-target)
    return Scenario('twist', [
        (0.0, HANG), (1.0, HANG), (3.0, PULL), (3.5, PULL),
        (5.5, L), (6.5, L), (9.5, R), (10.5, R), (12.5, PULL), (13.0, PULL), (15.0, HANG)],
        f'Top of the pull, then yaw the pelvis +{target} rad, sweep to -{target}, back.',
        notes=[(3.5, 'turning left'), (5.5, 'holding'), (6.5, 'turning right'),
               (9.5, 'holding'), (10.5, 'back'), (13.0, 'lower')], **kw)


def uneven(dz=0.20, **kw):
    '''Uneven bars: the right hand's bar is dz higher.  Hang, pull-up,
    lower.  Default torso mode is "upright" (lateral + roll free).'''
    kw.setdefault('mode', 'upright')
    H = dict(HANG, rz=dz, z=-0.70 + dz/2)
    P = dict(PULL, rz=dz, z=-0.44 + dz/2)
    return Scenario('uneven', [
        (0.0, H), (1.0, H), (3.0, P), (4.0, P), (6.0, H), (8.0, H)],
        f'Two bars: left at 1.60 m, right at {1.6+dz:.2f} m.  Hang, pull-up, lower.',
        notes=[(1.0, 'pull'), (3.0, 'top'), (4.0, 'lower')], **kw)


def asym(dz=0.45, low=-0.85, **kw):
    """Asymmetric grips, one shared torso: start with a feasible asymmetric
    grip (right hand 10 cm higher and 5 cm wider, bent-arm hang), raise the
    right grip until an arm runs out of reach, hold, bring it back; then
    lower the torso until an arm runs out of reach, hold, bring it back."""
    S0 = dict(HANG, z=-0.62, rz=0.10, ry=0.05)     # feasible asymmetric grip
    A1 = dict(S0, rz=dz)                             # more asymmetry
    A2 = dict(S0, z=low)                             # torso target lower
    return Scenario('asym', [
        (0.0, S0), (1.0, S0),
        (5.0, A1), (6.0, A1), (8.0, S0), (9.0, S0),     # ramp the right grip up
        (12.0, A2), (13.0, A2), (15.0, S0), (16.0, S0)],  # lower the torso
        f'Feasible asymmetric grip (right +0.10 up, +0.05 out, pelvis z=-0.62); '
        f'then right grip raised to +{dz}; then pelvis lowered to z={low}.',
        notes=[(1.0, 'raising the right grip'), (5.0, 'holding max asymmetry'),
               (6.0, 'right grip coming back'), (9.0, 'lowering the torso'),
               (12.0, 'holding low'), (13.0, 'torso coming back')], **kw)


def reach(dz=0.40, **kw):
    '''A difficult reach: the right bar is dz higher and the torso is
    commanded to hang low and centered.  Compare torso modes: run it with
    mode=full, upright, pos, height.'''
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
    """Chicken dance: torso and hands stay put; only the elbows move, in
    and out, using each arm's spare (7th) DOF: the shoulder roll center
    swings between TUCK and `out`, and the null-space projection turns
    that into the one motion that leaves the hand where it is (the elbow
    swivels about the shoulder-wrist line).  The more the arm is bent,
    the bigger that circle; with a straight arm it is gone."""
    base = {'hang': HANG, 'pull': PULL, 'support': SUPPORT,
            'straight': dict(HANG, z=-0.78)}[pose]
    (a, b) = (dict(sl=out, sr=out), dict(sl=TUCK, sr=TUCK))
    if not sync:
        (a, b) = (dict(sl=out, sr=TUCK), dict(sl=TUCK, sr=out))
    knots = [(0.0, dict(base, **EVEN)), (1.0, dict(base, **EVEN))]
    for k in range(4):
        knots += [(2.0 + 2.0*k, a), (3.0 + 2.0*k, b)]
    knots += [(10.0, EVEN), (11.0, EVEN)]
    return Scenario('chicken', knots,
        f'Chicken dance at the {pose} pose: shoulder roll {TUCK:.2f} <-> {out:.2f} rad '
        f'({"together" if sync else "alternating"}); hands and torso fixed.',
        notes=[(1.0, 'flapping'), (10.0, 'done')], **kw)


SCENARIOS = {'muscleup': muscleup, 'extend_low': extend_low, 'extend_high': extend_high,
             'side': side, 'swing': swing, 'twist': twist, 'uneven': uneven,
             'asym': asym, 'reach': reach, 'chicken': chicken}


def make(name, **options):
    '''A scenario by name, with options such as target=-1.0 or mode=height.
    Options the scenario does not know are ignored by it (they are IK
    options, read by the caller).'''
    import inspect
    if name not in SCENARIOS:
        raise ValueError(f"unknown case '{name}': choose from {', '.join(SCENARIOS)}")
    f = SCENARIOS[name]
    known = inspect.signature(f).parameters
    kw = {k: v for (k, v) in options.items() if k in known or k == 'mode'}
    return f(**kw)
