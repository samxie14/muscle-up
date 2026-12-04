'''robot.py   (final)

   The G1 model: joint names, joint limits, the bar and grip, and the
   two kinematic chains (pelvis -> waist (3) -> arm (7) -> palm, one per
   hand, using our HW5 KinematicChain).  No ROS needed here, so the
   offline runner (run.py) and the ROS node (node.py) use the same model.
'''

import os
import numpy as np

from utils.TransformHelpers     import *
from muscleup_final             import KinematicChain as KC


#
#   Joints
#
SIDES  = ('left', 'right')
SIGN   = {'left': 1, 'right': -1}             # +y is the robot's left
WAIST  = ['waist_yaw_joint', 'waist_roll_joint', 'waist_pitch_joint']
ARM    = {s: [f'{s}_shoulder_pitch_joint', f'{s}_shoulder_roll_joint',
              f'{s}_shoulder_yaw_joint',   f'{s}_elbow_joint',
              f'{s}_wrist_roll_joint',     f'{s}_wrist_pitch_joint',
              f'{s}_wrist_yaw_joint'] for s in SIDES}
LEG    = {s: [f'{s}_hip_pitch_joint',  f'{s}_hip_roll_joint',
              f'{s}_hip_yaw_joint',    f'{s}_knee_joint',
              f'{s}_ankle_pitch_joint', f'{s}_ankle_roll_joint'] for s in SIDES}
JOINTS = LEG['left'] + LEG['right'] + WAIST + ARM['left'] + ARM['right']
J      = {name: i for (i, name) in enumerate(JOINTS)}

# The IK solves for the floating pelvis (6) and the upper body (17).
# U[name] is a joint's column in the IK vector x (already offset by 6).
LEGS   = LEG['left'] + LEG['right']
UPPER  = WAIST + ARM['left'] + ARM['right']
U      = {name: 6 + i for (i, name) in enumerate(UPPER)}
NX     = 6 + len(UPPER)                                         # 23
ILEG   = [J[n] for n in LEGS]
IUP    = [J[n] for n in UPPER]

# Each hand's chain runs pelvis -> waist (3) -> arm (7) -> palm.
CHAIN  = {s: WAIST + ARM[s] for s in SIDES}
PALM   = {s: f'{s}_hand_palm_link' for s in SIDES}

# Joint limits (from the URDF).  The right side mirrors the left.
LIMITS = {'waist_yaw_joint':   (-2.618, 2.618),
          'waist_roll_joint':  (-0.52,  0.52),
          'waist_pitch_joint': (-0.52,  0.52)}
for (s, m) in (('left', 1), ('right', -1)):
    mirror = lambda lo, hi: (lo, hi) if m > 0 else (-hi, -lo)
    LIMITS.update({
        f'{s}_hip_pitch_joint':      (-2.5307, 2.8798),
        f'{s}_hip_roll_joint':       mirror(-0.5236, 2.9671),
        f'{s}_hip_yaw_joint':        (-2.7576, 2.7576),
        f'{s}_knee_joint':           (-0.0873, 2.8798),
        f'{s}_ankle_pitch_joint':    (-0.8727, 0.5236),
        f'{s}_ankle_roll_joint':     (-0.2618, 0.2618),
        f'{s}_shoulder_pitch_joint': (-3.0892, 2.6704),
        f'{s}_shoulder_roll_joint':  mirror(-1.5882, 2.2515),
        f'{s}_shoulder_yaw_joint':   (-2.618, 2.618),
        f'{s}_elbow_joint':          (-1.0472, 2.0944),
        f'{s}_wrist_roll_joint':     (-1.9722, 1.9722),
        f'{s}_wrist_pitch_joint':    (-1.6144, 1.6144),
        f'{s}_wrist_yaw_joint':      (-1.6144, 1.6144)})

# The G1 elbow is 0 when bent about 90 degrees.  The arm is straight
# (longest reach, the straight-arm singularity) at elbow = 1.45 rad.  The
# URDF allows 2.09, which is past straight: bending backwards.  So the IK
# stops the elbows at 1.30 rad instead (99.7% of full reach).  Not at
# 1.45 exactly: there the elbow has no effect on the reach (that is what
# singular means), so an elbow stopped there would never bend again.
ELBOW_STRAIGHT = 1.45
ELBOW_LOCK     = 1.30
for s in SIDES:
    LIMITS[f'{s}_elbow_joint'] = (LIMITS[f'{s}_elbow_joint'][0], ELBOW_LOCK)

QLO = np.array([LIMITS[n][0] for n in JOINTS])
QHI = np.array([LIMITS[n][1] for n in JOINTS])


#
#   The Bar(s) and the Grip
#
# Bars run along the world y axis, one bar at 1.6 m by default.  A test
# case can move each hand's grip target (uneven bars, asymmetric grips).
BAR_HEIGHT = 1.6
BAR_RADIUS = 0.016
WIDTH      = 0.22                       # each hand 0.22 m from center
PBAR       = pxyz(0.0, 0.0, BAR_HEIGHT)

# The grip point (on the bar's center line) and the palm axis that lies
# along the bar, in each palm frame.  Roll about the bar stays free.
GRIP     = {'left':  pxyz(0.062, -0.038, 0.0), 'right': pxyz(0.062, 0.038, 0.0)}
GRIPAXIS = {'left':  -nz(),                    'right': nz()}
PERP     = np.vstack((nx(), nz()))     # keep x,z rows: drop rotation about y

# Dex3 finger angles: fixed, wrapped around the bar.
FINGERS = {}
for (s, m) in (('left', 1), ('right', -1)):
    FINGERS.update({f'{s}_hand_index_0_joint':  -1.260 * m,
                    f'{s}_hand_index_1_joint':  -0.893 * m,
                    f'{s}_hand_middle_0_joint': -1.260 * m,
                    f'{s}_hand_middle_1_joint': -0.893 * m,
                    f'{s}_hand_thumb_0_joint':   0.0,
                    f'{s}_hand_thumb_1_joint':   0.444 * m,
                    f'{s}_hand_thumb_2_joint':   0.852 * m})


#
#   Posture (the secondary task's joint centers, as in HW7 P2c)
#
# Wrists: where they sit through a clean muscle-up (forearm turned
# 1.2 rad).  With 0 instead, the forearm "unwound" whenever an arm went
# straight, and the arm came back in a different configuration.
WRIST_ROLL  = 1.2
WRIST_PITCH = -0.45

# Shoulder roll: sets where the elbow sits on its swivel circle (the
# arm's 7th DOF).  TUCK keeps the elbows in, like a real muscle-up; with
# no center at all (update 2) they drifted out into a "chicken wing".
TUCK = 0.20

# Elbow center: bent (0 = about 90 degrees), away from the straight-arm
# singularity at 1.45.
ELBOW_BENT = 0.0

def posture(hip, knee, roll_left=TUCK, roll_right=TUCK):
    '''Joint centers: legs at the given hip pitch and knee, wrists at
    their muscle-up values, shoulder roll (outward +) per side, the rest
    at zero.'''
    qnom = np.zeros(len(JOINTS))
    for s in SIDES:
        qnom[J[f'{s}_hip_pitch_joint']]   = hip
        qnom[J[f'{s}_knee_joint']]        = knee
        qnom[J[f'{s}_ankle_pitch_joint']] = -0.3 * knee
        qnom[J[f'{s}_wrist_roll_joint']]  = WRIST_ROLL * SIGN[s]
        qnom[J[f'{s}_wrist_pitch_joint']] = WRIST_PITCH
        qnom[J[f'{s}_elbow_joint']]       = ELBOW_BENT
    qnom[J['left_shoulder_roll_joint']]  =  roll_left
    qnom[J['right_shoulder_roll_joint']] = -roll_right
    return qnom


#
#   The Kinematic Chains
#
def urdf_text():
    '''The URDF, from the installed package (ROS), else this source tree.'''
    paths = [os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                          'urdf', 'g1_29dof_hands.urdf')]
    try:
        from ament_index_python.packages import get_package_share_directory
        paths.insert(0, os.path.join(get_package_share_directory('muscleup_final'),
                                     'urdf', 'g1_29dof_hands.urdf'))
    except Exception:
        pass
    for path in paths:
        if os.path.exists(path):
            return open(path).read()
    raise FileNotFoundError('g1_29dof_hands.urdf not found in ' + str(paths))


class _Quiet():
    '''Stands in for a ROS node, so the HW5 parser can report errors.'''
    def get_logger(self):   return self
    def info(self, *args):  pass
    def error(self, msg):   raise Exception(msg)


class Chain(KC.KinematicChain):
    '''Our HW5 KinematicChain, built from the URDF text instead of the
    /robot_description topic.  fkin() is unchanged.'''
    def __init__(self, html, base, tip, names):
        self.node  = _Quiet()
        self.chain = KC.parse_HTML(self.node, html, base, tip)
        self.steps = len(self.chain)
        self.dofs  = 0
        for step in self.chain:
            step.dof   = None if step.type == KC.JointType.FIXED else self.dofs
            self.dofs += step.type != KC.JointType.FIXED
        found = [s.name for s in self.chain if s.type != KC.JointType.FIXED]
        if found != list(names):
            raise Exception(f'chain to {tip}: joints {found}, expected {names}')


def load_chains():
    '''One chain per hand: pelvis -> palm.'''
    html = urdf_text()
    return {s: Chain(html, 'pelvis', PALM[s], CHAIN[s]) for s in SIDES}
