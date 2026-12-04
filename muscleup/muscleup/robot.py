'''robot.py

   g1 model: joints, limits, bar and grip, posture, hand chains
   no ros here so run.py and node.py share it

'''

import os
import numpy as np

from utils.TransformHelpers     import *
from muscleup                   import KinematicChain as KC

#
#   Joints
#
SIDES  = ('left', 'right')
SIGN   = {'left': 1, 'right': -1}             # +y is robot left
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

# ik vector x is pelvis (6) + upper body (17), U[name] is column in x
LEGS   = LEG['left'] + LEG['right']
UPPER  = WAIST + ARM['left'] + ARM['right']
U      = {name: 6 + i for (i, name) in enumerate(UPPER)}
NX     = 6 + len(UPPER)
ILEG   = [J[n] for n in LEGS]
IUP    = [J[n] for n in UPPER]

# each chain is pelvis -> waist (3) -> arm (7) -> palm
CHAIN  = {s: WAIST + ARM[s] for s in SIDES}
PALM   = {s: f'{s}_hand_palm_link' for s in SIDES}

# limits from urdf, right mirrors left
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

# elbow 0 is bent 90 deg, straight at 1.45 (singular)
# lock at 1.30 so elbow can still bend back
ELBOW_STRAIGHT = 1.45
ELBOW_LOCK     = 1.30
for s in SIDES:
    LIMITS[f'{s}_elbow_joint'] = (LIMITS[f'{s}_elbow_joint'][0], ELBOW_LOCK)

QLO = np.array([LIMITS[n][0] for n in JOINTS])
QHI = np.array([LIMITS[n][1] for n in JOINTS])

#
#   Bar and Grip
#
# bars along world y
BAR_HEIGHT = 1.6
BAR_RADIUS = 0.016
WIDTH      = 0.22                       # each hand from center
PBAR       = pxyz(0.0, 0.0, BAR_HEIGHT)

# grip point and palm axis along bar, in palm frame, roll about bar free
GRIP     = {'left':  pxyz(0.062, -0.038, 0.0), 'right': pxyz(0.062, 0.038, 0.0)}
GRIPAXIS = {'left':  -nz(),                    'right': nz()}
PERP     = np.vstack((nx(), nz()))     # drop rotation about y

# fixed finger angles wrapped around bar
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
#   Posture
#
# wrist centers, forearm turned so arm comes back same after going straight
WRIST_ROLL  = 1.2
WRIST_PITCH = -0.45

# shoulder roll center, keeps elbows tucked
TUCK = 0.20

# elbow center bent, away from straight singularity
ELBOW_BENT = 0.0

def posture(hip, knee, roll_left=TUCK, roll_right=TUCK):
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
#   Kinematic Chains
#
def urdf_text():
    # installed package first, else source tree
    paths = [os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                          'urdf', 'g1_29dof_hands.urdf')]
    try:
        from ament_index_python.packages import get_package_share_directory
        paths.insert(0, os.path.join(get_package_share_directory('muscleup'),
                                     'urdf', 'g1_29dof_hands.urdf'))
    except Exception:
        pass
    for path in paths:
        if os.path.exists(path):
            return open(path).read()
    raise FileNotFoundError('g1_29dof_hands.urdf not found in ' + str(paths))

class _Quiet():
    # stand in for ros node
    def get_logger(self):   return self
    def info(self, *args):  pass
    def error(self, msg):   raise Exception(msg)

class Chain(KC.KinematicChain):
    # hw5 chain built from urdf text instead of topic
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
    html = urdf_text()
    return {s: Chain(html, 'pelvis', PALM[s], CHAIN[s]) for s in SIDES}
