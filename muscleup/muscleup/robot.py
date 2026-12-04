'''robot.py

   g1 model: joints, limits, bar and grip, joint goal

'''

import numpy as np

from utils.TransformHelpers     import *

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

# ik unknowns qcdot = pelvis (6) + upper body (17), N = 23, U[name] is the column
LEGS   = LEG['left'] + LEG['right']
UPPER  = WAIST + ARM['left'] + ARM['right']
U      = {name: 6 + i for (i, name) in enumerate(UPPER)}
N      = 6 + len(UPPER)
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
ELBOW_LOCK = 1.30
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
#   Joint Goal  (q_goal of the secondary joint goal task)
#
# wrist centers, forearm turned so arm comes back same after going straight
WRIST_ROLL  = 1.2
WRIST_PITCH = -0.45

# shoulder roll goal, keeps elbows tucked
TUCK = 0.20

# elbow goal bent, away from straight singularity
ELBOW_BENT = 0.0

def joint_goal(hip, knee, roll_left=TUCK, roll_right=TUCK):
    qgoal = np.zeros(len(JOINTS))
    for s in SIDES:
        qgoal[J[f'{s}_hip_pitch_joint']]   = hip
        qgoal[J[f'{s}_knee_joint']]        = knee
        qgoal[J[f'{s}_ankle_pitch_joint']] = -0.3 * knee
        qgoal[J[f'{s}_wrist_roll_joint']]  = WRIST_ROLL * SIGN[s]
        qgoal[J[f'{s}_wrist_pitch_joint']] = WRIST_PITCH
        qgoal[J[f'{s}_elbow_joint']]       = ELBOW_BENT
    qgoal[J['left_shoulder_roll_joint']]  =  roll_left
    qgoal[J['right_shoulder_roll_joint']] = -roll_right
    return qgoal
