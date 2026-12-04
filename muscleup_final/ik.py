'''ik.py   (final)

   Whole-body inverse kinematics for the G1 on the bar(s).  Same
   structure as update 2, with three additions (marked NEW).

   Solved for:   x = [v_pelvis (3), w_pelvis (3), qdot_upper (17)]     23
   (the 12 legs are in no task; they follow their posture directly)

   Tasks, in priority order:
      1. grip    each hand to ITS OWN target point (3) + grip axis along
                 the bar (2).  Roll about the bar is free.            10
         NEW     + joint limits: a joint that would pass its limit this
                 step gets an extra row "this joint moves exactly onto
                 its limit" (an added task row, like HW7 P2b).     0-17
      2. torso   the pelvis pose, but NEW: only the components the mode
                 prescribes (x, y, z, roll, pitch, yaw).               1-6
      3. posture (secondary, in the null space of 1 and 2, as in HW7 P2c)
                 joint centers for the waist, wrists, legs and NEW the
                 shoulder roll (elbows in/out: the arm's 7th DOF) and
                 shoulder yaw (upper-arm twist: which way the elbow
                 points when the arm bends), and
                 the free torso components back toward their waypoints.

      qdot = J1# xr1 + N1 (J2 N1)# (xr2 - J2 J1# xr1) + N12 qsdot
      J#   = W (JW)^T [(JW)(JW)^T + gamma^2 I]^-1     (weighted, damped)

   priority=False stacks tasks 1 and 2 into one equal-weight solve
   (update 1).  damping=False sets gamma to (almost) 0.
'''

import numpy as np

from utils.TransformHelpers     import *
from muscleup_final.robot       import *


# The torso modes: which pelvis components the trajectory prescribes.
TORSO = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')
MODES = {'full':    ('x', 'y', 'z', 'roll', 'pitch', 'yaw'),   # all 6 (default)
         'pos':     ('x', 'y', 'z'),                           # orientation free
         'upright': ('x', 'z', 'pitch', 'yaw'),                # sideways y + roll free
         'height':  ('z',)}                                    # only the height


# Posture weight of the shoulder roll (the waist and wrists have 1).
WROLL = 3.0

# Posture weight of the elbow, centered bent (as in HW7 P3c's elbow-up
# task): after the arm has been straight it bends again, instead of
# staying straight and making up with the shoulder and wrist.
WELBOW = 0.1

# Posture weight of the shoulder yaw, centered at 0.  Without it nothing
# held the upper arm's twist: on uneven bars the bent (lower) arm twisted
# about 1 rad and its elbow pointed out sideways.
WYAW = 1.0


def pinv(Jt, W, gamma):
    '''Weighted, damped pseudo-inverse:
          J# = W (J W)^T [ (J W)(J W)^T + gamma^2 I ]^-1'''
    JW = Jt * W
    return (W[:, None] * JW.T) @ np.linalg.inv(JW @ JW.T + gamma**2 * np.eye(len(Jt)))


class G1():
    def __init__(self, chains, target, mode='full', priority=True, damping=True, dt=0.01):
        if mode not in MODES:
            raise ValueError(f"unknown mode '{mode}': choose from {', '.join(MODES)}")
        self.chains   = chains
        self.idx      = {s: [J[n] for n in CHAIN[s]] for s in SIDES}
        self.mode     = mode
        self.mask     = [TORSO.index(c) for c in MODES[mode]]
        self.priority = priority
        self.damping  = damping
        self.dt       = dt

        # Gains.
        self.lam    = 20.0      # task feedback (1/s)
        self.lams   = 5.0       # posture (joint centering)
        self.gamma  = 0.02      # grip damping
        self.gamma2 = 0.05      # torso damping: near the straight-arm singularity
        if not damping:
            (self.gamma, self.gamma2) = (1e-6, 1e-6)
        self.emax   = 0.10      # torso feedback error cap (m, and rad)
        self.vmax   = 2.5       # speed cap for the torso task (rad/s, m/s)

        # Joint weights: the waist is "expensive" so the arms do the work.
        self.W = np.ones(NX)
        self.W[[U[n] for n in WAIST]] = 0.15

        # Posture pulls on the waist, wrists, shoulder roll and yaw, and
        # (lightly) the elbow.  The shoulder pitch is left to the tasks.
        self.wpost = np.array([WROLL if 'shoulder_roll' in n else WYAW if 'shoulder_yaw' in n else
                               WELBOW if 'elbow' in n else
                               0.0 if 'shoulder' in n else 1.0 for n in UPPER])

        # Start: arms up, then Newton-Raphson (lam = 1/dt) onto the bar
        # with the pelvis held at the start target.
        self.p = target['pd'].copy()
        self.R = target['Rd'].copy()
        self.q = target['qnom'].copy()
        for (s, m) in (('left', 1), ('right', -1)):
            self.q[J[f'{s}_shoulder_pitch_joint']] = -2.8
            self.q[J[f'{s}_shoulder_roll_joint']]  =  0.2 * m
            self.q[J[f'{s}_elbow_joint']]          =  0.5
        still = dict(target, vd=vzero(), wd=vzero(), vhand={s: vzero() for s in SIDES})
        for _ in range(300):
            self.step(still, lam=1/dt)

    def hand(self, s):
        '''Grip point position, hand orientation, and the 6x23 world
        Jacobian, including the floating pelvis columns.'''
        (p, R, Jv, Jw) = self.chains[s].fkin(self.q[self.idx[s]])
        r  = R @ GRIP[s]                      # palm -> grip point
        p  = self.p + self.R @ (p + r)
        Jv = self.R @ (Jv - crossmat(r) @ Jw)
        Jw = self.R @ Jw
        Jh = np.zeros((6, NX))
        Jh[0:3, 0:3] = Reye()                 # pelvis translation
        Jh[0:3, 3:6] = -crossmat(p - self.p)  # pelvis rotation
        Jh[3:6, 3:6] = Reye()
        Jh[:, [U[n] for n in CHAIN[s]]] = np.vstack((Jv, Jw))
        return (p, self.R @ R, Jh)

    def step(self, tg, lam=None):
        '''One IK step toward the targets tg (a dictionary from
        scenarios.py).  Returns qdot (35 = pelvis v, w + 29 joints), the
        grip and torso errors, and the joints held at a limit.'''
        lam = lam or self.lam

        # 1. Grip: each hand to its own target, grip axis along the bar.
        (rows, refs, errs) = ([], [], [])
        for s in SIDES:
            (p, R, Jh) = self.hand(s)
            e = np.concatenate((ep(tg['hand'][s], p), PERP @ cross(R @ GRIPAXIS[s], ny())))
            rows.append(np.vstack((Jh[0:3], PERP @ Jh[3:6])))
            refs.append(np.concatenate((tg['vhand'][s], np.zeros(2))) + lam * e)
            errs.append(e)
        (Jgrip, xrgrip, egrip) = (np.vstack(rows), np.concatenate(refs), np.concatenate(errs))

        # 2. Torso: only the prescribed pelvis components ([I6 0] rows).
        # The feedback error is capped, so a target far out of reach asks
        # for at most lam*emax.
        e2 = np.concatenate((ep(tg['pd'], self.p), eR(tg['Rd'], self.R)))
        ec = np.concatenate([v * min(1, self.emax / max(np.linalg.norm(v), 1e-9))
                             for v in (e2[0:3], e2[3:6])])
        J2  = np.eye(6, NX)[self.mask]
        xr2 = (np.concatenate((tg['vd'], tg['wd'])) + lam * ec)[self.mask]

        # 3. Posture: joint centering for the upper body, and the free
        # torso components drift back toward their waypoint values.
        dq   = tg['qnom'] - self.q
        free = np.array([0.0 if k in self.mask else self.lams for k in range(6)])
        xsec = np.concatenate((free * ec, self.lams * self.wpost * dq[IUP]))

        # Solve; if a joint would pass its limit, add a row holding it
        # exactly on the limit to task 1, and solve again.
        lock = {}
        for _ in range(8):
            Jlim = np.array([np.eye(NX)[U[n]] for n in lock]).reshape(-1, NX)
            J1   = np.vstack((Jgrip, Jlim))
            xr1  = np.concatenate((xrgrip, list(lock.values())))
            x    = self.solve(J1, xr1, J2, xr2, xsec)
            for (n, rate) in lock.items():
                x[U[n]] = rate
            qn  = self.q[IUP] + self.dt * x[6:]
            new = {n: ((QHI[i] if qn[k] > QHI[i] else QLO[i]) - self.q[i]) / self.dt
                   for (k, (n, i)) in enumerate(zip(UPPER, IUP))
                   if n not in lock and not (QLO[i] - 1e-9 <= qn[k] <= QHI[i] + 1e-9)}
            if not new:
                break
            lock.update(new)

        # Assemble qdot = [v, w, 29 joints]; the legs follow their posture
        # directly (clipped so they stay inside their limits too).
        qdot = np.concatenate((x[0:6], np.zeros(len(JOINTS))))
        qdot[[6 + i for i in IUP]]  = x[6:]
        qdot[[6 + i for i in ILEG]] = np.clip(self.lams * dq[ILEG],
                                              (QLO[ILEG] - self.q[ILEG]) / self.dt,
                                              (QHI[ILEG] - self.q[ILEG]) / self.dt)

        # Integrate the pelvis (v, w) and the joints.
        (v, w) = (qdot[0:3], qdot[3:6])
        self.p = self.p + self.dt * v
        if np.linalg.norm(w) > 1e-12:
            self.R = Rotn(w / np.linalg.norm(w), np.linalg.norm(w) * self.dt) @ self.R
        self.q = self.q + self.dt * qdot[6:]
        return {'qdot': qdot, 'egrip': egrip, 'etorso': e2, 'locked': sorted(lock)}

    def solve(self, J1, xr1, J2, xr2, xsec):
        '''Task 1, then task 2 in the null space of task 1, then the
        posture in the null space of both.'''
        if not self.priority:
            # Update 1: tasks 1 and 2 in one least-squares problem.
            Jall = np.vstack((J1, J2))
            x    = pinv(Jall, self.W, self.gamma) @ np.concatenate((xr1, xr2))
            return x + (np.eye(NX) - pinv(Jall, self.W, self.gamma) @ Jall) @ xsec

        # N1 uses (almost) no damping, so it is an exact null space: lower
        # tasks then can't move the hands at all.
        N1 = np.eye(NX) - pinv(J1, self.W, 1e-3) @ J1
        x  = pinv(J1, self.W, self.gamma) @ xr1
        x2 = N1 @ pinv(J2 @ N1, self.W, self.gamma2) @ (xr2 - J2 @ x)

        # Speed cap: near a singularity an out-of-reach torso target asks
        # for fast motion; big 10 ms steps leave the linearization and
        # the hands slip.  Normal motion stays far under the cap.
        fast = max(np.abs(x2[6:]).max(), np.linalg.norm(x2[0:3]), np.linalg.norm(x2[3:6]))
        x   += x2 * min(1.0, self.vmax / fast) if fast > 0 else x2

        Jall = np.vstack((J1, J2))
        N12  = N1 @ (np.eye(NX) - pinv(Jall, self.W, self.gamma) @ Jall)
        return x + N12 @ xsec
