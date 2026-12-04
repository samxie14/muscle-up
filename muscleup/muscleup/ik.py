'''ik.py

   whole body ik for g1 on bar

   x = [v_pelvis (3), w_pelvis (3), qdot_upper (17)]
   legs in no task, follow posture

   tasks in priority order
      1. grip     hand point (3) + grip axis (2) per hand, plus joint limit rows
      2. torso    prescribed pelvis components from mode
      3. posture  joint centers + free torso components, in null space

      qdot = J1# xr1 + N1 (J2 N1)# (xr2 - J2 J1# xr1) + N12 qsdot
      J#   = W (JW)^T [(JW)(JW)^T + gamma^2 I]^-1

'''

import numpy as np

from utils.TransformHelpers     import *
from muscleup.robot             import *

# torso modes, which pelvis components are prescribed
TORSO = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')
MODES = {'full':    ('x', 'y', 'z', 'roll', 'pitch', 'yaw'),
         'pos':     ('x', 'y', 'z'),
         'upright': ('x', 'z', 'pitch', 'yaw'),
         'height':  ('z',)}

# posture weights
WROLL  = 3.0        # shoulder roll
WELBOW = 0.1        # elbow, bends again after straight
WYAW   = 1.0        # shoulder yaw, stops upper arm twist

def pinv(Jt, W, gamma):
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

        # gains
        self.lam    = 20.0      # task
        self.lams   = 5.0       # posture
        self.gamma  = 0.02      # grip damping
        self.gamma2 = 0.05      # torso damping
        if not damping:
            (self.gamma, self.gamma2) = (1e-6, 1e-6)
        self.emax   = 0.10      # torso error cap
        self.vmax   = 2.5       # torso speed cap

        # waist expensive so arms do work
        self.W = np.ones(NX)
        self.W[[U[n] for n in WAIST]] = 0.15

        # posture weights, shoulder pitch left free
        self.wpost = np.array([WROLL if 'shoulder_roll' in n else WYAW if 'shoulder_yaw' in n else
                               WELBOW if 'elbow' in n else
                               0.0 if 'shoulder' in n else 1.0 for n in UPPER])

        # start arms up, newton raphson onto bar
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
        # grip point, hand orientation, 6x23 world jacobian
        (p, R, Jv, Jw) = self.chains[s].fkin(self.q[self.idx[s]])
        r  = R @ GRIP[s]
        p  = self.p + self.R @ (p + r)
        Jv = self.R @ (Jv - crossmat(r) @ Jw)
        Jw = self.R @ Jw
        Jh = np.zeros((6, NX))
        Jh[0:3, 0:3] = Reye()
        Jh[0:3, 3:6] = -crossmat(p - self.p)
        Jh[3:6, 3:6] = Reye()
        Jh[:, [U[n] for n in CHAIN[s]]] = np.vstack((Jv, Jw))
        return (p, self.R @ R, Jh)

    def step(self, tg, lam=None):
        lam = lam or self.lam

        # 1. grip
        (rows, refs, errs) = ([], [], [])
        for s in SIDES:
            (p, R, Jh) = self.hand(s)
            e = np.concatenate((ep(tg['hand'][s], p), PERP @ cross(R @ GRIPAXIS[s], ny())))
            rows.append(np.vstack((Jh[0:3], PERP @ Jh[3:6])))
            refs.append(np.concatenate((tg['vhand'][s], np.zeros(2))) + lam * e)
            errs.append(e)
        (Jgrip, xrgrip, egrip) = (np.vstack(rows), np.concatenate(refs), np.concatenate(errs))

        # 2. torso, prescribed components only, error capped
        e2 = np.concatenate((ep(tg['pd'], self.p), eR(tg['Rd'], self.R)))
        ec = np.concatenate([v * min(1, self.emax / max(np.linalg.norm(v), 1e-9))
                             for v in (e2[0:3], e2[3:6])])
        J2  = np.eye(6, NX)[self.mask]
        xr2 = (np.concatenate((tg['vd'], tg['wd'])) + lam * ec)[self.mask]

        # 3. posture, free torso components drift back
        dq   = tg['qnom'] - self.q
        free = np.array([0.0 if k in self.mask else self.lams for k in range(6)])
        xsec = np.concatenate((free * ec, self.lams * self.wpost * dq[IUP]))

        # solve, joint past limit gets row holding it on limit, resolve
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

        # qdot = [v, w, 29 joints], legs follow posture clipped to limits
        qdot = np.concatenate((x[0:6], np.zeros(len(JOINTS))))
        qdot[[6 + i for i in IUP]]  = x[6:]
        qdot[[6 + i for i in ILEG]] = np.clip(self.lams * dq[ILEG],
                                              (QLO[ILEG] - self.q[ILEG]) / self.dt,
                                              (QHI[ILEG] - self.q[ILEG]) / self.dt)

        # integrate
        (v, w) = (qdot[0:3], qdot[3:6])
        self.p = self.p + self.dt * v
        if np.linalg.norm(w) > 1e-12:
            self.R = Rotn(w / np.linalg.norm(w), np.linalg.norm(w) * self.dt) @ self.R
        self.q = self.q + self.dt * qdot[6:]
        return {'qdot': qdot, 'egrip': egrip, 'etorso': e2, 'locked': sorted(lock)}

    def solve(self, J1, xr1, J2, xr2, xsec):
        if not self.priority:
            # tasks 1 and 2 equal weight
            Jall = np.vstack((J1, J2))
            x    = pinv(Jall, self.W, self.gamma) @ np.concatenate((xr1, xr2))
            return x + (np.eye(NX) - pinv(Jall, self.W, self.gamma) @ Jall) @ xsec

        # N1 near undamped so lower tasks cant move hands
        N1 = np.eye(NX) - pinv(J1, self.W, 1e-3) @ J1
        x  = pinv(J1, self.W, self.gamma) @ xr1
        x2 = N1 @ pinv(J2 @ N1, self.W, self.gamma2) @ (xr2 - J2 @ x)

        # speed cap near singularity so hands dont slip
        fast = max(np.abs(x2[6:]).max(), np.linalg.norm(x2[0:3]), np.linalg.norm(x2[3:6]))
        x   += x2 * min(1.0, self.vmax / fast) if fast > 0 else x2

        Jall = np.vstack((J1, J2))
        N12  = N1 @ (np.eye(NX) - pinv(Jall, self.W, self.gamma) @ Jall)
        return x + N12 @ xsec
