# G1 Muscle-up: Study Guide

How every piece works and fits together, so either of us can walk through any
part of it on the spot.

* **Part I (sections 1–21)** is how the IK works: frames, the floating
  base, the grip, the damped inverse, the lecture's primary + secondary
  structure, the caps, the trajectory, singularities. It describes the code
  in `muscleup/` (`ik.py`, `robot.py`, `scenarios.py`, `node.py`).
* **Part II (sections 22–34)** is what's specific to the final: what was
  wrong with update 2's muscle-up, what changed, every test case, prepared
  answers to the instructor's questions, and how the slider window works.

Every formula and symbol follows the lecture notes (Inverse Kinematics,
Generalized Inverse, Multiple Kinematic Chains) and the homework (hw5/hw6
solutions, Set 7). The numbers were measured offline by running the same
`G1` and scenarios without ROS, one loop per case.

**Contents**

**Contents**

1. [The 60-second pitch](#1-the-60-second-pitch)
2. [The whole pipeline, end to end](#2-the-whole-pipeline-end-to-end)
3. [Frames and coordinates](#3-frames-and-coordinates)
4. [Degrees of freedom](#4-degrees-of-freedom), including which ones are really needed
5. [Forward kinematics: `KinematicChain.fkin`](#5-forward-kinematics-kinematicchainfkin)
6. [From the palm to the grip point](#6-from-the-palm-to-the-grip-point)
7. [The floating base: the 6×23 hand Jacobian](#7-the-floating-base-the-623-hand-jacobian)
8. [The tasks: what we specify and how](#8-the-tasks-what-we-specify-and-how)
9. [The 5 hand constraints, in full detail](#9-the-5-hand-constraints-in-full-detail)
10. [The damped inverse](#10-the-damped-inverse)
11. [Primary and secondary: why the hands win](#11-primary-and-secondary-why-the-hands-win)
12. [One IK step, line by line](#12-one-ik-step-line-by-line), including **the two caps** (12.1–12.2)
13. [The secondary task: joint goal and joint limits](#13-the-secondary-task-joint-goal-and-joint-limits)
14. [The starting pose: Newton–Raphson](#14-the-starting-pose-newtonraphson)
15. [The trajectory](#15-the-trajectory)
16. [The ROS node: one 10 ms tick](#16-the-ros-node-one-10-ms-tick)
17. [Singularities: what happens when the pelvis is out of reach](#17-singularities-what-happens-when-the-pelvis-is-out-of-reach)
18. [Measured results](#18-measured-results)
19. ["Walk us through X": spoken answers](#19-walk-us-through-x-spoken-answers)
20. [Quiz questions and answers](#20-quiz-questions-and-answers)
21. [Symbols, gains, and where they live in the code](#21-symbols-gains-and-where-they-live-in-the-code)

**Part II: the final version**

22. [What changed, in one table](#22-what-changed-in-one-table)
23. [How to run it](#23-how-to-run-it)
24. [What was wrong with update 2's muscle-up](#24-what-was-wrong-with-update-2s-muscle-up)
25. [The final IK](#25-the-final-ik)
26. [Straight arms at the bottom (`extend_low`)](#26-straight-arms-at-the-bottom-extend_low)
27. [Straight arms at the top (`extend_high`)](#27-straight-arms-at-the-top-extend_high)
28. [Side to side: the typewriter](#28-side-to-side-the-typewriter)
29. [Two grips, one torso: uneven bars and asymmetric grips](#29-two-grips-one-torso-uneven-bars-and-asymmetric-grips)
30. [How much of the torso must you prescribe?](#30-how-much-of-the-torso-must-you-prescribe)
31. [The seventh DOF: the chicken dance](#31-the-seventh-dof-the-chicken-dance)
32. [The instructor's questions: prepared answers](#32-the-instructors-questions-prepared-answers)
33. [Final-version quiz and symbols](#33-final-version-quiz-and-symbols)
34. [The slider window: how it works](#34-the-slider-window-how-it-works)

---


## 1. The 60-second pitch

The Unitree G1 humanoid (29 actuated joints, Dex3 three-finger hands) does a
bar muscle-up in RViz:

1. Hang from the bar.
2. Pull up.
3. Transition: the chest goes over the bar and the wrists turn over.
4. Press to straight-arm support.
5. Hold, then lower back down.

It repeats every 13 s.

The pelvis isn't attached to anything, so we model it as a **floating base**:
6 extra virtual DOFs, which brings the total to **35** (6 + 29 joints). The
IK solves for **N = 23** of them (pelvis, waist, arms). The 12 legs touch no
task, so they just follow their joint goal directly. We broadcast
`world → pelvis` ourselves.

The IK is the lecture's **primary + secondary** structure (Generalized
Inverse §3), with every inverse damped (GI §1.5):

1. **Primary (p): grip, 10 rows.** Each hand keeps a point on the bar (3)
   and keeps its grip axis along the bar (2). It can still roll about the
   bar. A joint that would pass its limit gets an extra primary row.
2. **Secondary: the rest of the task (t).** The primary rows stacked with
   the torso (pelvis) rows and 3 rows holding the waist straight (extra task
   rows, as in Set 7 2(b)). A joint goal (GI §3.3) sits in its null space:
   wrists, elbows in, elbows slightly bent.
3. **Primary correction.** `q̇_c = J_p†(ẋ_rp − J_p q̇_s) + q̇_s` puts the
   hands back exactly where the grip wants them, whatever the secondary
   did.

When everything is reachable the correction is almost zero. When the torso
target is out of reach, the correction is what keeps the hands on the bar and
makes the torso the thing that gives way.

We tested asking for a pelvis pose that's out of reach. With the correction,
the hands stay on the bar (0.1 mm) and the body stops at full stretch.
Without it (`priority=false`, one solve with all rows equal), the hands slide
53 mm off the bar. With no damping, the joints chatter (about 400 velocity
reversals in one loop).

---

## 2. The whole pipeline, end to end

```
 urdf/g1_29dof_hands.urdf
        │  (launch file reads it)
        ▼
 robot_state_publisher ── publishes /robot_description (the URDF text)
        │                                     │
        │                                     ▼
        │                     KinematicChain(node,'pelvis','left_hand_palm_link', CHAIN['left'])
        │                     KinematicChain(node,'pelvis','right_hand_palm_link',CHAIN['right'])
        │                       walk the URDF from the tip back to the pelvis,
        │                       build a list of steps (fixed / revolute), check the 10 joint names
        │                                     │
        │                                     ▼
        │      ┌──────────── every 10 ms: FinalNode.update() (node.py) ─────┐
        │      │ 0. sliders: rate-limit bottom/top, sc.heights(...)         │
        │      │ 1. sc.target(t) → pd, vd, Rd, wd, hand, vhand, qgoal       │
        │      │                                          (scenarios.py)    │
        │      │ 2. G1.step(target)                           (ik.py)       │
        │      │      build J_p, ẋ_rp (grip) and J_t, ẋ_rt (grip+torso+waist)│
        │      │      solve: q̇_s, cap, then primary correction → q̇_c (23)   │
        │      │      legs → joint goal; integrate p_c, R_c, q_c            │
        │      │      fkin() and error() for the next tick                  │
        │      │ 3. publish TF world→pelvis (p_c, R_c)                      │
        │      │    publish /joint_states (29 joints + 14 fixed fingers)    │
        │      │    publish /pose, /twist (desired pelvis), the bar marker  │
        │      └────────────────────────────────────────────────────────────┘
        │                                     │
        ▼                                     ▼
 robot_state_publisher takes /joint_states → TF for every link below the pelvis
        │
        ▼
 RViz: TF tree world → pelvis → … → fingers, plus the bar marker
```

**Files** (same layout as the hw solutions: one node, helpers beside it):

| File | What's in it |
|---|---|
| `node.py` | the ROS node, the slider window |
| `ik.py` | `G1`: the IK (`hand`, `fkin`, `error`, `step`, `solve`) and `dinv` |
| `robot.py` | joint names and order, limits, bar and grip geometry, `joint_goal()` |
| `scenarios.py` | the keyframes of every test case, `Scenario.target(t)` |
| `KinematicChain.py` | our HW5 chain, unchanged |

**Who owns what:**

| Piece | Owner |
|---|---|
| `world → pelvis` transform | our node: it's the integrated floating base, `self.g1.pc`, `self.g1.Rc` |
| Every transform below the pelvis | `robot_state_publisher`, computed from the URDF and our `/joint_states` |
| The 14 finger joints | published at fixed angles (`FINGERS`); without them, those links would have no TF and wouldn't draw |

---


## 3. Frames and coordinates

| Frame | Where | Axes |
|---|---|---|
| `world` | floor origin, below the bar | x forward (the way the robot faces), y to the robot's left, z up |
| Bar | `PBAR = (0, 0, 1.6)` | runs along world **y** (`ny()`), radius 1.6 cm |
| Hand spots | `PHAND = PBAR ± 0.22 ŷ` | left at +0.22, right at −0.22 (grip 0.44 m wide) |
| `pelvis` | floating; `self.g1.pc`, `self.g1.Rc` | the base of both kinematic chains |
| `*_hand_palm_link` | the tip of each chain | its local z axis runs across the palm (left: −z, right: +z points along +ŷ) |
| Grip point | palm frame + `GRIP = (0.062, ∓0.038, 0)` | where the bar's center line sits in the hand |

Waypoints are given **relative to the bar**. For example, `HANG` z = −0.73
means the pelvis is 0.73 m below the bar, at world z = 0.87.

**Which way is which** (world frame, used by every keyframe, slider and
number in this guide):

| Axis | Points | In the muscle-up | Rotation about it | Sliders and options on it |
|---|---|---|---|---|
| **x** | forward, the way the robot faces | negative x = behind the bar; the body swings back (x ≈ −0.1) to get the chest over the bar | **roll** (tilting sideways) | — |
| **y** | to the robot's **left**, **along the bar** | the hands are at y = ±0.22 (left +, right −); positive pelvis y = toward the left hand | **pitch** (leaning; + leans forward) | *Side-to-side amplitude* (typewriter, `sideways`), *Hand spacing* (`spacing`) |
| **z** | up | pelvis z below the bar in the hang (−0.78), above it in support (+0.19) | **yaw** (turning) | *Bottom*, *Top*, *Bar offset* (moves the bars in z) |

So "right bar higher" means the bar at negative y is higher, and a pelvis y of
+0.10 is 10 cm toward the robot's left hand (each typewriter swing goes
to +A, then −A). In the side
view (`muscleup_side.rviz`) you look along y and see x and z; use the front
view (`muscleup.rviz`) to see sideways motion.

---


## 4. Degrees of freedom

### 4.1 The full count

| Group | DOFs | Joints | Appears in |
|---|---|---|---|
| Floating pelvis | 6 | v_x, v_y, v_z, ω_x, ω_y, ω_z | the hand Jacobians + the torso rows |
| Left leg | 6 | hip pitch, hip roll, hip yaw, knee, ankle pitch, ankle roll | **no task Jacobian** |
| Right leg | 6 | same | **no task Jacobian** |
| Waist | 3 | yaw, roll, pitch | both hand Jacobians (shared) + the waist rows |
| Left arm | 7 | shoulder pitch, roll, yaw, elbow, wrist roll, pitch, yaw | left hand |
| Right arm | 7 | same | right hand |
| **Total** | **35** | | |
| **Solved by the IK** | **N = 23** | pelvis (6) + waist (3) + arms (14) | |
| Fingers | 14 | per hand: index 0/1, middle 0/1, thumb 0/1/2 | not in the IK: fixed angles |

The URDF has 29 + 14 = 43 movable joints. The IK solves for 23; the 12 legs
are set directly from their joint goal (4.3).

Two orderings in code (`robot.py`):

- **The IK vector** `q̇_c = [v (3), ω (3), waist (3), left arm (7), right arm (7)]`
  (N = 23), `qcdot` in `ik.py`. `UPPER` lists the 17 joints, and `U[name]`
  gives a joint's column (already offset by 6).
- **The full state** `qdot = [v (3), ω (3), legs (12), waist (3), left arm (7), right arm (7)]`
  (35), which `step()` returns and the node publishes. The joint order is
  `JOINTS`, and `J[name]` gives a joint's index in `q_c` (`self.qc`, 29 joints).

### 4.2 What we specify, and what's left over

| | Rows |
|---|---|
| Grip (5 per hand × 2), primary | 10 |
| Torso (pelvis), `mode=full` | 6 |
| Waist held straight | 3 |
| **Task t (everything specified)** | **19** |
| Left over for the joint goal | 23 − 19 = **4** (2 per arm) |

The 2 spare DOFs per arm are the elbow swivel and the roll about the bar
(4.3). The joint goal (§13) chooses them. In a mode that prescribes fewer
torso components, the free ones are left over too.

### 4.3 Which DOFs actually matter? (the "that's a lot to solve for" question)

**Short answer:** the 12 leg DOFs aren't needed in the IK, so the code
doesn't solve for them. The other 23 are needed.

**Legs (12): not needed, so they're out of the solve.** A hip or knee can't
move a hand or the pelvis frame, so the leg columns of every task Jacobian
are exactly zero. With zero columns, the damped inverse has zero rows for the
legs, and the null-space projector is exactly the identity on the leg block.
So the IK's leg velocity would be exactly the joint goal `λ_s(q_goal − q)`
anyway. We verified this numerically in update 2 (old and new agreed to
1e-12 rad), then took the legs out. `step()` sets
`q̇_legs = λ_s(q_goal − q)` directly, clipped so a leg never passes a limit.

**Pelvis (6): needed.** It's the floating base. The hands are fixed to the
bar, so the whole body moves *because* the pelvis moves. It's also what lets
the torso give way: when the pelvis target is unreachable, the pelvis DOFs
are allowed to differ from the target. If we hard-set the pelvis pose, the
grip would have to fail instead.

**Waist (3): kept, but held straight.** A person doesn't fold at the waist
to do a muscle-up, so the waist has 3 task rows asking it to stay at 0
(§11.4). Those rows are in task t, below the grip, so the waist still
moves when the grip needs it: 0.05 rad at most, in the asymmetric case.
In update 2, locking it outright made both shoulder rolls pass their limits.

**Arms (7 each): needed.** Each hand has 5 constraints, so each arm has
7 − 5 = 2 spare DOFs. One is the **elbow swivel** (the elbow circling the
shoulder–wrist line). The other is **roll about the bar**. The joint goal
uses that spare room.

---


## 5. Forward kinematics: `KinematicChain.fkin`

`KinematicChain.py` is our HW5 code, unchanged.

**Building the chain (`parse_HTML`).** It starts at the tip frame (the palm)
and repeatedly finds the one URDF joint whose child is the current frame,
until it reaches the pelvis. Every child has exactly one parent, so the path
through the tree is unique. For each joint it stores:

- `Tshift`, the fixed origin transform from the URDF `<origin xyz rpy>`;
- the type (fixed or revolute);
- `nlocal`, the axis in the local frame.

Active joints are numbered 0–9. It then checks that the names match
`CHAIN[s] = WAIST + ARM[s]`.

**`fkin(q)`, for 10 joint angles:**

1. Start with `T = I`, which is the pelvis frame.
2. For each step:
   - fixed: `T = T · Tshift`;
   - revolute: `T = T · Tshift · Rot(nlocal, q_i)`.

   After each active joint, record `p_i` (the joint's position) and
   `n_i = R · nlocal` (its axis), both in the pelvis frame.
3. The tip is `p_tip`, `R_tip`.
4. Each Jacobian column, for revolute joint i:

   ```
   Jv[:, i] = n_i × (p_tip − p_i)      linear velocity of the tip from spinning joint i
   Jw[:, i] = n_i                      angular velocity of the tip
   ```

It returns `(p, R, Jv, Jw)`, **all in the pelvis frame**. Each Jacobian is 3×10.

---


## 6. From the palm to the grip point

The bar doesn't pass through the palm-frame origin. It sits against the palm
at the base of the fingers. In the palm frame that's `GRIP[s]`; expressed in
the pelvis frame it's `r = R · GRIP[s]`.

```
p_grip = p_palm + r
v_grip = v_palm + ω × r = Jv q̇ + (Jw q̇) × r = Jv q̇ − r × (Jw q̇) = (Jv − [r]× Jw) q̇
```

So `Jv_grip = Jv − crossmat(r) @ Jw`. This is in `G1.hand()`, `ik.py`. The
angular Jacobian doesn't change, because the whole hand rotates together.

### 6.1 The fingers: fixed, never solved for

**What we do:** the 14 Dex3 finger joints are **not DOFs in the IK**. They're
constants (`FINGERS` in `robot.py`) published in every `/joint_states`
message next to the 29 body joints. Nothing solves for them at run time.

**Why publish them at all:** `robot_state_publisher` only computes a link's
TF if it gets that joint's angle. Without the finger angles, the fingers
would have no transform and wouldn't draw.

**Where the angles came from:** they were chosen in update 1 so the
fingers close around a 1.6 cm bar centered on the grip point. The
derivation isn't recorded. Checking it against the URDF (left hand, palm
frame; the bar axis passes through `GRIP` along `GRIPAXIS`):

| Finger joint | Distance from the bar axis |
|---|---|
| index_0, middle_0 (base) | 42.6 mm |
| thumb_0 (base) | 52.7 mm |
| thumb_1 | 43.3 mm |
| **index_1, middle_1, thumb_2 (last joints)** | **30.0, 30.0, 29.8 mm** |

All three last segments sit at the same 30 mm from the bar axis, which
is what a deliberate wrap would give. That's 16 mm of bar plus about 14 mm,
roughly half a finger's thickness. Index and middle sit at ±28.5 mm along
the bar.

**How the hand can still roll about the bar with fixed fingers:**

1. The grip point `GRIP` is placed **on the bar's center line**, not on its
   surface.
2. The grip task pins that point to the bar axis (3 rows) and keeps the
   palm's `GRIPAXIS` parallel to the bar (2 rows). The one motion left is
   rotation about the line through the grip point along the bar, which **is
   the bar's axis**.
3. The fingers are rigid relative to the palm (fixed angles), so they turn
   with the hand about that axis.
4. A bar is a cylinder, so rotating about its own axis doesn't change it.
   Fingers that wrap the bar at one roll angle wrap it at every roll angle.

So the roll freedom comes entirely from the IK (the dropped ω_y row, §9).
The fingers don't need to move for it; they ride along.


---


## 7. The floating base: the 6×23 hand Jacobian

The chain's numbers are in the pelvis frame. We need world coordinates, and we
need the pelvis motion columns. The world position is

```
p_world = p_pelvis + R_pelvis · p_local
```

Differentiate it, with the pelvis moving at (v, ω) and the joints at q̇:

```
ṗ_world = v + ω × (p_world − p_pelvis) + R_pelvis · Jv q̇
ω_world = ω + R_pelvis · Jw q̇
```

Written as a matrix, using `a × b = −[b]× a`:

```
              pelvis v   pelvis ω               this chain's 10 joints     other arm's 7 joints
J_hand =  [     I      −[p − p_pelvis]×          R_pelvis · Jv_grip            0          ]   3 rows (linear)
          [     0             I                  R_pelvis · Jw                 0          ]   3 rows (angular)
```

This is `G1.hand()` in `ik.py`; combining the pelvis motion with each
chain's motion is the Multiple Kinematic Chains idea. It has 23 columns (6 pelvis + 17 upper-body
joints; the legs aren't in the solve, see 4.3). Each hand Jacobian has 16
non-zero columns: 6 pelvis + 3 waist + its own 7 arm joints.

**This is also why the grip Jacobian `J_grip` is never singular.** The pelvis
columns alone can translate and rotate both hands in any direction. At the
hang, the singular values of `J_grip` (10×23) run from 2.95 down to 0.18:
full rank, far from 0. With straight arms they're still 3.03 down to 0.20.

---


## 8. The tasks: what we specify and how

Every task is written the way the lecture writes one (Inverse Kinematics
§3.2): a Jacobian, and a **reference velocity**

```
ẋ_r = ẋ_d + λ e        e = e(x_d(t_{k−1}), x_c(t_{k−1}))   (the error stored last tick)
```

`G1.step()` (`ik.py`) builds these:

| Task | Rows | Jacobian | Reference ẋ_r |
|---|---|---|---|
| **grip** (primary p) | 10 | `J_grip` = stack of `[Jh_L[0:3]; PERP@Jh_L[3:6]; Jh_R[0:3]; PERP@Jh_R[3:6]]` | `[v_hand,L; 0; 0; v_hand,R; 0; 0] + λ e_grip` |
| **joint at its limit** (primary p) | 0–17 | a row of `I_N` picking that joint | `(limit − q_i)/dt` (§13.2) |
| **torso** (in task t) | 1–6 | the `mode`'s rows of `[I₆ 0]` | `[v_d; ω_d] + λ·cap(e_torso)` |
| **waist straight** (in task t) | 3 | the waist rows of `I_N` | `λ(0 − q_waist)` |

So

```
J_p = [J_grip; J_lim]                   ẋ_rp = [ẋ_r,grip; ẋ_r,lim]
J_t = [J_p; J_torso; J_waist]           ẋ_rt = [ẋ_rp; ẋ_r,torso; ẋ_r,waist]
```

**Error functions, from the course `TransformHelpers`:**

- `e_p = ep(p_d, p) = p_d − p`, the position error.
- `e_R = eR(R_d, R) = ½ Σᵢ (R[:,i] × R_d[:,i])`, the orientation error as a
  rotation vector. For a small error it's the axis times the angle that turns
  R onto R_d.
- The grip error is `e_p` of the grip point plus `PERP @ (a × ŷ)` for the
  palm axis (§9).

**The stored error.** As in the lecture's discrete loop, the error used at
tick k was computed at the end of tick k−1. `step()` integrates, then calls
`fkin()` (forward kinematics at the new `q_c`) and `error(target)`, and
stores `self.err = {'grip', 'torso'}` for the next tick.

**Grip feedforward.** `v_hand` is 0 when the bar is still. It's non-zero
only in the cases where we move a grip (`asym`), so the hand follows its
moving target instead of lagging behind it.

**Why the torso Jacobian is just `[I 0]`:** the pelvis's own velocity *is*
the first 6 entries of `q̇_c`. Nothing else moves the pelvis frame.

**Why feedback makes the error decay.** If a task's rows are met,
`J q̇ = ẋ_d + λ e`. The error is `e = x_d − x`, so

```
ė = ẋ_d − ẋ = ẋ_d − J q̇ = −λ e      →      e(t) = e(0) · exp(−λ t)
```

With λ = 20 /s (as in hw5/hw6) the time constant is 50 ms. It wipes out the
drift from integrating with a finite 10 ms step.

---


## 9. The 5 hand constraints, in full detail

### 9.1 What they are

| # | Constraint | Error component | Jacobian row |
|---|---|---|---|
| 1 | grip point x = 0 (on the bar's line in x) | `ep(PHAND, p)[0]` | `Jh[0]`: v_x |
| 2 | grip point y = ±0.22 (the hand's spot along the bar) | `ep(PHAND, p)[1]` | `Jh[1]`: v_y |
| 3 | grip point z = 1.6 (bar height) | `ep(PHAND, p)[2]` | `Jh[2]`: v_z |
| 4 | the grip axis doesn't tilt about world x | `(a × ŷ)_x` | `Jh[3]`: ω_x |
| 5 | the grip axis doesn't tilt about world z | `(a × ŷ)_z` | `Jh[5]`: ω_z |
| free | **roll about the bar (world y)** | — | `Jh[4]`: ω_y is **dropped** |

### 9.2 The code

```python
GRIPAXIS = {'left': -nz(), 'right': nz()}   # robot.py: palm-frame axis that lies along the bar
PERP     = np.vstack((nx(), nz()))          # 2x3 = [[1,0,0],
                                            #        [0,0,1]]   keeps x and z rows

# ik.py, step(): the rows
Jgrip = np.vstack([np.vstack((Jh[0:3], PERP @ Jh[3:6])) for (_, _, Jh) in self.hands.values()])

# ik.py, error(): the error, stored for the next tick
egrip = [np.concatenate((ep(tg['hand'][s], p), PERP @ cross(R @ GRIPAXIS[s], ny())))
         for (s, (p, R, _)) in self.hands.items()]
```

### 9.3 Why `a × ŷ` is the right orientation error

- `a = R · GRIPAXIS[s]` is the hand's across-the-palm axis, in world. We want
  `a = ŷ`.
- For two unit vectors, `a × ŷ` points along the axis you'd rotate about to
  turn `a` onto `ŷ`. Its length is the sine of the angle between them. For
  small angles it's exactly the rotation vector, the same kind of quantity as
  `eR`, so it pairs correctly with ω in `J q̇ = λ e`.
- Rotating the hand at ω changes `a` at `ω × a`. Only the parts of ω
  perpendicular to `a ≈ ŷ` change `a`, which are ω_x and ω_z. Spinning about
  ŷ leaves `a` unchanged. That's the roll freedom.
- `a × ŷ` is perpendicular to ŷ, so its y component is always 0. Keeping it
  would add a row that's always zero, so `PERP` drops it.

### 9.4 What `PERP` does, twice

1. `PERP @ cross(...)` keeps the 2 meaningful error components.
2. `PERP @ Jh[3:6]` keeps the ω_x and ω_z rows of the hand's angular
   Jacobian. Because the ω_y row isn't in the task, roll about the bar falls
   in the **null space**. The IK is free to roll the hand, and it does.

### 9.5 Why leave roll free

- A real hand rolls around a bar.
- In a muscle-up the wrists **must** turn over the top of the bar during the
  transition. We measured the left hand rolling from −102° to +84° about the
  bar in one rep, about **187°** in total.
- Fixing all 6 would mean writing a hand-roll trajectory by hand that matches
  whatever the arms naturally do. Leaving it free lets the IK find the roll.

### 9.6 What decides how far the hand rolls

Dropping the ω_y row means **no task says anything about roll**. The roll
comes out of the rest of the solve:

1. **The torso task.** As the body moves over the bar, the forearm
   swings from below the bar to above it. The arm joints that do that
   rotate the hand about ŷ. The grip rows only block the other two
   rotations, so the hand rolls along with the forearm.
2. **The damped inverse picks the smallest joint motion** that does
   the grip and the torso. It never adds roll for its own sake.
3. **The joint goal** pulls the wrists toward their muscle-up values, in
   whatever null space is left (§13).
4. **The joint-limit rows** stop the wrists exactly at their limits.

So the roll is never commanded. It's whatever the arms need for the body to
get over the bar (about 187° in one rep in update 2).

### 9.7 How this maps to "6 DOF of a hand"

| Hand DOF | Coded as | Rows in `J_grip` |
|---|---|---|
| Move along world x, y, z | `ep(PHAND, p)` with `Jh[0:3]`: grip point held at a fixed spot on the bar axis | 3 |
| Tilt about world x | `(a × ŷ)_x` with `Jh[3]` (ω_x) | 1 |
| Tilt about world z | `(a × ŷ)_z` with `Jh[5]` (ω_z) | 1 |
| **Roll about world y (the bar)** | **no row**: `PERP` drops `Jh[4]` (ω_y) and the always-zero `(a × ŷ)_y` | 0 |

The rows are all in **world** coordinates. Since the bar is the world y axis,
"drop ω_y" means exactly "allow rotation about the bar", whatever the
hand's current orientation.

### 9.8 Subtleties

- **Why the sign of `GRIPAXIS` differs.** The two palm frames are mirror
  images, so −z for the left and +z for the right both end up along +ŷ.
- **Two solutions.** `a × ŷ = 0` also holds when `a = −ŷ` (the hand flipped
  around). The Newton–Raphson initial guess puts us on the correct branch.
  The flipped solution is unstable under the feedback anyway.
- **Not a closed-form constraint.** It's a velocity-level task with feedback.
  The hand drifts by at most 0.2 mm in the muscle-up, and feedback pulls it
  back.

---


## 10. The damped inverse

Every inverse in the IK is the lecture's **damped inverse** (Generalized
Inverse §1.5), `J_Dinv` in the notes, written `J†` here and `dinv()` in
`ik.py` (the code comments write `J#`):

```python
def dinv(J, gamma):               # ik.py
    return J.T @ np.linalg.inv(J @ J.T + gamma**2 * np.eye(len(J)))
```

```
J† = Jᵀ (J Jᵀ + γ² I)⁻¹
```

**What it minimizes.** `q̇ = J† ẋ` solves

```
minimize   ‖ J q̇ − ẋ ‖²  +  γ² ‖ q̇ ‖²
```

With γ = 0 it's the plain pseudo-inverse: the smallest `q̇` that meets the
task (or best fits it, if it can't be met). Every joint costs the same; there
are no joint weights.

**Damping, using the SVD `J = U Σ Vᵀ`.** Each gain 1/σ becomes

```
σ / (σ² + γ²)    ≈ 1/σ  when σ ≫ γ     (healthy directions: almost exact)
                 = 1/(2γ) at σ = γ     (the largest gain possible)
                 ≈ σ/γ² → 0  as σ → 0  (singular directions: the solver gives up there)
```

| Inverse | γ | Max gain 1/(2γ) | Why this value |
|---|---|---|---|
| `J_p†` (grip + limit rows) | γ_p = 0.02 | 25 | `J_grip` is never singular (σ_min ≈ 0.18, §7), so a small γ keeps the grip almost exact |
| `J_t†` (everything) | γ_t = 0.05 | 10 | the value from Set 7 3(b); `J_t` is where the straight-arm singularity lives (§17) |

**The trade-off.** Damping always costs a little accuracy, because the
solution isn't exact. It buys bounded joint speeds near singularities.
Small γ tracks well but is fragile; large γ is robust but sloppy. Set 7 3(b)
showed γ = 0.01 oscillating and γ = 1.0 tracking poorly, which is why 0.05.

**`damping=false`** sets both γ to 1e-6 (not 0, so the inverse still
exists). §17 shows what happens.

---

## 11. Primary and secondary: why the hands win

### 11.1 The lecture's formula

Generalized Inverse §3: with a primary task `(J_p, ẋ_p)` and any desired
secondary motion `q̇_secondary`,

```
q̇ = J_p† ẋ_p + (I − J_p† J_p) q̇_secondary
  = J_p† (ẋ_p − J_p q̇_secondary) + q̇_secondary
```

The two lines are the same thing. The second reads: do the secondary motion,
then add the smallest correction that fixes whatever it did to the primary.
`I − J_p† J_p` is the primary's null space: motions that leave the primary
task alone.

GI §3.1 says the secondary motion can come from anywhere ("explicit secondary
motion"), and §3.3 gives the joint goal `q̇_secondary = λ_s(q_goal − q)`.

### 11.2 What we use as the secondary motion

Our secondary motion is itself a whole IK solve: the full task t, with the
joint goal in **its** null space. Then the primary correction. In `solve()`:

```
q̇_s = J_t† ẋ_rt + (I − J_t† J_t) q̇_goal         secondary: all the rows, joint goal in what's left
q̇_s ← q̇_s · min(1, v_max / fastest(q̇_s))        speed cap (§12.2)
q̇_c = J_p† (ẋ_rp − J_p q̇_s) + q̇_s                primary correction (GI §3)
```

Both lines are the GI §3 formula. The first uses it with task t as the
"primary" and the joint goal as the secondary. The second uses it with the
grip as the primary and `q̇_s` as the secondary.

### 11.3 Why it works: reachable vs out of reach

**Everything reachable** (the normal muscle-up). `J_t` contains the grip
rows, so `q̇_s` already meets them: `J_p q̇_s ≈ ẋ_rp`. The correction
`J_p†(ẋ_rp − J_p q̇_s)` is almost zero, and `q̇_c ≈ q̇_s`. The IK is just
"meet all 19 rows, joint goal in the rest".

**Torso out of reach.** `J_t` asks for something impossible: hands on the
bar *and* the pelvis lower than the arms reach. The damped least squares in
`J_t†` can only trade the rows off, so `q̇_s` would let the hands drift
partway off the bar. The correction then puts the hands back:

```
J_p q̇_c = J_p J_p† (ẋ_rp − J_p q̇_s) + J_p q̇_s  ≈  ẋ_rp      (J_p J_p† ≈ I, γ_p small)
```

whatever `q̇_s` was. So the grip rows are met every tick, and the shortfall
lands entirely on the torso. Measured at `extend_low` (17 cm out of reach):
hands 0.1 mm off the bar, torso 170 mm short.

**Without the correction** (`priority=false`, `solve()` returns `q̇_s`): one
least-squares solve with every row equal, which is our update 1. The hands
come 53 mm off the bar at `extend_low`, up to 91 mm at a −3.0 target.

### 11.4 Why the grip rows are in task t too, and the waist rows

**Grip rows in `J_t`** (extra task rows, as in Set 7 2(b)). We tried the
plain GI §3.1 version first: `q̇_s` from the torso and joint goal only, then
the grip correction. The torso then missed by 30–90 cm even in the normal
muscle-up: the secondary moved the pelvis without regard for the hands, and
the correction undid most of it. Stacking the grip into `J_t` makes the
secondary find a pelvis motion the hands can follow, so the correction only
has work to do when something is out of reach.

**Waist rows.** With plain (unweighted) inverses the solver uses the waist
as freely as any arm joint. Without these rows the waist rode to its 0.52
limit while pressing to support. A person keeps their trunk straight, so we
add 3 rows `q̇_waist = λ(0 − q_waist)` to task t, the same way Set 7 2(b) adds
an extra row to a task. Because they're in task t and not the primary, the
waist still bends when the grip needs it (0.05 rad at most, in `asym`).

### 11.5 Why the grip goes first

A hand off the bar is physically impossible: the robot would fall. A pelvis a
few cm off its spline is just a slightly different muscle-up. Joint limits
go in the primary for the same reason: a joint can't pass its stop.

**What is *not* there:** there's no force, friction, or contact model.
"Keeping the hands on the bar" means the IK keeps the grip-point error
small. It doesn't show that a real grip would hold.

**One-sentence version:** solve everything at once with the joint goal in
the null space, then add the smallest correction that puts the hands back
on the bar (GI §3). When everything is reachable the correction is zero;
when it isn't, the torso is what gives.

### 11.6 Could we skip the IK and set joint angles by hand?

(Measured on update 2's trajectory; the point doesn't depend on the solver.)

That's the HW5 P1 / HW3 approach: pick joint angles at each keyframe (by
trial and error, e.g. with the `joint_state_publisher_gui` sliders) and
spline between them in joint space. Two problems.

**Problem 1: the pelvis floats.** Joint angles only give the body's shape,
not where it hangs. You'd have to place the pelvis yourself each tick so
the hands land on the bar: run the chain from the left grip point back to
the pelvis (pick the hand's roll angle φ about the bar, too):

```python
RBASE = Rotx(pi/2)                           # palm axis GRIPAXIS (−z) turned onto +y

def place_pelvis(q, phi):
    (p, R, _, _) = chains['left'].fkin(q[idx['left']])   # palm in the pelvis frame
    Rhand  = Roty(phi) @ RBASE                # hand: axis along the bar, rolled by phi
    Rpel   = Rhand @ R.T                      # so the pelvis must be rotated by this
    ppel   = PHAND['left'] - Rpel @ (p + R @ GRIP['left'])   # and sit here
    return (ppel, Rpel)

# every tick: spline the 17 upper-body joints and phi between keyframes,
# then place the pelvis and publish
(qd, _)        = spline(t - T[k], T[k+1] - T[k], Q[k], Q[k+1], V[k], V[k+1])
(p_pel, R_pel) = place_pelvis(qd, phi)
```

The left hand is then exactly on the bar by construction. The right hand
is only on the bar if the joint angles happen to agree with it.

**Problem 2: joint-space interpolation breaks the "both hands on one bar"
constraint between keyframes.** It's the same reason HW5 P3's joint-spline
return leg didn't follow the straight-line tip path. Tested with the best
possible keyframes (the IK's own joint angles at each of the 9 knot times):

| Keyframes | Right hand off the bar (worst) | Pelvis off the planned path (worst) |
|---|---|---|
| Exact (from the IK) | **77 mm** | 61 mm |
| Rounded to 0.01 rad (very careful hand-tuning) | 76 mm | 61 mm |
| Rounded to 0.05 rad (slider-level tuning) | 73 mm | 76 mm |
| Rounded to 0.1 rad | 84 mm | 71 mm |

At the keyframes themselves the right hand is within 0.2–3.3 mm. In
between, the interpolated joints tilt the hand's axis in the pelvis frame.
Forcing the left hand to align then rolls or yaws the pelvis, and the right
hand swings off. Even perfect keyframes give about 8 cm.

**So:** you could hand-tune poses until each *keyframe* looks right. You
can't make the *motion between them* keep both hands on the bar without
something that enforces the constraint every tick, which is what the IK
does. Workarounds would be very many keyframes (approaching the IK's 100
per second) or solving the IK at the keyframes anyway.

---

## 12. One IK step, line by line

`G1.step(tg)` in `ik.py` (simplified):

```python
lam = lam or self.lam                                    # 20, or 1/dt during Newton–Raphson

# primary p: grip, Jacobian from fkin() and error stored last tick
Jgrip  = [Jh[0:3]; PERP @ Jh[3:6]]  for each hand        # 10 x 23
xrgrip = [vhand; 0; 0] + lam * self.err['grip']          # IK 3.2: xd_dot + lam e

# torso: the mode's rows, error capped at emax
et    = cap(self.err['torso'])                           # §12.2
Jtor  = eye(6, N)[mask]
xrtor = ([vd; wd] + lam * et)[mask]

# waist straight: 3 extra rows (Set 7 2(b))
Jwst  = eye(N)[waist columns]
xrwst = lam * (0 - qc_waist)

# joint goal (GI 3.3), free torso components drift back too
qgdot = [lams * et on the free torso components;  lams * kgoal * (qgoal - qc) upper body]

# solve; a joint that would pass its limit gets a primary row; solve again (≤ 8 times)
lock = {}
loop:
    Jp, xrp = [Jgrip; Jlim], [xrgrip; lock rates]
    Jt, xrt = [Jp; Jtor; Jwst], [xrp; xrtor; xrwst]
    qcdot   = solve(Jp, xrp, Jt, xrt, qgdot)             # §11.2
    any joint landing past a limit → add it to lock, repeat

# legs follow their joint goal, clipped to their limits; qdot is 35 long
qdot[legs] = clip(lams * (qgoal - q)[legs])

# integrate qc(t_k) = qc(t_k-1) + dt qcdot
pc += dt * v
Rc  = Rotn(w/|w|, |w| dt) @ Rc                           # exact rotation about w, stays orthonormal
qc += dt * qdot[6:]

# forward kinematics and error for the next tick
self.fkin();  self.error(tg)
```

**Sizes** (`mode=full`, no joint at a limit):

| Quantity | Size |
|---|---|
| `J_grip`, `J_p` | 10×23 |
| `J_t` | 19×23 |
| `J_t†` | 23×19 |
| `I − J_t† J_t` | 23×23, trace about 4 |
| `q̇_c` (solved) | 23 |
| `qdot` (returned, published) | 35 |

**Why the pelvis rotation update has that form.** ω is constant over the
10 ms step, so rotating by angle `|ω|·dt` about the axis `ω/|ω|` is the exact
integral. Adding `dt·[ω]×R` instead would slowly un-orthonormalize R.

### 12.1 What happens when a target is out of reach

The lecture's reference `ẋ_r = ẋ_d + λ e` assumes the target can be
reached. When it can't, two things go wrong:

1. **`λ e` grows without bound.** The error is the distance to an
   impossible target. At a −1.5 target it's 72 cm, so `λ e` asks for
   14 m/s.
2. **Near the singularity a step can be big.** At straight arms `J_t` has a
   singular value of 0.006 (§17). The damped gain is at most 1/(2γ_t) = 10,
   and the secondary can still ask for 6–9 rad/s. In one 10 ms step that's
   0.06–0.09 rad, far enough that the linearization no longer holds, so the
   correction can't fully undo what the step did to the hands.

The two caps below handle these. **Neither is from the homework; we added
both.** The homework never asked for an unreachable target. We kept them
because each one fixes a failure we measured, and neither changes the normal
muscle-up at all.

### 12.2 The two caps: how they work, why, and how we chose the numbers

#### Torso error cap, `emax = 0.10` (m and rad)

**How it works.** Before building `ẋ_rt`, the stored torso error is split
into its position part (3) and rotation part (3). If either part is longer
than 0.10, it is scaled down to length 0.10 (same direction):

```python
et = [v * min(1, emax / |v|)  for v in (e_torso[0:3], e_torso[3:6])]
```

So the feedback part of the torso request is at most `λ · emax = 2 m/s`
(and 2 rad/s), however far away the target is. The same capped error drives
the free torso components back to their waypoints (`q̇_goal`). The reported
error, and the error the readout shows, is still the true one.

**Why.** Without it, a torso target far out of reach is a huge, growing
request. It goes into `J_t†` together with the grip rows, the damped least
squares trades the two off, and the joints start to oscillate: 226 velocity
reversals in one loop of the former `side` case (pelvis held 0.40 m sideways at the top of the pull; still in git history). With both caps removed, an `extend_low`
target of −1.5 gives 66 rad/s, 304 reversals, and the hands 66 mm off the
bar.

**Why 0.10 and not something else.** We swept it (one loop of each case;
`side` is the former side-to-side case, pelvis 0.40 m sideways at the top
of the pull):

| `emax` | `side` reversals | `side` torso short | `asym` waist | `extend_low` recovery | normal muscle-up torso |
|---|---|---|---|---|---|
| 0.02 | 1 | 253 mm | 0.017 | 0.18 s | 17.4 mm |
| 0.05 | 0 | 180 mm | 0.030 | 0.14 s | 17.4 mm |
| **0.10** | **0** | **158 mm** | **0.051** | **0.14 s** | **17.4 mm** |
| 0.15 | 225 | — | — | — | — |
| 0.20 | 226 | — | — | — | — |
| none | 226 | 150 mm | 0.113 | — | — |

* **It never touches the normal muscle-up.** The torso error there peaks at
  17 mm, far under 10 cm, so every value gives the same 17.4 mm.
* **Larger is better until it oscillates.** A larger cap lets the torso push
  closer to the edge of reach (158 mm short instead of 253 mm), because the
  request isn't throttled as early.
* **0.15 and above oscillate** (225+ reversals). **0.10 is the largest value
  that doesn't.**
* **Recovery stays fast.** 2 m/s of feedback is about 7× the fastest spline
  speed (0.30 m/s), so when the target comes back the torso catches up in
  0.14 s.

#### Speed cap, `vmax = 2.5` (rad/s for joints, m/s and rad/s for the pelvis)

**How it works.** After the secondary solve, find the fastest thing in
`q̇_s`: the fastest joint, the pelvis linear speed `|v|`, or the pelvis
angular speed `|ω|`. If it's over 2.5, **scale the whole `q̇_s` down**
so that it's exactly 2.5:

```python
fast = max(|qsdot joints|max, |v|, |w|)
if fast > vmax:
    qsdot = qsdot * vmax / fast
```

The cap is applied **before** the primary correction, so the correction can
still add whatever the grip needs. That's why a few cases show 2.6–3.0 rad/s:
that extra is the grip being held.

**Why scale, not clip each joint.** Scaling keeps the direction of `q̇_s`, so
it's the same motion along the same rows, just slower. Clipping single
joints would change the direction, and the rows (including the grip rows)
would no longer be met.

**Why.** Near straight arms the secondary asks for big steps (12.1, item 2),
and the hands slip. Dragging the slider to −1.2 / +0.6 and back without it:
8.94 rad/s and 1.8 mm grip error. With it: 2.53 rad/s and 0.9 mm.

**Why 2.5 and not something else.** We swept it:

| `vmax` | normal muscle-up torso | normal muscle-up peak speed | slider drag peak speed | slider drag grip |
|---|---|---|---|---|
| 1.0 | 208 mm | 1.03 | — | — |
| 1.5 | 48 mm | 1.54 | — | — |
| 2.0 | 17.4 mm | — | 2.02 | — |
| **2.5** | **17.4 mm** | **2.30** | **2.53** | **0.9 mm** |
| 3.5 | — | — | 3.57 | — |
| 5.0 | — | — | 5.03 | — |
| none | 17.4 mm | 2.30 | 8.94 | 1.8 mm |

* The normal muscle-up's own peak is **2.30 rad/s**. 2.5 sits just above it,
  so the cap **never acts during the normal motion**.
* Lower caps slow the normal muscle-up down: at 1.5 the torso lags 48 mm, at
  1.0 it lags 208 mm.
* Higher caps just let the out-of-reach cases move faster (3.6–8.9 rad/s)
  with nothing gained.

#### Why not just more damping instead of the speed cap?

Damping also bounds speed, but it acts **all the time**, on every motion.
Raising γ_t enough to tame the drag ruins the normal motion:

| γ_t | normal muscle-up torso lag | slider drag peak speed |
|---|---|---|
| 0.05 (ours) + `vmax` | 17 mm | 2.5 rad/s |
| 0.1 | 34 mm | 7 rad/s |
| 0.2 | 85 mm | — |
| 0.3 | 145 mm | — |

The cap only acts in the out-of-reach moments, so we keep Set 7's γ = 0.05
and the normal motion accurate.

**One-sentence version:** the error cap keeps an impossible target from
asking for an unbounded speed, and the speed cap keeps any one step small
enough for the linearization to hold. Both sit above anything the normal
muscle-up needs, so they only act when something is out of reach.

---

## 13. The secondary task: joint goal and joint limits

### 13.1 The joint goal

GI §3.3: `q̇_goal = λ_s (q_goal − q)`, with λ_s = 5 /s (Set 7). It sits in the
null space of task t, so it only chooses among the motions that leave
the grip, torso and waist rows alone. We give each joint its own multiple
of λ_s (`kgoal`); Set 7 3(c) used this with only one joint (the elbow).

| Joint | `q_goal` | Gain × λ_s | Why |
|---|---|---|---|
| wrist roll, pitch, yaw | ±1.2, −0.45, 0 | 1 | where they sit in a clean muscle-up, so the forearm doesn't unwind |
| **shoulder roll** | **0.20** (`TUCK`) | 3 (`KROLL`) | picks the elbow on its swivel circle: elbows in (§31) |
| shoulder yaw | 0 | 1 (`KYAW`) | stops the upper arm twisting |
| **elbow** | **0** (bent 90°) | 0.1 (`KELBOW`) | bends again after being straight (as Set 7 3(c)) |
| shoulder pitch | — | 0 | left entirely to the tasks |
| waist | 0 | 1 | (also held by its task rows) |
| free torso components | their waypoint | 1 | come back when nothing needs them |

`q_goal` comes from `joint_goal(hip, knee)` in `robot.py`, called by the
scenario every tick. The legs get `hip` and `knee` from the keyframes, ankle
pitch = −0.3 · knee, everything else 0.

### 13.2 Joint limits as primary rows

`step()` solves, predicts `q + dt·q̇_c`, and for each joint that would land
past a limit adds a row `e_iᵀ` (that joint's row of `I_N`) to the
**primary**, with `ẋ_r = (limit − q_i)/dt`. Then it solves again, up to 8
times. It's Set 7 2(b)'s extra task row, with the row picking out one joint.
In the primary, it ranks with the grip: the joint lands exactly on its limit,
and the torso works around it. Each step starts with no lock rows, so a
joint leaves its limit as soon as nothing pushes it there. Measured
overshoot: 0.0000 rad in every case.

**The elbow limit is 1.30, not the URDF's 2.09** (`ELBOW_LOCK` in
`robot.py`). The arm is straight at 1.45; past that it bends backwards. And
not 1.45 exactly: at the singularity the elbow has no effect on the reach,
so an elbow stopped there would never bend again. 1.30 is 99.7 % of the
reach.

---

## 14. The starting pose: Newton–Raphson

In the `G1.__init__` constructor:

1. Put the pelvis exactly at the first target (`p_c = p_d`, `R_c = R_d`).
2. Set the legs to `q_goal`, and the arms straight up: shoulder pitch −2.8,
   shoulder roll ±0.2, elbow 0.5.
3. Run `step(...)` 300 times with **λ = 1/dt** and zero target velocity.

This is the lecture's Newton–Raphson (Inverse Kinematics §1),
`q_i = q_{i−1} + c J⁻¹ e` with c = 1. With λ = 1/dt and `ẋ_d = 0`, each step
moves `dt · q̇ = dt · J†(e/dt) = J† e`. Run 300 times, it converges the hands
onto the bar. The pelvis error stays 0, because the pelvis starts on target.

**Why the guess matters.** IK is local. Newton–Raphson converges to the
solution nearest the guess, and that "branch" (for example which way the
elbows bend) is carried through the whole motion. Update 1 showed that a
1 cm change in the hang height could switch branches.

---


## 15. The trajectory

This section walks through update 2's trajectory (`archive/`), which is
the simplest version of the idea. The final's `scenarios.py` works the same
way, with more fields per keyframe (roll, yaw, grip offsets, shoulder-roll
goal) and new waypoints chosen for balance (§22, §24). Only the pelvis gets
a trajectory. In update 2 a point is `(x, y, z, pitch, hip, knee)`:

| Waypoint | x | y | z (rel. bar) | pitch | hip | knee | Body |
|---|---|---|---|---|---|---|---|
| `HANG` | −0.03 | 0 | −0.73 | 0.00 | −0.10 | 0.10 | hanging, elbows ~0.37 rad |
| `PULL` | −0.13 | 0 | −0.44 | −0.10 | −0.35 | 0.20 | top of the pull, chin near the bar |
| `DIP` | −0.25 | 0 | −0.15 | +0.40 | −0.70 | 0.40 | chest over the bar, leaning forward, legs piked |
| `SUPPORT` | −0.12 | 0 | +0.12 | +0.12 | −0.15 | 0.05 | straight-arm support on top |

**Knots:** `knots(motion, target)` lists `(waypoint, arrival time)` pairs.

| Motion | Knots (times in s) |
|---|---|
| muscle-up | HANG 0 → HANG 1 → PULL 3 → DIP 4.5 → SUPPORT 6 → SUPPORT 7.5 → DIP 9 → PULL 10.5 → HANG 12 |
| `low` | HANG 0 → HANG 1 → LOW 3 → LOW 6 → HANG 8, where LOW is HANG with z = target |
| `side` | HANG 0 → HANG 1 → PULL 3 → SIDE 5 → SIDE 8 → PULL 10 → HANG 12, where SIDE is PULL with y = target |
| `high` | HANG 0 → HANG 1 → PULL 3 → DIP 4.5 → SUPPORT 6 → HIGH 8 → HIGH 11 → SUPPORT 13 → SUPPORT 13.5 → DIP 15 → PULL 16.5 → HANG 18, where HIGH is SUPPORT with z = target |

**Splines.** Each segment is a cubic Hermite spline, `spline(t, T, p0, pf, v0, vf)`:

```
p(t) = a + b t + c t² + d t³,   with   p(0) = p0, ṗ(0) = v0, p(T) = pf, ṗ(T) = vf
```

**Knot velocities:**

- **Interior knot:** the Catmull–Rom average, `(P[k+1] − P[k−1]) / (T[k+1] − T[k−1])`.
  The body flows through PULL and DIP without stopping.
- **A knot that starts or ends a hold** (the same waypoint twice in a row),
  and the first and last knot: velocity 0, a real stop.
- **Continuity:** position and velocity are continuous. Acceleration jumps at
  the knots (it's a cubic). A quintic would also make acceleration continuous.

**What `trajectory(t)` returns:**

| Output | Value |
|---|---|
| `pd` | `PBAR + (x, y, z)` |
| `vd` | `(ẋ, ẏ, ż)` |
| `Rd` | `Roty(pitch)`; positive pitch leans forward |
| `wd` | `ŷ · pitch_dot`, the rotation rate about the y axis |
| `q_goal` | `joint_goal(hip, knee)` |

`t % T_last` loops it. Each motion ends where it starts, so cycle 2 repeats
cycle 1 exactly: we measured a 0.0000 rad joint difference.

### 15.1 Yes: one spline per pair of body positions, step by step

**What gets splined:** only the 6 numbers of the pelvis waypoint,
`(x, y, z, pitch, hip, knee)`. All 6 are splined together: each segment is
one cubic per number, with the same start and end times. **The joint angles
are never splined.** At every tick the IK takes the splined pelvis pose and
finds the joint angles that hold the hands on the bar while putting the
pelvis there. The hip/knee numbers only set the joint goal `q_goal` for
the legs.

**The muscle-up, segment by segment** (a "segment" is one spline, from one
knot to the next):

```
time:   0      1        3        4.5       6        7.5       9       10.5      12
        HANG ─ HANG ──── PULL ──── DIP ──── SUPPORT ─ SUPPORT ── DIP ──── PULL ──── HANG
        hold    pull up   transition  press    hold      lower     lower     lower
             (1 spline)  (1 spline) (1 spline)        (1 spline)(1 spline)(1 spline)
```

So **from the bottom to the pull-up is one spline** (HANG → PULL, 1 → 3 s),
**the transition over the bar is the next** (PULL → DIP, 3 → 4.5 s), and
**the press to the top is the next** (DIP → SUPPORT, 4.5 → 6 s). The way
down is the same three in reverse. A hold (HANG → HANG, SUPPORT → SUPPORT)
is a "spline" from a point to itself with zero velocity at both ends, so it
just sits there.

**How `trajectory(t)` evaluates one tick** (update 2; the final's `Scenario.fields(t)` is the same):

1. `t = t % 12`: wrap time into the cycle.
2. `k = next(k … if t <= T[k+1])`: find which segment `t` is in, e.g.
   t = 2.0 → segment k = 1 (HANG at 1 s → PULL at 3 s).
3. Get that segment's end velocities with `vel(k)` and `vel(k+1)`.
4. `spline(t − T[k], T[k+1] − T[k], P[k], P[k+1], v0, vf)` returns the
   position and velocity of all 6 numbers at that moment.
5. Turn them into `pd, vd, Rd, wd, q_goal` (table above).

**The end velocities, i.e. why it doesn't stop at PULL or DIP.** HW5 P1(b)
problem: if every segment started and ended at rest, the body would stop
dead at PULL and again at DIP. So an interior knot gets the average velocity
of its two neighbors (Catmull–Rom):

```
v(PULL) = (DIP − HANG) / (4.5 − 1.0)       z: (−0.15 − (−0.73)) / 3.5 = +0.166 m/s
v(DIP)  = (SUPPORT − PULL) / (6.0 − 3.0)   z: (+0.12 − (−0.44)) / 3.0 = +0.187 m/s
```

HANG at 1 s and SUPPORT at 6 s border holds, so their velocity is 0. That's
a real stop.

**Worked example: z on the pull segment (HANG at 1 s → PULL at 3 s).**
`p0 = −0.73`, `pf = −0.44`, `v0 = 0` (leaving a hold), `vf = +0.166`,
`T = 2 s`. The cubic through those 4 conditions (HW5 P1 / `TrajectoryUtils`):

```
c = 3(pf − p0)/T² − vf/T − 2 v0/T  = 0.2175 − 0.0829 − 0 = +0.1346
d = −2(pf − p0)/T³ + vf/T² + v0/T² = −0.0725 + 0.0414 + 0 = −0.0311
z(τ) = −0.73 + 0·τ + 0.1346 τ² − 0.0311 τ³        τ = t − 1 s
```

Check: z(2) = −0.73 + 0.538 − 0.249 = −0.440 ✓ (PULL).

**What the pelvis actually does in the first half** (from `trajectory()`):

| t (s) | Segment | x | z (rel. bar) | ż (m/s) |
|---|---|---|---|---|
| 0.0 | hold | −0.030 | −0.730 | 0 |
| 1.0 | hold ends | −0.030 | −0.730 | 0 |
| 1.5 | pull | −0.040 | −0.700 | +0.111 |
| 2.0 | pull | −0.064 | −0.626 | +0.176 |
| 2.5 | pull | −0.097 | −0.532 | +0.194 |
| 3.0 | **PULL** (passes through) | −0.130 | −0.440 | +0.166 |
| 3.75 | transition | −0.202 | −0.299 | +0.202 |
| 4.5 | **DIP** (passes through) | −0.250 | −0.150 | +0.187 |
| 5.25 | press | −0.184 | +0.020 | +0.223 |
| 6.0 | **SUPPORT** (stops) | −0.120 | +0.120 | 0 |

The body never stops between 1 s and 6 s. It slows slightly at each pass
point (ż 0.194 → 0.166 → 0.202), because the Catmull–Rom average is a bit
lower than the speed mid-segment. x goes back (−0.03 → −0.25) and then
forward (→ −0.12): the body swings behind the bar to get the chest over it,
then comes forward on top.

**Smoothness:** position and velocity match at every knot (each pair of
neighboring segments shares the knot's velocity), so the motion is C¹, as
HW6 P4 asks. Acceleration jumps at the knots, which a cubic can't avoid.

---


## 16. The ROS node: one 10 ms tick

`FinalNode` (`node.py`).

**Startup:**

1. Read the parameters: `case` and its options (`target`, `dz`, `bottom`,
   `top`, ...), and the IK switches `mode`, `priority`, `damping`,
   `sliders`.
2. Build the two chains. This reads `/robot_description` from
   `robot_state_publisher`.
3. Build the scenario (`make(case, ...)`) and `G1`. `G1` runs
   Newton–Raphson onto the bar.
4. For `case=muscleup`, open the slider window (§34).
5. Create the publishers and the TF broadcaster.
6. Wait until something subscribes to `/joint_states`
   (`robot_state_publisher`).
7. Start a 100 Hz timer. `t` starts at −dt, so the first tick is t = 0.

**Each tick (`update`):**

1. `t += dt`
2. Sliders, if open: move the bottom and top heights toward the sliders at
   most 0.3 m/s, and write them into the scenario (`sc.heights`).
3. `tg = sc.target(t)`, `out = g1.step(tg)`.
4. Sliders: write (commanded z, actual z, out of reach) for the readout.
5. Log the phase names and the first joint per arm that reaches a limit.
6. Publish:

| Output | Content |
|---|---|
| TF `world → pelvis` | `Transform_from_Rp(g1.Rc, g1.pc)`: the floating base |
| `/joint_states` | 29 joints `g1.qc` plus 14 finger constants, with velocities |
| `/pose`, `/twist` | the **desired** pelvis pose and velocity, for comparison and plotting |
| `/visualization_marker_array` | the bars, as cylinders rotated by Rotx(π/2) so they lie along y |

---

## 17. Singularities: what happens when the pelvis is out of reach

### 17.1 The singularity, physically

An arm is singular when it's **straight**. For the G1 the elbow joint is
0 rad when bent 90° and about 1.45 rad when straight; the URDF lets it go
to 2.09, but that's bending backwards. At straight, no joint motion moves
the hand further from the shoulder. The 3×4 shoulder + elbow position
Jacobian loses rank, and its σ_min goes to 0.

### 17.2 The singularity, in our equations

The singularity shows up in `J_t`, the stack of grip, torso and waist rows.
Its rows become dependent: with straight arms, "hands stay on the bar" and
"pelvis goes lower" can't both be met. The four smallest singular values of
`J_t` (19×23):

| Pose | Smallest σ of `J_t` |
|---|---|
| Hang (arms bent) | 0.181, 0.105, 0.074, 0.049 |
| **Arms straight** (`extend_low`, t = 6, elbows at 1.30) | 0.209, 0.117, **0.0093, 0.0059** |

Damped gain in the weakest direction: `0.0059/(0.0059² + 0.05²) ≈ 2.3`. The
undamped gain would be `1/0.0059 ≈ 170`.

`J_grip` on its own is never singular (σ from 3.0 down to 0.18–0.20 in both
poses), because the pelvis columns can always move the hands. That's why
γ_p can be small.

Note also that at the hang the smallest σ (0.049) is right at γ_t = 0.05.
That's why the torso lags by up to 17 mm in the normal motion, when the
arms are near straight at the hang: damping trades a little tracking for
smooth joints.

### 17.3 What each method does (measured)

**Pelvis too low (`extend_low`).** The arms are fully straight with the
pelvis at about −0.78. Each cell is the worst hand error / max joint speed
(rad/s) / velocity reversals in one loop.

| Target z | Ours | `priority=false` (one solve, all rows equal) | `damping=false` (γ = 1e-6) |
|---|---|---|---|
| −0.85 | 0.1 mm / 1.37 / 0 | 24 mm / 1.37 / 0 | 0.3 mm / 2.51 / 399 |
| −0.95 (default) | 0.1 mm / 1.37 / 0 | 53 mm / 1.37 / 0 | 0.4 mm / 2.50 / 401 |
| −1.00 | 0.1 mm / 1.37 / 0 | 55 mm / 1.37 / 0 | 0.5 mm / 2.53 / 406 |
| −1.50 | 0.3 mm / 2.50 / 0 | 65 mm / 2.50 / 0 | 0.3 mm / 2.57 / 387 |
| −3.00 | 0.3 mm / 2.57 / 0 | 91 mm / 2.50 / 0 | 0.2 mm / 2.51 / 373 |

**How to explain the three columns:**

1. **Ours.** The robot hangs at full stretch with its hands on the bar. The
   pelvis stops at the edge of reach, so its error is just the unreachable
   distance (170 mm for a −0.95 target). The elbows stop at the 1.30 lock.
   Joint speeds stay low, there's no oscillation, and the size of the
   impossible request doesn't matter.
2. **`priority=false`.** Least squares splits the conflict between the
   torso and the hands, so the hands slide off the bar, and further the
   further away the target is.
3. **`damping=false`.** The gain 1/σ is huge in the singular direction, so
   each step overshoots and the next one swings back: the joints chatter
   (about 400 reversals), and the next loop doesn't repeat (0.049 rad
   off). The hands stay on only because the primary correction, the limit
   rows and the speed cap are still there. In update 2, with no speed cap,
   the same test reached about 900 rad/s and bent the elbows backwards.
   **Priority alone doesn't save you without damping.**

### 17.4 What each design choice buys (measured with it removed)

| Change | Without it |
|---|---|
| Primary correction (`priority=true`) | hands 24–91 mm off the bar (target −0.85 to −3.0) |
| Grip rows stacked into task t | torso 30–90 cm off, even in the normal muscle-up |
| Waist rows | waist rides to its 0.52 limit pressing to support |
| Damping | about 400 velocity reversals at straight arms; loops don't repeat |
| Torso error cap `emax` | 226 velocity reversals with the pelvis 0.40 m sideways (former `side` case) |
| Speed cap `vmax` | 8.9 rad/s and 1.8 mm grip error dragging the slider to −1.2/+0.6 |
| Both caps | 66 rad/s, 304 reversals, hands 66 mm off at target −1.5 |
| Joint limits as primary rows | joints pass their limits (update 2: up to 4.5 rad) |

---

## 18. Measured results

The default muscle-up (bottom −0.78, top +0.19), one 13 s loop:

| Metric | Value |
|---|---|
| Worst grip-point error | 0.2 mm |
| Worst torso error | 17.4 mm, only in z, while lowering into the hang (t = 12.9 s) |
| Fastest joint | 2.30 rad/s |
| Biggest one-step jump | 0.023 rad |
| Velocity reversals | 0 |
| Joint-limit overshoot | 0.0000 rad; no joint reaches a limit |
| Elbows at the hang / support holds | 0.96 / 1.05 rad (straight 1.45, lock 1.30) |
| Waist | at most 0.003 rad |
| Loop 2 vs loop 3 | 0.0000 rad |

What isn't modeled: forces, torques, dynamics (can 25 N·m shoulders lift the
G1?), collisions with the bar, and finger contact.

---

## 19. "Walk us through X": spoken answers

Each of these is about a minute out loud. Say the bold sentence first.

**"Walk us through your DOFs."**
**35 total, 23 in the IK: 6 for the floating pelvis, 3 waist, and 7 per arm.**
The other 12 are the legs. They appear in no task Jacobian, so we don't solve
for them; they just follow their joint goal. The 14 finger joints are fixed
angles. We specify 10 grip rows, 6 torso rows and 3 waist rows, so 4 are
left: 2 per arm (elbow swivel and roll about the bar), chosen by the joint
goal.

**"Walk us through how one hand is constrained."**
**3 position constraints and 2 orientation constraints; roll about the bar is
free.** We get the palm pose and Jacobian from our HW5 chain, shift to the grip
point with `Jv − [r]× Jw`, and add the pelvis columns to get a 6×23 world
Jacobian (Multiple Kinematic Chains). The first three rows and `e_p` give the
position task. For orientation we take the hand axis `a` that should lie
along the bar. `a × ŷ` is the small rotation that would align it. We keep
only its x and z components with `PERP`, and the matching ω_x and ω_z rows.
Dropping the ω_y row is what leaves the roll free.

**"Walk us through one IK step."**
**Solve everything with the joint goal in the null space, cap it, then
correct the grip: the lecture's primary/secondary formula.**

1. Build the grip rows (primary) and the torso and waist rows. Each reference
   is `ẋ_d + λ e`, with the error stored last tick; the torso error capped.
2. Secondary: `q̇_s = J_t† ẋ_rt + (I − J_t† J_t) q̇_goal`, every inverse damped.
3. Scale `q̇_s` down if anything in it is faster than 2.5.
4. Primary: `q̇_c = J_p† (ẋ_rp − J_p q̇_s) + q̇_s`.
5. If a joint would pass its limit, add a primary row holding it on the
   limit, and solve again.
6. Integrate the pelvis position, the pelvis rotation (an exact rotation
   about ω), and the joints; run forward kinematics and store the error.

**"Walk us through what happens at a singularity."**
**When the pelvis target is too low, the arms straighten and the pelvis can
no longer go lower without the hands leaving the bar.** In our terms `J_t`
loses rank: its smallest σ drops to 0.006. Damping turns 1/σ into
σ/(σ² + γ²), so the gain in that direction goes to 0 instead of infinity.
The primary correction puts the hands back on the bar (0.1 mm). The pelvis
just stops at z ≈ −0.78, and the elbows stop at the 1.30 lock. With one
solve and all rows equal, the hands slide 5–9 cm off the bar. With no
damping, the joints chatter.

**"Walk us through the trajectory."**
**Only the pelvis is planned: position, orientation, and the leg posture,
through keyframes.** The muscle-up keyframes are hang, pull, dip and
support, over a 13 s loop. Each field is a cubic spline, with the average
velocity at interior knots and zero velocity at the holds. The scenario
hands the IK `p_d, v_d, R_d, ω_d`, the grip targets and `q_goal`. The
spline velocities are feedforward; `p_d` and `R_d` give the feedback error.

**"Why damped? And why no weights?"**
**Damped keeps the speeds finite near singularities; we don't need weights
because the waist has its own task rows.** Damping adds γ²I before the
inverse, which caps the gain at 1/(2γ). γ_p = 0.02 on the grip: the grip
Jacobian always has full rank, because the pelvis columns are in it.
γ_t = 0.05 on task t, as in Set 7: that's where the singularity is.

**"How does it start?"**
**Newton–Raphson onto the bar.** It's the same step with λ = 1/dt, so
Δq = J† e, run 300 times from an arms-up guess. The guess picks the solution
branch.

---

## 20. Quiz questions and answers

**DOFs**

1. *How many DOFs?* 35 = 6 floating + 29 actuated (12 legs, 3 waist, 14 arms).
   The IK solves for 23 (no legs). The fingers (14) aren't in the IK.
2. *How many do you specify?* 19 in `mode=full` (10 grip + 6 torso + 3
   waist). 4 are left over.
3. *Are they all needed?* The 12 legs aren't. They're decoupled (zero columns
   in every task), so they're out of the solve and follow their joint goal.
   The 23 that matter are the pelvis, waist, and arms.
4. *Why does the pelvis need DOFs if it isn't actuated?* Because it moves.
   The hands are fixed, so moving the pelvis is how the body moves. We
   integrate it and broadcast its TF.
5. *Redundancy per arm?* 7 − 5 = 2: elbow swivel, and roll about the bar.
6. *What's in each chain?* pelvis → 3 waist → 3 shoulder → elbow → 3 wrist →
   palm, which is 10 joints. The waist is shared by both chains.

**The hand constraints**

7. *Name the 5.* Grip point x, y, z, plus no tilt of the grip axis about world
   x or world z.
8. *How did you code the 2 orientation rows?* The error is
   `PERP @ cross(R @ GRIPAXIS, ŷ)` and the rows are `PERP @ Jh[3:6]`, with
   `PERP = [[1,0,0],[0,0,1]]`.
9. *Why does `a × ŷ` have only 2 components?* It's perpendicular to ŷ, so
   its y component is always 0.
10. *Why not constrain all 6?* The hand has to roll over the bar during the
    turnover.
11. *Why the `GRIP` offset?* The bar sits at the base of the fingers, not at
    the palm-frame origin. We use `p + R·GRIP` and `Jv − [r]× Jw`.

**Primary and secondary**

12. *Write the formulas.* `q̇_s = J_t†ẋ_rt + (I − J_t†J_t)q̇_goal`, then
    `q̇_c = J_p†(ẋ_rp − J_p q̇_s) + q̇_s` (GI §3).
13. *What's in the primary?* The 10 grip rows, plus a row for any joint
    that would pass its limit this step.
14. *What does `I − J_t† J_t` mean physically?* The motions that change none
    of the task rows: moving the arms (elbow swivel, roll about the bar)
    while the hands, torso and waist stay put.
15. *Do the tasks have equal weight?* No: the grip wins. With everything
    reachable the correction is zero and it makes no difference; when they
    conflict, the correction puts the hands back and the torso gives.
16. *Why can't the torso pull the hands off?* Whatever `q̇_s` does to the
    hands, the correction undoes: `J_p q̇_c ≈ ẋ_rp`.

**Singularities, damping, caps**

17. *What's the singularity?* A straight arm. `J_t` loses rank (σ goes to
    0.006).
18. *What happens when the target is too low?* The hands stay at 0.1 mm. The
    pelvis stops at −0.78 and the elbows at 1.30, with speeds of 1.4 rad/s.
19. *Damping in SVD terms?* 1/σ becomes σ/(σ² + γ²). The max gain is
    1/(2γ), and the gain goes to 0 as σ → 0.
20. *Why two γ?* The grip Jacobian is never singular, because it includes
    the pelvis columns, so γ_p = 0.02 keeps it nearly exact. Task t is where
    the singularity is, so γ_t = 0.05 (Set 7).
21. *Why the error cap?* λe grows with the distance to an impossible target.
    The cap limits the feedback to 2 m/s. 0.10 is the largest value that
    doesn't oscillate (§12.2).
22. *Why the speed cap?* Near a singularity one step can be too big for the
    linearization, and the hands slip. 2.5 is just above the normal
    motion's 2.30 peak, so it never acts then.
23. *What does damping cost?* Accuracy: the torso lags up to 17 mm near the
    straight-arm hang.

**Mechanics**

24. *λ?* 20 /s. The error decays as `e^(−λt)`, a 50 ms time constant.
25. *Feedforward vs feedback?* Feedforward is the spline velocity `ẋ_d` (zero
    for a still bar). Feedback is `λe`.
26. *Why `Rotn` for the pelvis?* It's the exact rotation about a constant ω,
    so R stays orthonormal.
27. *How is the start found?* Newton–Raphson: λ = 1/dt gives Δq = J† e.
28. *Who publishes the link transforms?* We publish `world → pelvis`;
    `robot_state_publisher` turns `/joint_states` into everything below it.
29. *What's missing from the model?* Dynamics and torques, collisions, and
    finger contact.

---

## 21. Symbols, gains, and where they live in the code

| Symbol | Value | Meaning | Code |
|---|---|---|---|
| N | 23 | IK unknowns: pelvis (6) + 17 upper-body joints | `N` in `robot.py` |
| `q_c`, `p_c`, `R_c` | 29, 3, 3×3 | joint command, pelvis position and orientation | `self.qc`, `self.pc`, `self.Rc` |
| `q̇_c` | 23 | `[v, ω, 17 upper-body joints]`, what the IK solves | `qcdot` |
| q̇ | 35 | `[v, ω, 29 joints]`, returned and published | `qdot` |
| `J_p`, `ẋ_rp` | 10×23 (+ lock rows) | primary: grip + joint limits | `Jp`, `xrp` |
| `J_t`, `ẋ_rt` | 19×23 | task t: primary + torso + waist | `Jt`, `xrt` |
| `e` | | error stored last tick: grip (10), torso (6) | `self.err` |
| `q̇_goal`, `q_goal` | 23, 29 | joint goal velocity, joint goal | `qgdot`, `qgoal` |
| `q̇_s` | 23 | secondary motion | `qsdot` |
| `J†` | | damped inverse `Jᵀ(JJᵀ + γ²I)⁻¹` (`J_Dinv`) | `dinv(J, gamma)` |
| λ | 20 /s | task feedback gain | `self.lam` |
| λ_s | 5 /s | joint goal gain | `self.lams` |
| `kgoal` | 3 / 1 / 0.1 / 0 / 1 | joint goal gain multiple: shoulder roll / yaw / elbow / shoulder pitch / rest | `KROLL`, `KYAW`, `KELBOW` |
| γ_p | 0.02 | primary damping | `self.gamma` |
| γ_t | 0.05 | task t damping | `self.gammat` |
| e_max | 0.10 m / rad | torso feedback error cap | `self.emax` |
| v_max | 2.5 | speed cap on `q̇_s` | `self.vmax` |
| dt | 0.01 s | step / timer period | `self.dt` |
| `GRIP` | (0.062, ∓0.038, 0) | palm → grip point | `robot.py` |
| `GRIPAXIS` | −z (left), +z (right) | palm axis along the bar | `robot.py` |
| `PERP` | `[[1,0,0],[0,0,1]]` | keeps the x, z rows | `robot.py` |


---
---

# Part II: The Final Version (`muscleup/`)

Everything here uses only what we did in class: our HW5 `KinematicChain`,
the hand Jacobians combined with the floating base (Multiple Kinematic
Chains), the damped inverse (GI §1.5), the primary + secondary formula
(GI §3), a joint goal as the secondary (GI §3.3, Set 7 2(c) joint centering,
Set 7 3(c) "keep the elbow bent"), extra task rows (Set 7 2(b)),
Newton–Raphson for the start (IK §1), and `spline` keyframes. The ROS package is
now called `muscleup`. Updates 1 and 2 are in `archive/`.

## 22. What changed, in one table

| Problem in update 2 | Fix | Result |
|---|---|---|
| The body hung with its center of mass up to **18.8 cm behind the bar**. The hands roll freely on the bar, so they can't hold that (it needs 67 N·m about the bar; the wrists are rated 5 N·m). A real robot would swing. | New pelvis waypoints: x = −0.03 / −0.11 / −0.10 / −0.09 (hang / pull / dip / support), leaning back to pull and forward in support | center of mass within 2.4 cm of the bar's vertical plane through the whole muscle-up |
| **Elbows drifted out into a "chicken wing"** (16–21 cm out, shoulder roll up to 2.22 against a 2.25 limit). Nothing controlled the arm's 7th DOF. | Joint goal for the **shoulder roll** (tucked, 0.20 rad) in the secondary task | no joint reaches a limit in the normal muscle-up |
| **Joints could pass their limits**: update 2's limit push was the lowest priority | Joint limits are **rows added to the primary task** | 0.0000 rad overshoot in every case |
| Past full extension the elbow could **bend backwards** (URDF limit 2.09; straight is 1.45) | Elbow limit set to **1.30 rad** (99.7 % of reach) | never past straight |
| After the arms had been straight, they **stayed straight** and the robot came back on a different arm configuration | Elbow joint goal **bent** (0 rad) with a small gain (Set 7 3(c)) | recovers; every loop repeats exactly |
| After full extension the forearm "unwound" (wrist roll 1.67 → 0.17) | Wrist joint goals at their muscle-up values (roll ±1.2, pitch −0.45) instead of 0 | same as above |
| Update 2 used a **weighted** pseudo-inverse and a three-level priority, neither of which was taught | The lecture's primary + secondary (GI §3) with damped inverses only; the waist is held straight by 3 task rows instead of a weight | normal torso lag 17.4 mm (was 11.1 mm); everything else the same or better |
| An impossible torso target asked for unbounded speed; near a singularity big steps made the hands slip | Torso error cap `emax` = 0.10 and speed cap `vmax` = 2.5 (§12.2) | hands ≤ 0.9 mm in every case, no oscillation |

What did **not** change: the 5-row grip with free roll about the bar, the
floating base, the 6×23 hand Jacobian, damping, the grip winning over the
torso, the keyframe splines, the 100 Hz node.

---

## 23. How to run it

Everything is in [`commands.md`](commands.md): one `ros2 launch` per case
(`case:=extend_low`, `case:=asym`, ...).

The numbers in this guide come from running the same `G1` and scenarios
offline (no ROS), and recording, for one loop of the case:

* **hands on the bar**: worst grip error per hand;
* **torso**: how far it fell short, per component;
* **joints**: max speed, biggest jump in one 10 ms step, velocity reversals
  (oscillation), any limit overshoot and which joints reached a limit;
* **arm out of reach**: which arm went straight first (elbow at 1.30);
* **recovery**: how long after the torso target comes back in range the
  torso is within 10 mm again; whether the next loop repeats exactly.

While running live, the terminal prints the first joint per arm that
reaches a limit, and when an arm goes straight.

---

## 24. What was wrong with update 2's muscle-up

1. **It wasn't balanced.** The grip leaves roll about the bar free, so the
   hands can't push back on a body whose center of mass (COM) is in front
   of or behind the bar. Update 2's waypoints (DIP at x = −0.25, SUPPORT at
   −0.12) put the COM up to 18.8 cm behind the bar: 36 kg × 9.81 × 0.188 ≈
   67 N·m to hold, and the wrists are rated 5 N·m. We measured this once
   with a whole-body COM calculation and retuned the waypoints until the
   COM stayed over the bar. The fix lives entirely in the waypoints, so the
   IK didn't need a COM task.
2. **The arms rode their limits.** Each arm has 7 joints for 5 grip
   constraints, and nothing chose the spare motion (posture gain 0 on
   the shoulders and elbows). Newton–Raphson landed on a branch with the
   elbows flared out, the shoulder roll at 2.22 (limit 2.25) and an elbow
   0.009 rad from its limit. Only the lowest-priority push held them.
   That's the "weird" look.
3. **Limits could be crossed** whenever a task needed it, because the push
   was the last thing solved.

---

## 25. The final IK

`muscleup/ik.py`, `G1.step()` and `G1.solve()`. Every formula is from the
lecture notes (Part I, §8–14 has the details):

```
ẋ_r  = ẋ_d + λ e(t_{k−1})                          reference          (IK §3.2)
J†   = Jᵀ (J Jᵀ + γ² I)⁻¹                           damped inverse     (GI §1.5)
q̇_s  = J_t† ẋ_rt + (I − J_t† J_t) q̇_goal            secondary          (GI §3)
q̇_c  = J_p† (ẋ_rp − J_p q̇_s) + q̇_s                  primary correction (GI §3)
q̇_goal = λ_s · kgoal · (q_goal − q)                   joint goal         (GI §3.3)
```

| | Rows | In | Damping |
|---|---|---|---|
| **grip**: each hand to its own target point (3) + axis along the bar (2) | 10 | primary and task t | γ_p = 0.02 |
| **joint limits**: a joint that would cross a limit this step lands exactly on it | 0–17 | primary and task t | (same) |
| **torso**: only the pelvis components the mode prescribes | 1–6 | task t | γ_t = 0.05 |
| **waist straight** | 3 | task t | (same) |
| **joint goal**: wrists, shoulder roll (elbows in), shoulder yaw, elbow bent; free torso components back to their waypoints | null space | secondary | — |

**Why this structure.** When everything is reachable, `q̇_s` already meets
the grip and the correction is zero. When the torso is out of reach, the
correction puts the hands back, so only the torso gives (§11.3). With
`priority=false` there's no correction (one solve, all rows equal).

**What changed from update 2, and why.** Update 2 solved the torso inside
the grip's null space with a *weighted* pseudo-inverse (waist weight 0.15)
and a three-level priority. Weighted inverses weren't covered in class, so
the final uses only the lecture's formulas:

* the weights' job (keep the waist straight) is now 3 waist rows in task t;
* the priority is the GI §3 primary + secondary, with the grip as primary.

The cost is a little torso tracking: the normal muscle-up's worst torso
error went from 11.1 mm to 17.4 mm (still only near the straight-arm hang).
The hands, the limits and every out-of-reach behavior are the same or
better.

**Joint limits as primary rows.** Solve; predict `q + dt·q̇_c`; for each
joint that would land past a limit, add a row `e_iᵀ` to the primary with
`ẋ_r = (limit − q_i)/dt`; solve again (at most 8 times). It's Set 7 2(b)'s
extra task row, with the row picking out one joint. Being in the primary, it
ranks with the grip, above the torso. The legs aren't in any task, so they
are simply clipped. Details in §13.2; why the elbow stops at 1.30 too.

**The torso mode** (`mode:=`) picks which rows of `[I₆ 0]` are in task t:

| Mode | Prescribed | Free |
|---|---|---|
| `full` (default) | x y z roll pitch yaw | — |
| `pos` | x y z | orientation |
| `upright` | x z pitch yaw | sideways y, roll |
| `height` | z | everything else |

Free components are pulled back toward their waypoint values by the joint
goal, so they move when the grips need them and come back when they don't.

**The joint goal** (§13.1):

| Joint | `q_goal` | Gain × λ_s | Why |
|---|---|---|---|
| waist, legs | 0 / the keyframe's hip and knee | 1 | stand straight; legs follow the keyframes |
| wrist roll, pitch | ±1.2, −0.45 | 1 | where they sit in a clean muscle-up |
| **shoulder roll** | **0.20** (tucked) | 3 | picks the elbow position on its swivel circle (section 31) |
| shoulder yaw | 0 | 1 | stops the upper arm twisting |
| **elbow** | **0** (bent 90°) | 0.1 | as Set 7 3(c): bend again after being straight |
| shoulder pitch | — | 0 | left to the tasks |

**The two caps** (full explanation, sweeps and alternatives in §12.1–12.2;
this is the short version to say out loud):

| Cap | What it does | Why we need it | Why this value |
|---|---|---|---|
| `emax = 0.10` m / rad | the torso error fed back is at most 0.10, so the feedback asks for at most λ·0.10 = 2 m/s | an impossible target makes λe grow without bound; without the cap the joints oscillate (226 reversals with the pelvis 0.40 m sideways) | largest value with no oscillation (0.15 oscillates); the normal muscle-up's error is only 17 mm, so it never acts there |
| `vmax = 2.5` | after the secondary solve, scale all of `q̇_s` down so nothing is faster than 2.5 (joints rad/s, pelvis m/s and rad/s); the grip correction is added after | near straight arms one step can be too big for the linearization and the hands slip (8.9 rad/s, 1.8 mm on a big slider drag) | just above the normal muscle-up's own 2.30 peak, so it never acts there; lower values make the normal motion lag (48 mm at 1.5) |

Both caps are our additions; the homework never asked for an unreachable
target. Turn both off and an `extend_low` target of −1.5 gives 66 rad/s, 304
reversals and the hands 66 mm off the bar. Raising the damping instead
(γ_t = 0.1) would make the normal motion lag 34 mm and still reach 7 rad/s.

---

## 26. Straight arms at the bottom (`extend_low`)

```
t 0–1    bent-arm hang (pelvis 0.73 below the bar)
t 1–3    lower to z = −0.78: the arms reach full extension
t 3–5    keep going to z = −0.95: 17 cm out of reach
t 5–7    hold it there
t 7–9    target comes back to −0.78
t 9–11   back to the hang
t 11–16  a pull-up and lower: does the normal motion resume?
```

| Question | Measured |
|---|---|
| Hands on the bar? | yes: worst 0.1 mm |
| What gives way? | the torso: it stops 170 mm short, almost all in z (x 8 mm) |
| What do the arms do? | both go straight together (t = 3.64, elbows at the 1.30 limit) |
| Joints jump? | no: max 0.014 rad in one step, 1.37 rad/s |
| Oscillate? | no: 0 velocity reversals |
| Any limit crossed? | no (0.0000) |
| Recovery? | the torso is back within 10 mm **0.14 s** after the target is in reach again |
| Resumes smoothly? | yes: the pull-up afterwards is the normal one, and the next loop repeats exactly |

**Why it behaves:** the grip is the primary, so only the torso can give.
At straight arms `J_t` loses rank (σ → 0.006). The damping turns the gain
1/σ into σ/(σ² + γ²) → 0, so the secondary stops asking, the caps keep the
request finite, and the primary correction holds the hands. The elbow limit
stops the arm just short of straight, so it can bend again. The elbow joint
goal makes sure it does.

**With a switch changed** (add it to the launch command, e.g.
`case:=extend_low priority:=false`):

| Case | Result |
|---|---|
| `target:=-1.5` (72 cm out of reach) | hands 0.3 mm, 2.5 rad/s (at the speed cap), no oscillation, recovery 0.47 s: the size of the error doesn't matter |
| `priority:=false` (no primary correction: one solve, all rows equal, like update 1) | hands **53 mm off the bar**: least squares splits the error between the hands and the torso |
| `damping:=false` | hands stay on (0.4 mm, thanks to the correction, the limit rows and the caps), but the joints **chatter** (401 velocity reversals) and the next loop doesn't repeat (0.049 rad off). Same lesson as Set 7 3: without damping, a singularity makes the joints oscillate |

---

## 27. Straight arms at the top (`extend_high`)

Muscle-up to support (pelvis 0.12 above the bar), then the pelvis is
pushed up to 0.40, past arm lockout; hold; back to support; lower. The legs
straighten while pressing (hip −0.4), so the piked thighs don't pass
through the bar on the way back.

* Hands 0.2 mm. The torso stops 207 mm short (z): the pelvis stays at
  +0.19.
* Both arms go straight together (t = 7.44). The waist stays straight
  (0.008 rad): its task rows keep it from folding to gain height.
* No limit crossed, no jump (0.025 rad), 2.5 rad/s, one velocity reversal.
* Recovers: back within 10 mm **0.56 s** after the target comes back under
  +0.21; the lowering is the normal one and the next loop repeats exactly.

Without the bent-elbow goal this case did **not** recover: after the
press the arms stayed straight (elbow 1.30 instead of 0.25), and the
robot held support with its shoulders and wrists instead. The lowering
then ran up to 105 mm off. That's what the Set 7 3(c)-style elbow goal is for.

---

## 28. Side to side: the typewriter

`case:=typewriter` (demo 2), a 13 s loop:

1. hold the straight-arm hang (`STRAIGHT`, pelvis −0.78, same as the
   muscle-up's bottom), 1.5 s;
2. pull up to the `PULL` keyframe (pelvis 0.45 m below the bar, elbows
   bent), 2 s, and hold 0.5 s;
3. side to side twice: left, right, left, right (1 s to the first side,
   then 1.5 s per swing), back to the middle;
4. lower to the straight-arm hang, 2 s.

One slider, the **amplitude** `A` (0 to 0.40 m, start 0), sets how far each
swing goes along the bar, in world **y** (+ toward the robot's left hand;
see §3). At `A = 0` it's a plain pull-up and lower. The hands stay where
they are. How the slider reaches the keyframes is §34.7.

One loop at each amplitude:

| amplitude | hands | torso short sideways (worst) | joints at a limit | velocity reversals | readout |
|---|---|---|---|---|---|
| 0 | 0.1 mm | 0 mm | none | 0 | green |
| 0.05 | 0.1 mm | 6 mm | none | 0 | green |
| 0.10 | 0.1 mm | 13 mm | none | 0 | green |
| 0.15 | 0.2 mm | 21 mm | none | 0 | green |
| 0.20 | 0.4 mm | 38 mm | near wrist roll, at each side | 7 | red at the sides |
| 0.30 | 0.7 mm | 119 mm | near wrist roll | 16 | red at the sides |
| 0.40 | 0.7 mm | 243 mm | near wrist roll | 20 | red at the sides |

* **What limits first: the near wrist roll**, at about 0.20 m. Moving
  toward the left hand, the left forearm has to twist to keep the hand's
  axis along the bar, and the left wrist roll reaches its limit (the right
  one, swinging right). Its limit row (primary) holds it there, so the
  body can't follow any further.
* **What gives way: the torso**, sideways. The hands stay on (≤ 0.7 mm),
  the elbows stay bent (no elbow lock), and nothing passes a limit. Each
  swing back toward the middle, the torso catches up.
* **Why the torso trails a little even in reach** (6–21 mm): the torso is
  task t, with damping γ_t = 0.05 and below the grip, and the swing is a
  moving target. It grows as the arms twist toward the wrist limit.
* **The velocity reversals** (from 0.20) come from the wrist limit rows
  switching on and off at each side. The hands stay on and the motion
  repeats exactly every loop.
* **Why the pull-up and not the hang:** with bent elbows there's room to
  move. At the straight-arm hang 5 cm sideways was already enough to lock
  an elbow.
* **Why the slider stops at 0.40:** by then the torso is 24 cm short at
  each side; further shows nothing new. The error cap doesn't matter here
  (18 reversals without it, 20 with): the torso is far off only briefly,
  at each side.

## 29. Two grips, one torso: uneven bars and asymmetric grips

The grip task already takes a separate target for each hand, and each
hand's 5 rows are separate rows of the primary. So two grips just means two
different targets against the one shared floating torso. Nothing in the IK
changes. The bars are drawn from the targets: one short bar per hand when
the heights differ.

**`uneven`** (right bar 0.20 m higher; torso mode `upright`): hang,
pull-up, lower. Hands 0.2 mm, prescribed torso components 12 mm. The free
components do what you'd expect: the pelvis shifts up to 100 mm toward the
high bar and rolls up to 16°. With `dz:=0.35`: hands 0.3 mm, torso 60 mm.

**`asym`**, the instructor's experiment:

1. **A feasible asymmetric grip:** right hand 0.10 m higher and 0.05 m
   wider, pelvis at z = −0.62 (bent-arm hang). Everything is met.
2. **Increase the asymmetry** (right grip raised toward +0.45 m):
   * the **right arm limits first**: it goes straight when its grip is
     **0.20 m** up (t = 2.37);
   * from then on the torso gives way. At the worst it is **272 mm
     higher and 105 mm closer to the high hand** than commanded (60 mm in
     x), and its orientation mostly holds (roll 2.6°). The orientation
     rows can still be met; the height can't;
   * the **left arm** absorbs it: its elbow bends further (−0.30 → −0.60)
     as the body is hauled up toward the right grip;
   * the waist barely moves (0.05 rad), because its task rows hold it
     straight;
   * the hands stay on (≤ 0.5 mm).
3. **Change the torso target instead** (pelvis lowered toward z = −0.85):
   again the **right** arm goes straight first (pelvis command −0.72), and
   the left arm stays bent (elbow 0.12).
4. Both times it recovers (within 0.2 s of the last lock) and the next
   loop repeats exactly.

**Why the right arm:** both arms hang from the same torso. The arm whose
grip is farther from its shoulder uses up its reach first. Raising its
grip and lowering the torso both make that arm's needed reach longer.

---

## 30. How much of the torso must you prescribe?

`case:=reach`: the right grip rises while the pelvis is commanded to stay
low and centered. Compare the modes
(`case:=reach dz:=0.10`, offline):

| Mode | Prescribed | Torso error | What the free components did |
|---|---|---|---|
| `full` | x y z roll pitch yaw | **21 mm** (can't reach) | nothing is free |
| `pos` | x y z | 23 mm | yawed 29° and pitched 14°, **no help** |
| `upright` | x z pitch yaw | **10 mm** | slid 57 mm toward the high bar, rolled 5° |
| `height` | z | 11 mm | slid 89 mm, plus 18 mm in x, 13° roll, 16° pitch and 21° yaw nobody asked for |

**Conclusions:**

* **The freedom that helps is sideways shift + roll toward the high grip**,
  the direction the limiting arm runs out of. Freeing the orientation alone
  (`pos`) doesn't help.
* **Prescribing everything over-constrains** an asymmetric reach: it
  forces a level, centered torso that isn't needed.
* **Prescribing only the height under-constrains**: the free components
  wander (21° of yaw). Before the speed cap, that big motion made the
  hands slip at `dz=0.4`.
* **What we use:** `full` for the symmetric motions (with the pelvis x
  chosen so the body stays balanced over the bar), `upright` for uneven
  bars.

So you need the height, the lean (pitch, which is part of the movement)
and the yaw. Leave the sideways shift and roll free whenever the two grips
differ.

---

## 31. The seventh DOF: the chicken dance

Each arm has 7 joints. If the shoulder is fixed and the whole hand pose is
fixed (6 numbers), one motion is left: the **elbow swivel**. The elbow
circles the shoulder–wrist line and the hand doesn't move. (Our grip fixes
only 5 of the hand's 6, so each arm has 2 spare: the swivel and the roll
about the bar.) Physically: elbows in (tucked) vs elbows out (chicken
wing).

**How we drive it:** a joint goal on the **shoulder roll**, in the
secondary task. The null-space projection `I − J_t† J_t` keeps only the
part of that pull that leaves the hands and the torso alone, which is the
swivel. It's Set 7 3(c)'s elbow secondary task applied to the shoulder.

**The dance** (`case:=chicken`, demo 3, a 12.5 s loop): hold the
straight-arm hang (1.5 s), pull up (2 s), then the shoulder-roll goal goes
0.20 → 1.2 rad and back, three times (1 s each way), then lower to the
hang (2 s). `pose:=` picks where it flaps instead of the top of the pull
(hang, support, straight); it still starts and ends in the straight-arm
hang. While it flaps:

* The elbows swing from **0.05 m to 0.14 m** out to the side of the
  shoulders (shoulder roll 0.23 ↔ 0.80).
* Hands 0.1 mm, torso 5.7 mm, 1.0 rad/s. **Nothing else moves**: that's
  what null-space motion means. (The few mm on the torso are because the
  null space of a *damped* inverse is only approximately a null space.)
* `sync:=false` alternates the elbows; still nothing else moves (torso
  6.3 mm).

**The swivel's size depends on the elbow bend.** The elbow moves on a
circle whose radius shrinks as the arm straightens:

| Pose | Elbows swing between |
|---|---|
| top of the pull (well bent) | 0.05 – 0.14 m |
| hang (`pose:=hang`) | 0.04 – 0.08 m |
| straight arms (`pose:=straight`) | 0.05 – 0.06 m: **they barely move** |

**At full extension the seventh DOF is gone.** The circle has zero radius,
so the projection leaves almost nothing of the shoulder-roll pull. The
hands (0.0 mm) and the torso don't notice: the lowest task gives way, as
it should.

---

## 32. The instructor's questions: prepared answers

Say the bold sentence first, then back it with the number.

### "What happens at full extension?"

**The arms go straight (singular). No joint motion can move the hands
farther from the shoulders, so the body can't go any lower: it stops there
with its hands on the bar.** In the equations, `J_t` loses rank and
σ → 0.006. The damped inverse turns 1/σ into σ/(σ² + γ²) → 0, so the IK
stops asking, the caps keep the request finite, and the primary correction
holds the hands. The elbow limit at 1.30
stops the arm just short of straight, so it never bends backwards.
Measured: hands 0.1 mm, torso 170 mm short (only in z), no jump, no
oscillation. The arm's 7th DOF also disappears there.

### "Does it recover when the target returns?"

**Yes: within 0.14 s at the bottom and 0.56 s at the top, and the motion
afterwards is the same as if nothing had happened.** The torso error drops
back under 10 mm, the pull-up that follows is the normal one, and the next
loop repeats exactly. It took three things:

* an elbow limit short of the singularity (at exactly straight it never
  bent again);
* a bent-elbow joint goal (otherwise, after the top press, the arms
  stayed straight and the lowering ran 105 mm off);
* realistic wrist goals (otherwise the forearm twist unwound at full
  extension).

### "Which arm limits the asymmetric case?"

**The arm whose grip is farther from its shoulder: the right arm, when its
grip is raised.** It goes straight once its grip is 0.20 m up (from a
feasible 0.10 m). Then the shared torso gives way: it ends up 272 mm
higher and 105 mm closer to the high hand than commanded, with its
orientation mostly held (roll 2.6°). The left arm bends more (elbow
−0.30 → −0.60) to follow, and the hands stay on (≤ 0.5 mm). Lowering the torso instead also limits
the right arm first.

### "What does the seventh DOF do?"

**It swings the elbow around the shoulder–wrist line without moving the
hand: elbows in or out.** We set it with a shoulder-roll joint goal in
the null space. The chicken dance swings the elbows 0.05 ↔ 0.14 m while
the hands move 0.1 mm. Its range shrinks as the arm straightens and is
gone at full extension. In update 2 nothing set it, and the elbows drifted
out until the shoulders were at their limits.

### "How much of the torso pose must you specify?"

**Height, lean and yaw. For asymmetric grips, leave the sideways shift and
roll free.** Fully specified, a 0.10 m-higher grip is missed by 21 mm.
Freeing the sideways shift and roll halves that (10 mm) by sliding 57 mm
and rolling 5° toward the high bar. Freeing only the orientation doesn't
help. Height alone does about as well but lets the pelvis wander (21° of
yaw). And the x we do prescribe has to be chosen for balance: update 2's
x put the center of mass 19 cm behind the bar.

### "When the tasks conflict, which one gives way, and why?"

**The lower priority always gives way, and the order follows what is
physically impossible versus what is merely different:**

1. **Joint limits and the grip** (the primary) don't give. A joint can't
   pass its stop, and a hand off the bar means the robot falls.
2. **The torso and waist** (the rest of task t) give next. A pelvis a few
   cm off its path is just a slightly different motion. Every out-of-reach
   test shows this: hands ≤ 0.6 mm while the torso falls 15–30 cm short.
3. **The joint goal** (secondary: elbows in/out, wrists, elbow bend) gives
   to everything. With straight arms the chicken dance just stops, and
   nothing else is disturbed.

**How the grip wins (GI §3):** the secondary solves every row at once;
then `q̇_c = J_p†(ẋ_rp − J_p q̇_s) + q̇_s` adds the smallest correction that
puts the hands back. Without it (`priority=false`) least squares splits the
error, and the hands come 53 mm off the bar. The damping and the caps
decide *how* the torso gives way: smoothly, at bounded speed.

---

## 33. Final-version quiz and symbols

**Quick answers**

1. *What's in the primary?* The grip (10 rows) plus a row for every joint
   that would otherwise cross a limit this step.
2. *Why are limits in the primary, with the grip?* A joint can't physically
   pass its stop; ranking the torso above it would ask for a pose the robot
   can't take.
3. *Why stop the elbow at 1.30, not 1.45?* At 1.45 (straight) the elbow
   doesn't change the reach, so an elbow stopped there never bends again.
   1.30 is 99.7 % of the reach.
4. *How is the muscle-up balanced?* The pelvis x waypoints were chosen so
   the center of mass stays over/under the bar (within 2.4 cm). The hands
   roll freely on the bar, so they can't hold an off-center body.
5. *How do you control the elbows?* A shoulder-roll joint goal in the
   null space. The projection turns it into the elbow swivel.
6. *Why a bent-elbow goal with gain 0.1?* It makes the arm bend again
   after being straight. With gain 1 it fought the torso at the top
   press and the joints oscillated.
7. *Why the 2.5 speed cap?* Near a singularity the secondary asks for
   large steps; at 10 ms they break the linearization and the hands slip.
   2.5 is just above the normal muscle-up's 2.30 peak (§12.2).
8. *Why the 0.10 error cap?* An impossible target makes λe grow without
   bound and the joints oscillate. 0.10 is the largest value that doesn't
   (§12.2).
9. *How do you know it recovers?* The torso error is back under 10 mm
   within 0.14 s (bottom) and 0.56 s (top), and the next loop repeats
   exactly.
10. *What does `damping=false` show?* At straight arms the joints chatter
    (401 velocity reversals), like Set 7 3 without damping.
11. *Why no weighted inverse?* It wasn't taught. Its job (keep the waist
    straight) is done by 3 waist rows in task t.

**New symbols**

| Symbol | Value | Meaning | Code |
|---|---|---|---|
| `ELBOW_LOCK` | 1.30 rad | the IK's elbow limit | `robot.py` |
| (straight) | 1.45 rad | elbow at full reach (singular) | comment in `robot.py` |
| `ELBOW_BENT` | 0 rad | elbow joint goal | `robot.py` |
| `TUCK` | 0.20 rad | shoulder-roll joint goal (elbows in) | `robot.py` |
| `WRIST_ROLL`, `WRIST_PITCH` | ±1.2, −0.45 rad | wrist joint goals | `robot.py` |
| `KROLL`, `KYAW`, `KELBOW` | 3, 1, 0.1 | joint goal gain multiples: shoulder roll, shoulder yaw, elbow | `ik.py` |
| `emax` | 0.10 m / rad | torso feedback error cap | `G1.emax` |
| `vmax` | 2.5 | speed cap on `q̇_s` (rad/s, m/s) | `G1.vmax` |
| `MODES` | full, pos, upright, height | which torso components are prescribed | `ik.py` |
| `BOTTOM_REACH`, `TOP_REACH` | −0.80, +0.21 | slider readout reach limits | `scenarios.py` |
| `RATE` | 0.3 m/s | slider target rate limit (every slider) | `node.py` |
| `OFFSET_MAX` | 0.40 m | bar offset slider range | `scenarios.py` |
| `SPACING_MIN`, `SPACING_MAX` | 0.25, 0.85 m | hand spacing slider range | `scenarios.py` |
| `SIDEWAYS_MAX` | 0.40 m | typewriter amplitude slider range (0 to this) | `scenarios.py` |
| `STRAIGHT` | pelvis −0.78 | straight-arm hang the typewriter and chicken start and end in | `scenarios.py` |
| `Y_MISS` | 0.03 m | typewriter readout: sideways miss that counts as out of reach | `node.py` |
| `STOPW`, `STOPLO`, `STOPHI` | table | measured pelvis stop heights vs hand spacing | `scenarios.py` |

---

## 34. The slider window: how it works

Launching the default case (`ros2 launch muscleup final.launch.py`) opens a
small window next to RViz with four sliders: the **bottom** (hang) pelvis
height and the **top** (support) pelvis height, both relative to the bar
(z), the **bar offset**, which splits the bar into two uneven bars (§34.5),
and the **hand spacing** along the bar (§34.6). The typewriter
(`case:=typewriter`) opens the same kind of window with one slider, the
**side-to-side amplitude** along the bar (y, §34.7). Directions are in §3.

It's the `Sliders` class at the bottom of `node.py`, and it's generic: each
case lists its sliders in `sc.sliders` as `(key, label, lo, hi, start)`,
and the window builds one slider per entry. A case with no sliders opens no
window.

### 34.1 The pieces

```
 Tk window (its own thread)                    FinalNode.update(), every 10 ms
 ┌─────────────────────────────┐               ┌───────────────────────────────────────┐
 │ Bottom slider  −1.20 … −0.50│── writes ───▶ │ win.bottom, win.top  (what you asked) │
 │ Top slider     −0.05 … +0.60│   floats      │ hz ← hz + clip(want − hz, ±RATE·dt)   │
 │   ▲ start marker            │               │ sc.heights(hz_bottom, hz_top)         │
 │ [Reset to the start]        │               │ tg = sc.target(t); g1.step(tg)        │
 │ readout (red / green)       │◀── reads ──── │ win.state = (cmd z, actual z, out?)   │
 └─────────────────────────────┘   every 0.1 s └───────────────────────────────────────┘
```

1. **The window runs in its own thread.** Tk has its own main loop
   (`root.mainloop()`), and ROS has `spin`. Running Tk in a daemon thread
   lets both loop at once. The two threads share only three plain values:
   `bottom`, `top` (written by Tk) and `state` (written by the node). Each
   is replaced whole in one assignment, so neither side ever reads a
   half-written value, and no lock is needed.
2. **The sliders only set two numbers.** Moving a slider writes
   `win.bottom` or `win.top`. Nothing else happens in the window.
3. **The node moves the target toward them at most 0.3 m/s** (`RATE`).
   Every tick: `hz[k] += clip(want − hz[k], −RATE·dt, +RATE·dt)`. So a
   slider yanked from −0.78 to −1.2 moves the target 3 mm per tick and takes
   1.4 s to get there.
4. **The scenario's keyframes are rewritten.** `sc.heights(bottom, top)` sets
   the z of the muscle-up's hang keyframes (`bottom_knots = [0, 1, 8]`) and
   support keyframes (`top_knots = [4, 5]`). Every other field (x, pitch,
   legs, ...) is unchanged. The next `sc.target(t)` splines through the new
   values, so the motion between keyframes reshapes smoothly.
5. **The IK never knows.** It just gets a target each tick, as in every
   other case. If the new height is out of reach, the IK handles it the
   same way as `extend_low` / `extend_high`: hands stay, torso stops (§26,
   §27).

### 34.2 Why the rate limit

A slider can jump 0.5 m in one mouse movement. Without the rate limit, the
target would jump too: the spline knots move instantly, so `p_d` jumps, the
error jumps, and the IK sees a step input. The error cap would bound the
request, but the body would still lurch. With 0.3 m/s the target always
moves continuously.

Why 0.3: it's the speed of the fastest part of the muscle-up itself (the
spline peaks at 0.30 m/s, pulling up out of the hang). So a drag moves the
target no faster than the robot already moves in the normal motion, which
the IK tracks easily, and the target never jumps. Measured, dragging to −1.2 / +0.6 and back: hands
0.9 mm, 2.53 rad/s, nothing past a limit, the motion carries on.

### 34.3 The readout: red or green

Under the sliders the window shows, every 0.1 s:

```
commanded z −0.950   actual z −0.780
OUT OF REACH: torso stops 17.0 cm above the target          (red)
```

or `in reach` (green). The node decides which, every tick:

```python
out_of_reach = any('elbow' in n for n in out['locked'])      # an elbow is held at the 1.30 lock
cmd = tg['pd'][2] - PBAR[2]                                   # commanded pelvis z, rel. bar
if 'bottom' in self.knobs:                                    # muscle-up window
    (lo, hi) = reach_limits(spacing, offset)                  # −0.80 / +0.21 at the defaults
    out_of_reach = out_of_reach or not (lo <= cmd <= hi)      # command past the reach limits
if 'sideways' in self.knobs:                                  # typewriter window
    out_of_reach = out_of_reach or abs(pc_y - pd_y) > Y_MISS  # torso misses sideways by > 3 cm
```

* **Red** if an elbow is held on its lock row this tick (the arm is
  straight, so the body can't go further), **or** (muscle-up) the commanded
  height is past the reach limits, **or** (typewriter) the torso is more
  than 3 cm off sideways (§34.7). The message says how far above/below
  (and, in the typewriter, left/right) of the target the torso stopped.
* The muscle-up window shows commanded and actual **z**; the typewriter's
  shows **z** and **y**.
* **Green** otherwise, including while the torso catches back up after
  being out of reach.

**Why not just "torso error > some threshold"?** That's what we did first,
and the normal muscle-up flashed red for a moment just before the bottom:
the torso lags up to 17 mm there (damping near the straight-arm hang), but
nothing is out of reach. The readout now asks the physical question, "is an
arm straight or is the request past where the arms go straight", not "is
there a tracking error".

**Where −0.80 and +0.21 come from** (`BOTTOM_REACH`, `TOP_REACH` in
`scenarios.py`). We measured them offline by commanding fixed bottom and top
heights and watching the elbows:

* **Bottom:** commanding −0.78 reaches −0.769 (elbow 0.95); commanding −0.80
  reaches −0.778 (elbow 1.22, nearly locked). Below about −0.81 the elbows
  lock. The pelvis physically stops at −0.780.
* **Top:** the elbows lock for any top above +0.21.

The defaults (`BOTTOM = −0.78`, `TOP = +0.19`) are just inside these, so the
normal muscle-up uses nearly straight arms at both ends but stays in reach.

### 34.4 Start markers and reset

* A **blue triangle** under each slider marks its start value (−0.78 and
  +0.19), labeled "start". It's drawn on a small canvas under the slider
  when the window is laid out (`<Configure>` event), at the pixel
  `Scale.coords(value)` gives for that value. So you can always see how far
  you've dragged from the normal muscle-up.
* **Reset to the start** puts every slider in the window back at its
  start value. The target then returns at 0.3 m/s, like any other drag.
* If Tk can't open (no display), the node logs a warning and runs the normal
  muscle-up without the window.

### 34.5 The bar offset slider: uneven bars

**What it does.** The slider sets `dz`, the right bar's height minus the
left bar's (−0.40 … +0.40, default 0). The right bar moves up `dz/2` and
the left bar down `dz/2`, so the pelvis heights (which are measured from
the bars' midpoint) keep their meaning. At 0 there's one bar; otherwise
RViz draws two short bars at the two heights. `offset:=0.2` starts there.

**How it reaches the IK.** Same path as the heights: the node moves `dz`
toward the slider at most 0.3 m/s, then `sc.offset(dz, dż)` sets the grip
offsets `lz = −dz/2`, `rz = +dz/2` on every keyframe. The two grip targets
are separate rows of the primary, so the IK needs nothing new. While the
bars are moving, their speed `∓dż/2` is the grip's feedforward `ẋ_d` in
`ẋ_r = ẋ_d + λe`, so the hands move with the bars instead of lagging
behind them (without it the lag would be `dż/λ` ≈ 15 mm).

**What the robot does.** The same muscle-up, as far as its arms allow.
The arm on the higher bar needs more reach at the hang, the arm on the
lower bar needs more at the top, so the default near-straight heights go
out of reach as soon as the bars split. The hands stay on and the torso
gives, as in every other case. One loop each, after the slider has
settled (`mode=full`):

| `dz` | hands | torso short (worst) | elbows locked (per 13 s loop) | max speed | velocity reversals |
|---|---|---|---|---|---|
| 0 | 0.2 mm | 17 mm | 0 s | 2.30 | 0 |
| ±0.10 | 0.4 mm | 50 mm | 4.7 s | 2.56 | 3 |
| ±0.20 | 0.4 mm | 97 mm | 6.5 s | 2.57 | 0 |
| ±0.30 | 0.4 mm | 145 mm | 7.6 s | 2.62 | 1 |
| ±0.40 | 0.5 mm | 196 mm | 8.5 s | 2.63 | 2 |
| 0.60 (not allowed) | 0.5 mm | 308 mm | 8.9 s | 2.68 | 21 |

Every loop repeats exactly. Sweeping the slider from +0.40 to −0.40 in the
middle of the motion: hands 0.5 mm, 3.3 rad/s at the worst moment.

**Why the slider stops at ±0.40.** At 0.60 the joints start to oscillate
(21 velocity reversals), and the robot is out of reach for 9 s of 13.

**Why the torso stays in `mode=full`.** For a pull-up on uneven bars
(`case:=uneven`, §29) freeing the sideways shift and roll (`upright`)
helps. For the *whole muscle-up* it doesn't: with roll free, the body
rolls about 100° sideways during the transition and support, even at
`dz = 0.10`. Prescribing the full orientation keeps the body level; the
pelvis still shifts toward the high bar by itself (up to 7 cm at 0.40).

**The readout with uneven bars.** Red still means an elbow is locked, or
the commanded height is past the reach limits. With an offset both limits
move in by `|dz|/2`, because one bar is that much farther from the pelvis:
bottom `−0.80 + |dz|/2`, top `+0.21 − |dz|/2`. (They also move with the
hand spacing, §34.6; `reach_limits()` in `scenarios.py` does both.)

### 34.6 The hand spacing slider

**What it does.** The slider sets `w`, the distance between the two grip
points along the bar (0.25 … 0.85 m, default 0.44 = 2 × `WIDTH`). Each hand
sits `w/2` from the center. `spacing:=0.7` starts there.

**How it reaches the IK.** Exactly like the bar offset: the node moves `w`
toward the slider at most 0.3 m/s, and `sc.spacing(w, ẇ)` sets the grip
fields `ly = ry = w/2 − WIDTH` on every keyframe. The hands' speed along
the bar, `±ẇ/2`, is the grip feedforward `ẋ_d`. Nothing in the IK changes.

**What the robot does.** A wider grip tilts the arms outward, so they reach
less far vertically: the pelvis can't hang as low or press as high. One
loop at the default heights, after the slider has settled, plus where the
pelvis stops when asked to go much lower / higher:

| `w` | hands | torso short (worst) | velocity reversals | pelvis stops at (bottom / top) |
|---|---|---|---|---|
| 0.20 (not allowed) | 1.9 mm | 30 mm | 17 | −0.79 / +0.20 |
| 0.25 | 0.3 mm | 17 mm | 4 | −0.79 / +0.20 |
| 0.35 | 0.1 mm | 15 mm | 0 | −0.79 / +0.20 |
| **0.44** | **0.2 mm** | **17 mm** | **0** | **−0.78 / +0.19** |
| 0.60 | 0.3 mm | 39 mm | 0 | −0.75 / +0.16 |
| 0.70 | 0.4 mm | 73 mm | 0 | −0.71 / +0.13 |
| 0.85 | 1.5 mm | 189 mm | 0 | −0.61 / +0.03 |
| 0.95 (not allowed) | 21 mm | 349 mm | 15 | — |
| 1.00 (not allowed) | 45 mm | 614 mm | thousands | — |

Narrower than the default barely helps (the shoulders are about that far
apart already); wider costs reach fast. Every allowed width repeats exactly
loop to loop. Dragging 0.44 → 0.85 → 0.25 → back, and together with the bar
offset: hands ≤ 1.5 mm.

**Why 0.25 to 0.85.** Below 0.25 the hands nearly touch and the joints
start to wobble. Past about 0.90 the arms can't reach both grip spots at
all, whatever the pelvis does. That makes the **grip** infeasible, and the
grip is the primary, the one task we never let give way. With nothing lower
to absorb the error, the IK fails: the hands come off by centimeters and the
joints thrash. Everything else in this project is a *torso* target out of
reach, which the primary/secondary structure handles; this is the one limit
it can't.

**The readout.** The reach limits follow the measured stop heights in the
table: `reach_limits(w, dz)` interpolates them (`STOPW`, `STOPLO`, `STOPHI`
in `scenarios.py`), keeps the same 2 cm margin as at the default, then
applies the bar offset's `|dz|/2`. So a wide grip turns the readout red at
heights that are fine with the default grip, and red still means an elbow
is locked or the command is past where the arms lock.

### 34.7 The typewriter's amplitude slider

**What it does.** `case:=typewriter` opens a window with one slider, the
side-to-side **amplitude** `A`: how far each swing goes along the bar
(world y, §3). Range 0 to 0.40 m (`SIDEWAYS_MAX`), start 0, which is a
plain pull-up. `sideways:=0.15` starts there. Watch it in the front view
(`view:=muscleup.rviz`); the side view looks along y.

**How it reaches the keyframes.** The case has a fixed pattern, one number
per keyframe, `yunit = [0, 0, 0, 0, +1, −1, +1, −1, 0, 0, 0]`: 0 in the
hang and pull, ±1 at the four swing keyframes. `sc.shift(A, Ȧ)` sets the
pelvis `y` on every keyframe to `A · yunit`. The spline is linear in the
keyframe values, so `y(t) = A · u(t)`, where `u(t)` is the same spline
through `yunit`.

**The feedforward.** Like the other sliders, the node moves `A` toward the
slider at most 0.3 m/s. While `A` changes, `ẏ = Ȧ u(t) + A u̇(t)`. The
spline already gives `A u̇(t)` (it's `fd['y']`), so `target()` adds
`Ȧ u(t)` to the torso's `v_d`. Nothing in the IK changes.

**What the robot does:** §28 (table). In short: up to 0.15 it swings with
the torso within 21 mm; from about 0.20 the near wrist roll hits its limit
at each side and the torso falls short there (24 cm at 0.40); the hands
stay on and the elbows stay bent.

**The readout's sideways rule.** The typewriter's elbows never lock, so the
elbow rule alone would stay green while the torso is 24 cm off. So the
readout also turns red when the torso misses sideways by more than 3 cm
(`Y_MISS` in `node.py`). In reach the torso trails at most 21 mm (at
0.15, while swinging), so 3 cm leaves a margin; from 0.20, where the wrist
locks, the miss is over it (38 mm and growing).

