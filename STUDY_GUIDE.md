# G1 Muscle-up: Study Guide

How every piece works and fits together, so either of us can walk through any
part of it on the spot.

* **Part I (sections 1–21)** is update 2: frames, the floating base, the
  grip, the pseudo-inverse, task priority, the trajectory. The final version
  is built on all of it. (Update 2's code is now in `archive/`; its numbers
  came from `archive/report/check2.py`.)
* **Part II (sections 22–33)** is the final version in `muscleup_final/`: what
  was wrong with update 2's muscle-up, what changed, every test case, and
  prepared answers to the instructor's questions. Its numbers come from
  `python3 -m muscleup_final.run ...` (bottom of `commands.md`).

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
10. [The pseudo-inverse: weighted and damped](#10-the-pseudo-inverse-weighted-and-damped)
11. [Task priority: grip, then pelvis, then posture](#11-task-priority-grip-then-pelvis-then-posture)
12. [One IK step, line by line](#12-one-ik-step-line-by-line)
13. [The secondary task: posture and joint limits](#13-the-secondary-task-posture-and-joint-limits)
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
28. [Side to side, front to back, twist](#28-side-to-side-front-to-back-twist)
29. [Two grips, one torso: uneven bars and asymmetric grips](#29-two-grips-one-torso-uneven-bars-and-asymmetric-grips)
30. [How much of the torso must you prescribe?](#30-how-much-of-the-torso-must-you-prescribe)
31. [The seventh DOF: the chicken dance](#31-the-seventh-dof-the-chicken-dance)
32. [The instructor's questions: prepared answers](#32-the-instructors-questions-prepared-answers)
33. [Final-version quiz and symbols](#33-final-version-quiz-and-symbols)

---

## 1. The 60-second pitch

The Unitree G1 humanoid (29 actuated joints, Dex3 three-finger hands) does a
bar muscle-up in RViz:

1. Hang from the bar.
2. Pull up.
3. Transition: the chest goes over the bar and the wrists turn over.
4. Press to straight-arm support.
5. Hold, then lower back down.

It repeats every 12 s.

The pelvis isn't attached to anything, so we model it as a **floating base**:
6 extra virtual DOFs, which brings the total to **35** (6 + 29 joints). The
IK solves for **23** of them (pelvis, waist, arms). The 12 legs touch no task,
so they just follow their posture directly. We broadcast `world → pelvis`
ourselves.

The IK has **three priority levels**:

1. **Grip (10 rows).** Each hand keeps a point on the bar (3) and keeps its
   grip axis along the bar (2). It can still roll about the bar.
2. **Pelvis (6 rows).** The pelvis follows a spline trajectory.
3. **Posture.** Waist and wrists go to a nominal pose, and a push keeps
   joints away from their limits. This uses the 7 leftover DOFs. (The legs
   go to their nominal pose too, outside the solve.)

Every pseudo-inverse is weighted (so the waist is expensive) and damped (so
the IK is stable near singularities).

We tested asking for a pelvis pose that's out of reach. With the grip first,
the hands stay on the bar and the body stops at full stretch. With equal
weights (our update 1), the hands slide off the bar. With no damping, the
arms whip through their joint limits at about 1000 rad/s.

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
        │                       parse_HTML: walk the URDF from the tip back to the pelvis,
        │                       build a list of steps (fixed / revolute), check the 10 joint names
        │                                     │
        │                                     ▼
        │      ┌──────────── every 10 ms: MuscleUpNode.update() ────────────┐
        │      │ 1. trajectory(t) → pd, vd, Rd, wd, qnom   (muscleup.py)    │
        │      │ 2. G1.step(...)                            (g1.py)         │
        │      │      tasks():  hand('left'), hand('right') → fkin()        │
        │      │                → J1 (10×23), e1;  J2 (6×23), e2           │
        │      │      priority solve → x (23); legs → posture; qdot (35)    │
        │      │      integrate: pelvis p, R and joints q                   │
        │      │ 3. publish TF world→pelvis (p, R)                          │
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

**Who owns what:**

| Piece | Owner |
|---|---|
| `world → pelvis` transform | our node: it's the integrated floating base, `self.g1.p`, `self.g1.R` |
| Every transform below the pelvis | `robot_state_publisher`, computed from the URDF and our `/joint_states` |
| The 14 finger joints | published at fixed angles (`FINGERS`); without them, those links would have no TF and wouldn't draw |

---

## 3. Frames and coordinates

| Frame | Where | Axes |
|---|---|---|
| `world` | floor origin, below the bar | x forward (the way the robot faces), y to the robot's left, z up |
| Bar | `PBAR = (0, 0, 1.6)` | runs along world **y** (`ny()`), radius 1.6 cm |
| Hand spots | `PHAND = PBAR ± 0.22 ŷ` | left at +0.22, right at −0.22 (grip 0.44 m wide) |
| `pelvis` | floating; `self.g1.p`, `self.g1.R` | the base of both kinematic chains |
| `*_hand_palm_link` | the tip of each chain | its local z axis runs across the palm (left: −z, right: +z points along +ŷ) |
| Grip point | palm frame + `GRIP = (0.062, ∓0.038, 0)` | where the bar's center line sits in the hand |

Waypoints are given **relative to the bar**. For example, `HANG` z = −0.73
means the pelvis is 0.73 m below the bar, at world z = 0.87.

---

## 4. Degrees of freedom

### 4.1 The full count

| Group | DOFs | Joints | Appears in |
|---|---|---|---|
| Floating pelvis | 6 | v_x, v_y, v_z, ω_x, ω_y, ω_z | the hand Jacobians + the pelvis task |
| Left leg | 6 | hip pitch, hip roll, hip yaw, knee, ankle pitch, ankle roll | **no task Jacobian** |
| Right leg | 6 | same | **no task Jacobian** |
| Waist | 3 | yaw, roll, pitch | both hand Jacobians (shared) |
| Left arm | 7 | shoulder pitch, roll, yaw, elbow, wrist roll, pitch, yaw | left hand |
| Right arm | 7 | same | right hand |
| **Total** | **35** | | |
| **Solved by the IK** | **23** | pelvis (6) + waist (3) + arms (14) | |
| Fingers | 14 | per hand: index 0/1, middle 0/1, thumb 0/1/2 | not in the IK: fixed angles |

The URDF has 29 + 14 = 43 movable joints. The IK solves for 23; the 12 legs
are set directly from their posture term (4.3).

Two orderings in code:

- **The IK vector** `x = [v (3), ω (3), waist (3), left arm (7), right arm (7)]`
  (23). `UPPER` in `g1.py` lists the 17 joints, and `U[name]` gives a joint's
  column (already offset by 6).
- **The full state** `qdot = [v (3), ω (3), legs (12), waist (3), left arm (7), right arm (7)]`
  (35), which `step()` returns and the node publishes. The joint order is
  `JOINTS`, and `J[name]` gives a joint's index in `q`.

### 4.2 What we specify, and what's left over

| | Count |
|---|---|
| Grip rows (5 per hand × 2) | 10 |
| Pelvis rows | 6 |
| **Specified (primary)** | **16** |
| Left over for posture | 23 − 16 = **7** |

Measured, with the pseudo-inverses as built: the null-space projector `N1` of the grip has
trace 13.0 (23 − 10), and the projector `N12` of all 16 rows has trace 7.3
(about 7; damping makes it slightly more than 7).

### 4.3 Which DOFs actually matter? (the "that's a lot to solve for" question)

**Short answer:** the 12 leg DOFs aren't needed in the IK, so the code no
longer solves for them. The other 23 are needed.

**Legs (12): not needed, so they're out of the solve.** We verified this
numerically before removing them:

- The 12 leg columns of the old 16×35 task Jacobian were exactly zero. A hip or
  knee can't move a hand or the pelvis frame.
- So the weighted, damped pseudo-inverse has zero rows for the legs, and the
  null-space projector is exactly the identity on the leg block (error 0.0).
- So the IK's leg velocity is exactly `lams·(qnom − q)`, the posture term,
  to machine precision.
- That means the legs are **decoupled**. Including them cost matrix size but
  changed nothing.
- So `step()` now solves a 23-DOF problem and sets
  `qdot_legs = lams (qnom − q) + push` directly. Old and new agree to within
  1e-12 rad over 300 steps, and every `check2.py` result is unchanged.

**Pelvis (6): needed.** It's the floating base. The hands are fixed to the
bar, so the whole body moves *because* the pelvis moves. It's also what lets
the priority scheme work: when the pelvis target is unreachable, the pelvis
DOFs are allowed to differ from the target. If we hard-set the pelvis pose,
the grip would have to fail instead.

**Waist (3): earns its keep.** We tested locking it by zeroing its columns in
the grip Jacobian:

| | Waist free | Waist locked |
|---|---|---|
| Muscle-up | no limits violated | both shoulder rolls past their limits (0.012 rad) |
| Too far sideways (0.40 m) | pelvis 69 mm short, 3.0 rad/s, 1 limit (0.009 rad) | pelvis 158 mm short, 4.5 rad/s, elbow + shoulder limits (0.158 rad) |

**Arms (7 each): needed.** Each hand has 5 constraints, so each arm has
7 − 5 = 2 spare DOFs. One is the **elbow swivel** (the elbow circling the
shoulder–wrist line). The other is **roll about the bar**. The posture and
joint-limit tasks use that spare room.

**Redundancy, counted only over the DOFs that matter:** 23 − 16 = 7. That's
3 (waist) + 2 (left arm) + 2 (right arm), once the pelvis task has pinned the
6 pelvis DOFs.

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

So `Jv_grip = Jv − crossmat(r) @ Jw`. This is in `G1.hand()`, `g1.py`. The
angular Jacobian doesn't change, because the whole hand rotates together.

### 6.1 The fingers: fixed, never solved for

**What we do:** the 14 Dex3 finger joints are **not DOFs in the IK**. They're
constants (`FINGERS` in `g1.py`) published in every `/joint_states`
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

This is `G1.hand()` in `g1.py`. It has 23 columns (6 pelvis + 17 upper-body
joints; the legs aren't in the solve, see 4.3). Each hand Jacobian has 16
non-zero columns: 6 pelvis + 3 waist + its own 7 arm joints.

**This is also why the grip Jacobian `J1` is never singular.** The pelvis
columns alone can translate and rotate both hands in any direction. At the
hang, the singular values of `J1` (10×23) run from 3.11 down to 0.177: full
rank, far from 0.

---

## 8. The tasks: what we specify and how

`G1.tasks()` (`g1.py`) returns two separate tasks:

| | Rows | Jacobian | Error | Desired |
|---|---|---|---|---|
| **Task 1: grip** | 10 | `J1` = stack of `[Jh_L[0:3]; PERP@Jh_L[3:6]; Jh_R[0:3]; PERP@Jh_R[3:6]]` | `e1` = `[ep(PHAND_L, p_L); PERP@(a_L × ŷ); …right…]` | the hands fixed on the bar, so the desired velocity is 0 |
| **Task 2: pelvis** | 6 | `J2 = [I₆ 0]` (`np.eye(6, 23)`) | `e2 = [ep(pd, p_pelvis); eR(Rd, R_pelvis)]` | the spline `pd(t)`, `Rd(t) = Roty(pitch(t))` |

**Error functions, from the course `TransformHelpers`:**

- `ep(pd, p) = pd − p`, the position error.
- `eR(Rd, R) = ½ Σᵢ (R[:,i] × Rd[:,i])`, the orientation error as a rotation
  vector. For a small error it's the axis times the angle that turns R onto Rd.

**Why the pelvis Jacobian is just `[I 0]`:** the pelvis's own velocity *is*
the first 6 entries of q̇. Nothing else moves the pelvis frame.

**Why feedback makes the error decay.** Each task solves `J q̇ = ẋ_d + λ e`.
The error is `e = x_d − x`, so

```
ė = ẋ_d − ẋ = ẋ_d − J q̇ = −λ e      →      e(t) = e(0) · exp(−λ t)
```

With λ = 20 /s the time constant is 50 ms. It wipes out the drift from
integrating with a finite 10 ms step.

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
GRIPAXIS = {'left': -nz(), 'right': nz()}   # palm-frame axis that lies along the bar
PERP     = np.vstack((nx(), nz()))          # 2x3 = [[1,0,0],
                                            #        [0,0,1]]   keeps x and z rows

for s in SIDES:
    (p, R, Jh) = self.hand(s)                       # grip point, hand R, 6x23 Jacobian
    rows += [Jh[0:3],                               # constraints 1-3: linear rows
             PERP @ Jh[3:6]]                        # constraints 4-5: omega_x, omega_z rows
    errs += [ep(PHAND[s], p),                       # 3 position errors
             PERP @ cross(R @ GRIPAXIS[s], ny())]   # 2 alignment errors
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

1. **The pelvis task.** As the body moves over the bar, the forearm
   swings from below the bar to above it. The arm joints that do that
   rotate the hand about ŷ. The grip rows only block the other two
   rotations, so the hand rolls along with the forearm.
2. **The pseudo-inverse picks the smallest weighted joint motion** that does
   the grip and the pelvis. It never adds roll for its own sake.
3. **Posture (level 3)** pulls the wrists toward 0, in whatever null space
   is left. So when the roll is free to go either way, the wrists stay
   near neutral.
4. **The joint-limit push** keeps the wrists off their limits.

So the roll is never commanded. It's whatever the arms need for the body to
get over the bar, about 187° in one rep.

### 9.7 How this maps to "6 DOF of a hand"

| Hand DOF | Coded as | Rows in J1 |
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
  The hand drifts by at most 1.7 mm in the muscle-up, and feedback pulls it
  back.

---

## 10. The pseudo-inverse: weighted and damped

```python
def pinv(Jt, W, gamma):           # g1.py
    JW = Jt * W                   # scale column j by W[j]
    return (W[:, None] * JW.T) @ np.linalg.inv(JW @ JW.T + gamma**2 * np.eye(len(Jt)))
```

```
J# = W (JW)ᵀ [ (JW)(JW)ᵀ + γ² I ]⁻¹          (W = diag of the weights)
```

**What it minimizes.** `q̇ = J# ẋ` solves

```
minimize   ‖ J q̇ − ẋ ‖²  +  γ² ‖ W⁻¹ q̇ ‖²
```

To see this, substitute `u = W⁻¹ q̇`. The problem becomes the plain damped
least-squares problem `‖(JW) u − ẋ‖² + γ²‖u‖²`, whose solution is
`u = (JW)ᵀ[(JW)(JW)ᵀ + γ²I]⁻¹ ẋ`. Then `q̇ = W u`.

**Weights.** `W[waist] = 0.15` and every other weight is 1. The cost per unit
speed is `(q̇ᵢ/Wᵢ)²`, so the waist costs `1/0.15² ≈ 44×` as much as an arm
joint. The solver bends the arms, not the waist. **W weights the columns,
which are DOFs. It doesn't weight the tasks.**

**Damping, using the SVD `J = U Σ Vᵀ` (ignore W for clarity).** Each gain 1/σ becomes

```
σ / (σ² + γ²)    ≈ 1/σ  when σ ≫ γ     (healthy directions: almost exact)
                 = 1/(2γ) at σ = γ     (the largest gain possible)
                 ≈ σ/γ² → 0  as σ → 0  (singular directions: the solver gives up there)
```

| | γ | Max gain 1/(2γ) |
|---|---|---|
| Grip | 0.02 | 25 |
| Pelvis | 0.05 | 10 |

**The trade-off.** Damping always costs a little accuracy, because the
solution isn't exact. It buys bounded joint speeds near singularities.
Small γ tracks well but is fragile; large γ is robust but sloppy.

---

## 11. Task priority: grip, then pelvis, then posture

### 11.1 Derivation

Every solution of the grip task can be written as

```
q̇ = J1# ẋ1 + N1 z,        N1 = I − J1# J1      (N1 projects onto motions that don't move the grip)
```

for any z. Choose z to do the pelvis task as well as possible:

```
J2 q̇ = ẋ2   →   J2 N1 z = ẋ2 − J2 J1# ẋ1   →   z = (J2 N1)# (ẋ2 − J2 J1# ẋ1)
```

So

```
q̇ = J1# ẋ1 + N1 (J2 N1)# (ẋ2 − J2 J1# ẋ1)  +  (I − J12# J12) q̇_sec
```

Reading the pelvis term from right to left:

1. `ẋ2 − J2 J1# ẋ1` is how much pelvis motion is still needed after the grip
   step already moved the pelvis.
2. `(J2 N1)#` finds the smallest motion that achieves it, using only
   grip-safe directions. `J2 N1` is "what the pelvis does if you move only
   along grip-safe directions".
3. The leading `N1` makes sure that motion stays grip-safe. In exact
   arithmetic `(J2 N1)#` already lies in the null space. With the waist
   weights and damping it leaks slightly, so we project again. Without the
   leading `N1`, the hands drift 6–10 mm when the pelvis is out of reach; with
   it, 0.3 mm.

### 11.2 Equal weights vs priority: the key idea

**Update 1 (equal weights):** one solve, `q̇ = J12# [ẋ1; ẋ2]`. Least squares
minimizes the *sum* of all 16 squared residuals.

**When all 16 rows can be met** (the normal muscle-up), both methods give the
same q̇: every residual is 0, so there's nothing to trade. They differ only
when tasks **conflict**.

**When they conflict:**

- Least squares trades the residuals off against each other, so the pelvis
  falls short *and* the hands come off the bar.
- Priority gives every bit of the shortfall to the pelvis.

**Why the grip goes first:** a hand off the bar is physically impossible; the
robot would fall. A pelvis a few cm off its spline is just a slightly
different muscle-up.

### 11.3 Level 3

The posture term goes through `I − J12# J12`, the null space of all 16 rows.
It can only use the ~19 leftover DOFs, so in exact arithmetic it never
disturbs the grip or the pelvis. With damping it leaks a little into the
grip; see 11.4, step 5.

### 11.4 How exactly priority 1 keeps the hands on the bar

There is no single "don't slip" line. Six pieces of `G1.step` work together.
Write the IK result as three terms and ask what each one does to the hands,
i.e. compute `J1 · term` (grip velocity, which should be 0 because the bar
doesn't move):

```
x = J1# xr1                                     grip term
  + N1 (J2 N1)# (xr2 − J2 J1# xr1)              pelvis term
  + N12 xsec                                    posture term
```

**1. A fixed target, with feedback.** The grip target `PHAND` (each grip
point on the bar axis, 0.22 m either side of center) never moves, so the
grip task has no feedforward, only feedback: `xr1 = lam e1`, `lam = 20`.
Whatever pushes a hand off the bar shows up in `e1` on the next 10 ms tick
and is pulled back. Drift can't build up. It settles where `lam e1`
cancels whatever is pushing.

**2. The grip is solved first, with all 23 DOFs.** `J1# xr1` is the
smallest motion that does the grip, and nothing competes with it. With
small damping (`gamma = 0.02`), `J1 J1# ≈ I`, so this term delivers ≈ all
of `xr1`.

**3. The pelvis can only use grip-safe motions.** `N1 = I − J1# J1` maps
any motion onto the part that doesn't move the hands (`J1 N1 ≈ 0`). The
pelvis term starts with `N1`, so whatever the pelvis asks for, the hands
barely move. When the pelvis target is out of reach, `(J2 N1)#` simply
can't find a grip-safe way to get there, so the pelvis stops short (the
damping `gamma2 = 0.05` keeps it from trying wildly).

**4. Why `N1` appears twice (`N1 (J2 N1)#`, not just `(J2 N1)#`).** For a
plain pseudo-inverse, the output of `(J2 N1)#` already lies in the grip's
null space. Ours is weighted and damped: `A# = W (AW)ᵀ[…]⁻¹`. Its output
is in the range of `W² N1ᵀ J2ᵀ`, and because `N1` isn't symmetric when
`W ≠ I`, that range is not inside the null space of `J1`. The extra `N1`
projects it back. Measured grip leak from the pelvis term (`|J1 · term|`):

| Moment | With the leading `N1` | Without |
|---|---|---|
| Muscle-up, t = 4.5 s (dip) | 0.1 mm/s | 4.5 mm/s |
| Too low (−1.0), holding | 0.6 mm/s | 235 mm/s |
| Too high (+0.40), holding | 0.5 mm/s | 214 mm/s |

Over a whole run, removing it gives 6–10 mm of hand error instead of
0.3 mm (Section 17.4).

**5. Posture goes through `N12`, the null space of all 16 rows.** So the
posture task can't push the hands either. **But it leaks more than the
pelvis term does**, because `N12` is built from a damped pseudo-inverse
and has no extra `N1` in front:

| Moment | Grip leak from the posture term | Resulting `|e1|` (≈ leak / lam) |
|---|---|---|
| Muscle-up, t = 4.5 s | 44 mm/s | 2.3 mm |
| Too low (−1.0), holding | 7 mm/s | 0.35 mm |
| Too high (+0.40), holding | 121 mm/s | 6.1 mm |

That is, **the few-mm hand errors in the results tables come almost
entirely from the posture term**, and the grip feedback `lam e1` holds them
there. Tested, not applied: putting `N1` in front of the posture term too
(`N1 N12 xsec`) drops the worst hand error to 0.1–0.2 mm in every test
(muscle-up 1.7 → 0.1 mm, side ±0.40 6.2 → 0.2 mm, high +0.40 4.4 → 0.2 mm)
with the same joint speeds. One cost: in `high 0.40` the joint-limit push
then can't use grip directions, and the elbows end 0.009 rad past their
limit instead of 0.

**6. Bounded requests from the pelvis.** The pelvis error cap (0.10 m)
limits `xr2` to at most `lam · 0.10 = 2 m/s` of feedback, and `gamma2`
limits how hard `(J2 N1)#` can push near the straight-arm singularity.
Since the leak in step 4 is proportional to the size of the pelvis
motion, keeping that motion bounded keeps the leak small too.

**What is *not* there:** there's no force, friction, or contact model.
"Keeping the hands on the bar" means the IK keeps the grip-point error
small. It doesn't show that a real grip would hold.

**One-sentence version:** the grip is solved first with feedback toward a
fixed point on the bar. Everything else (pelvis, posture) is projected
into the grip's null space, so it can only use motions that leave the
hands where they are. Any small leak from the damping is pulled back by the
grip feedback on the next tick.

### 11.5 What if the priorities were swapped (pelvis first, grip second)?

Measured (one cycle, real G1 model, same start pose):

| Motion | Grip first: hand off bar / pelvis off target | Pelvis first: hand off bar / pelvis off target |
|---|---|---|
| Muscle-up | 1.7 mm / 5.8 mm | 3.0 mm / 1.9 mm |
| Too low (−1.0) | 0.3 mm / 220 mm | **214 mm** / 0.6 mm |
| Too high (+0.40) | 4.4 mm / 181 mm | **137 mm** / 29 mm |
| Side (+0.40) | 6.2 mm / 69 mm | **70 mm** / 6.6 mm |

**When everything is reachable** (the muscle-up), the order barely matters.
Both tasks can be met, so there's nothing to trade.

**When the pelvis target is out of reach,** whichever task is first wins.
With the pelvis first, the body goes exactly where the spline says and the
hands leave the bar by 7–21 cm. That's physically impossible: the robot
would be falling. That's why the grip has to be first.

### 11.6 Could we skip the IK and set joint angles by hand?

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

`G1.step(pd, vd, Rd, wd, qnom)` in `g1.py` (simplified):

```python
lam = lam or self.lam                                  # 20, or 1/dt during Newton–Raphson
(J1, e1, J2, e2) = self.tasks(pd, Rd)                  # fkin both arms, build 10 + 6 rows
xr1 = lam * e1                                         # grip: bar still, so feedback only
xr2 = np.concatenate((vd, wd)) + lam * self.cap(e2)    # pelvis: feedforward + capped feedback
Jall = np.vstack((J1, J2))                             # 16x23

if self.priority:
    J1inv = pinv(J1, self.W, self.gamma)               # 23x10, gamma = 0.02
    N1    = np.eye(NX) - J1inv @ J1                    # 23x23 grip null-space projector
    x     = J1inv @ xr1                                # level 1
    x    += N1 @ pinv(J2 @ N1, self.W, self.gamma2) @ (xr2 - J2 @ x)      # level 2, gamma2 = 0.05
else:
    x = pinv(Jall, self.W, self.gamma) @ np.concatenate((xr1, xr2))      # update 1

push = np.maximum(QLO + 0.15 - self.q, 0) - np.maximum(self.q - QHI + 0.15, 0)
(dq, push) = (qnom - q, lamlim * push)                                     # all 29 joints
xsec = [0]*6 ++ ( lams * wpost * dq[IUP] + push[IUP] )                     # 23
x   += (I - pinv(Jall) @ Jall) @ xsec                  # level 3

qdot = [x[0:6], 29 joints]                             # 35: upper body from x,
qdot[legs] = lams * dq[legs] + push[legs]              # legs straight from posture

p += dt * v                                            # pelvis position
R  = Rotn(w/|w|, |w| dt) @ R                           # exact rotation about w, stays orthonormal
q += dt * qdot[6:]                                     # the 29 joints
```

**Sizes:**

| Quantity | Size |
|---|---|
| `J1` | 10×23 |
| `J2` | 6×23 |
| `J1inv` | 23×10 |
| `N1` | 23×23, trace about 13 |
| `J2 @ N1` | 6×23 |
| `x` (solved) | 23 |
| `qdot` (returned, published) | 35 |

**`cap(e2)`** (`G1.cap`) limits the pelvis position error used for
*feedback* to `emax` = 0.10 m. An impossible target then asks for at most
`λ · 0.10` = 2 m/s of pelvis speed. Without the cap the request grows with
the distance to the target. Below 10 cm, which covers the whole normal
muscle-up, it changes nothing. The reported error stays the true one.

**Why the pelvis rotation update has that form.** ω is constant over the
10 ms step, so rotating by angle `|ω|·dt` about the axis `ω/|ω|` is the exact
integral. Adding `dt·[ω]×R` instead would slowly un-orthonormalize R.

---

## 13. The secondary task: posture and joint limits

**Posture.** `lams · wpost · (qnom − q)` with `lams = 5`. `wpost` is 1 for
the legs, waist, and wrists, and 0 for the shoulders and elbows, which are left
entirely to the tasks. `qnom = posture(hip, knee)` from the trajectory:

- both hips pitch to `hip` and both knees to `knee`;
- ankle pitch = −0.3 · knee;
- everything else to 0.

The legs pike during the dip (hip −0.70, knee 0.40) and straighten in support.

**Joint-limit push.** Any joint within 0.15 rad of a limit gets
`lamlim · (distance into that 0.15 band)`, with `lamlim = 50`, pushing it
back toward the middle.

**Its limits.** Both terms live at level 3, in the null space of the 16 task
rows. If a primary task needs a joint to go past its limit, the push can't
stop it. We saw this for the far shoulder roll when the pelvis slides more
than about 0.25 m sideways: it goes 0.007–0.025 rad over. Turning the push
off makes that 4.5 rad, so it's doing real work. It just can't override
level 1 or 2.

**The tightest spot in the muscle-up:** the elbows fold to −1.038 rad in the
dip, against a −1.047 limit. The push keeps them inside.

---

## 14. The starting pose: Newton–Raphson

In the `G1.__init__` constructor:

1. Put the pelvis exactly at `HANG`.
2. Set the legs to `qnom`, and the arms straight up: shoulder pitch −2.8,
   shoulder roll ±0.2, elbow 1.2.
3. Run `step(...)` 200 times with **λ = 1/dt** and zero velocity.

With λ = 1/dt, each step moves `dt · q̇ = dt · J#(e/dt) = J# e`. That's
exactly the Newton–Raphson update `Δq = J# e`. Run 200 times, it converges
the hands onto the bar. The pelvis error stays 0, because the pelvis starts
on target.

**Why the guess matters.** IK is local. Newton–Raphson converges to the
solution nearest the guess, and that "branch" (for example which way the
elbows bend) is carried through the whole motion. Update 1 showed that a
1 cm change in the hang height could switch branches.

---

## 15. The trajectory

`muscleup.py`, `knots()` and `trajectory()`. Only the pelvis gets a trajectory. A point is
`(x, y, z, pitch, hip, knee)`:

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
| `qnom` | `posture(hip, knee)` |

`t % T_last` loops it. Each motion ends where it starts, so cycle 2 repeats
cycle 1 exactly: we measured a 0.0000 rad joint difference.

### 15.1 Yes: one spline per pair of body positions, step by step

**What gets splined:** only the 6 numbers of the pelvis waypoint,
`(x, y, z, pitch, hip, knee)`. All 6 are splined together: each segment is
one cubic per number, with the same start and end times. **The joint angles
are never splined.** At every tick the IK takes the splined pelvis pose and
finds the joint angles that hold the hands on the bar while putting the
pelvis there. The hip/knee numbers only set the posture target `qnom` for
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

**How `trajectory(t)` evaluates one tick** (`muscleup.py`, `trajectory`):

1. `t = t % 12`: wrap time into the cycle.
2. `k = next(k … if t <= T[k+1])`: find which segment `t` is in, e.g.
   t = 2.0 → segment k = 1 (HANG at 1 s → PULL at 3 s).
3. Get that segment's end velocities with `vel(k)` and `vel(k+1)`.
4. `spline(t − T[k], T[k+1] − T[k], P[k], P[k+1], v0, vf)` returns the
   position and velocity of all 6 numbers at that moment.
5. Turn them into `pd, vd, Rd, wd, qnom` (table above).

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

`MuscleUpNode` (`muscleup.py`).

**Startup:**

1. Read the parameters `motion` (`muscleup`, `low`, or `side`), `target`, and
   `priority`.
2. Build the two chains. This reads `/robot_description` from
   `robot_state_publisher`.
3. Build `G1`. This runs Newton–Raphson onto the bar.
4. Create the publishers and the TF broadcaster.
5. Wait until something subscribes to `/joint_states`
   (`robot_state_publisher`).
6. Start a 100 Hz timer. `t` starts at −dt, so the first tick is t = 0.

**Each tick (`update`):**

1. `t += dt`
2. `(pd, vd, Rd, wd, qnom) = trajectory(t, motion, target)`
3. `(qdot, e) = g1.step(...)`
4. Publish:

| Output | Content |
|---|---|
| TF `world → pelvis` | `Transform_from_Rp(g1.R, g1.p)`: the floating base |
| `/joint_states` | 29 joints `g1.q` plus 14 finger constants, with velocities |
| `/pose`, `/twist` | the **desired** pelvis pose and velocity, for comparison and plotting |
| `/visualization_marker_array` | the bar, as a cylinder rotated by Rotx(π/2) so it lies along y |

**Offline (`report/check2.py`).** It builds the same chains straight from the
URDF file by calling `parse_HTML` (no ROS), runs two cycles, and prints the
worst values. Those are the hand error, pelvis error, joint speed, elbow
angle, arm σ_min, any limit violations, and cycle-to-cycle drift.

---

## 17. Singularities: what happens when the pelvis is out of reach

### 17.1 The singularity, physically

An arm is singular when it's **straight**. For the G1 the elbow joint is
0 rad when bent 90° and about 1.5 rad when straight; it can go further, to
2.09, but that's bending backwards. At straight, no joint motion moves the
hand further from the shoulder. The 3×4 shoulder + elbow position Jacobian
loses rank, and its σ_min goes to 0.

### 17.2 The singularity, in our equations

The hands are locked to the bar (level 1). The question is whether a
grip-safe motion can still move the pelvis, so we look at the singular values
of `J2 N1` (6×23; dropping the legs' zero columns doesn't change these):

| Pose | σ of `J2 N1` (largest → smallest) |
|---|---|
| Hang | 1.00, 0.94, 0.89, 0.57, 0.11, 0.052 |
| Dip | 1.00, 0.93, 0.88, 0.26, 0.20, 0.154 |
| Support | 1.00, 0.94, 0.87, 0.38, 0.16, 0.095 |
| **Arms straight** (target z = −1.0) | 1.00, 0.95, 0.88, 0.59, 0.048, **0.006** |

With straight arms the smallest singular direction is **(0.035, 0, 0.999, …)**,
almost pure pelvis **z**. The pelvis can't go any lower without the hands
leaving the bar.

Damped gain in that direction: `0.006/(0.006² + 0.05²) ≈ 2.4`. The undamped
gain would be `1/0.006 ≈ 167`.

Note also that at the hang the smallest σ (0.052) is right at γ₂ = 0.05.
That's why γ₂ costs a few mm of pelvis lag (5.8 mm vs 2.1 mm) even in the
normal motion.

### 17.3 What each method does (measured)

**Pelvis too low (`low`).** The arms are fully straight at z ≈ −0.78 to −0.79.
γ = 0 still tracks at −0.78 and fails at −0.80. Each cell is the hand error
and the max joint speed.

| Target z | Grip-first (update 2) | Equal weights (update 1) | No damping (γ = 0) |
|---|---|---|---|
| −0.78 | 0.3 mm / 0.7 rad/s | 1.0 mm / 0.8 rad/s | 0.1 mm / 0.9 rad/s |
| −0.80 | 0.3 mm / 1.1 rad/s | 6.8 mm / 1.3 rad/s | 137 mm / 165 rad/s |
| −0.85 | 0.3 mm / 1.6 rad/s | 23 mm / 1.8 rad/s | 771 mm / 572 rad/s |
| −1.00 | 0.3 mm / 2.1 rad/s | 126 mm / 59 rad/s | 853 mm / 905 rad/s |
| −1.50 | 0.4 mm / 3.4 rad/s | 238 mm / 91 rad/s | 1610 mm / 1670 rad/s |
| −3.00 | 0.7 mm / 5.5 rad/s | — | — |

**Too far left or right (`side`, at the top of the pull).** The far arm is
straight at |y| ≈ 0.30–0.35, and +y and −y are mirror images to 0.1 mm. Each
cell is the hand error, pelvis error, and max joint speed.

| Target \|y\| | Grip-first | Equal weights | No damping |
|---|---|---|---|
| 0.30 | 2.3 mm / 15 mm / 2.1 rad/s | 5.2 mm / 5 mm / 2.1 rad/s | 0.2 mm / 0.2 mm / 2.2 rad/s |
| 0.40 | 6.2 mm / 69 mm / 3.0 rad/s | 34 mm / 34 mm / 3.3 rad/s | 86 mm / 0.2 mm / 55 rad/s |
| 0.60 | 10 mm / 256 mm / 4.6 rad/s | 180 mm / 115 mm / 68 rad/s | 1077 mm / 0.2 mm / 734 rad/s |
| 1.00 | 12 mm / 650 mm / 6.9 rad/s | — | — |

**How to explain the three columns:**

1. **Grip-first.** The robot hangs at full stretch with its hands locked on
   the bar. The pelvis stops at the edge of reach, so its error is just the
   unreachable distance (220 mm for a −1.00 target). The elbows stop at
   1.41–1.43 rad, just short of straight. Joint speeds stay low.
2. **Equal weights.** Least squares splits the conflict, so the hands slide
   off the bar. Past about 20 cm out of reach the joint speeds jump (59 rad/s)
   and shoulders go past their limits.
3. **No damping.** 1/σ → ∞. Each step `dt·q̇` is enormous and lands far
   outside where the linearization holds, so the next step is worse still.
   The elbows reach 4–11 rad (limit 2.09), which is bending backwards. The
   hands end up 0.8–1.6 m from the bar. The pelvis error is a perfect 0.2 mm,
   because the pelvis rows are the easy part of the Jacobian. This is the
   "arms ripping out of their sockets" picture. **Priority alone doesn't save
   you without damping.**
4. **Sideways, grip-first's hand error is larger (up to 12 mm) than when
   too low (0.3 mm).** Near the edge of reach the feedforward velocity is
   badly approximated by the linearization, and the far shoulder is pushing
   against its limit.

### 17.4 What each update 2 design choice buys (measured with it removed)

| Change | Without it |
|---|---|
| Grip before pelvis | hands 23–238 mm off the bar (z = −0.85 to −1.5) |
| `N1 @` in front of `(J2 N1)#` | 6–10 mm grip leak (vs 0.3 mm) at z = −0.85 to −1.0 |
| γ₂ = 0.05 for the pelvis (vs 0.02) | 88 rad/s, elbows bent backwards to 1.76 rad at z = −1.0 |
| Pelvis error cap 0.10 m | 75 rad/s, 126 mm hand error at z = −1.5 |
| Joint-limit push (`lamlim = 50`) | joints 4.5 rad past their limits at y = 0.40 |

---

## 18. Measured results

The muscle-up, from `python3 report/check2.py`:

| Metric | Value |
|---|---|
| Worst grip-point error | 1.7 mm |
| Worst pelvis error | 5.8 mm (2.1 mm with equal weights, which have less damping) |
| Fastest joint | 1.49 rad/s |
| Joint-limit violations | none |
| Closest to a limit | elbows −1.038 vs −1.047 (in the dip) |
| Hand roll about the bar | about 187° per rep |
| Cycle 2 vs cycle 1 | 0.0000 rad |

What isn't modeled: forces, torques, dynamics (can 25 N·m shoulders lift the
G1?), collisions with the bar, and finger contact.

---

## 19. "Walk us through X": spoken answers

Each of these is about a minute out loud. Say the bold sentence first.

**"Walk us through your DOFs."**
**35 total, 23 in the IK: 6 for the floating pelvis, 3 waist, and 7 per arm.**
The other 12 are the legs. They appear in no task Jacobian, so we don't solve
for them; they just follow their posture directly. The 14 finger joints are
fixed angles. We specify 16 rows (5 per hand plus 6 for the pelvis), so the
redundancy is 7: 3 in the waist and 2 per arm (elbow swivel and roll about
the bar).

**"Walk us through how one hand is constrained."**
**3 position constraints and 2 orientation constraints; roll about the bar is
free.** We get the palm pose and Jacobian from our HW5 chain, shift to the grip
point with `Jv − [r]× Jw`, and add the pelvis columns to get a 6×23 world
Jacobian. The first three rows and `PHAND − p` give the position task. For
orientation we take the hand axis `a` that should lie along the bar. `a × ŷ` is
the small rotation that would align it. We keep only its x and z components
with `PERP`, and the matching ω_x and ω_z Jacobian rows. Dropping the ω_y row
is what leaves the roll free. The hands roll about 187° during a rep.

**"Walk us through one IK step."**
**Grip first, then the pelvis in what's left, then posture in what's left of
that.**

1. Build the 10 grip rows and the 6 pelvis rows.
2. The references are λe for the grip, and the spline velocity plus capped λe
   for the pelvis.
3. Solve the grip with a weighted, damped pseudo-inverse.
4. Compute the grip's null-space projector N1.
5. Solve for the pelvis motion the grip step hasn't already delivered, using
   `(J2 N1)#`, and project it with N1 again.
6. Add the posture and joint-limit push through the null space of all 16
   rows.
7. Integrate the pelvis position, the pelvis rotation (an exact rotation about
   ω), and the joints.

**"Walk us through what happens at a singularity."**
**When the pelvis target is too low, the arms straighten and the IK can no
longer lower the pelvis without moving the hands.** In our terms `J2 N1` loses
rank: its smallest σ drops to 0.006, in the pelvis-z direction. Damping turns
1/σ into σ/(σ² + γ²), so the gain in that direction goes to 0 instead of
infinity. The grip is level 1, so the hands stay on the bar at 0.3 mm. The
pelvis just stops at z ≈ −0.78, and the elbows stop at 1.42, short of straight.
With our old equal weights the hands slide 13–24 cm off the bar. With no
damping, joints hit about 900 rad/s and the elbows bend backwards.

**"Walk us through the trajectory."**
**Only the pelvis is planned: position, pitch, and a leg posture, through four
waypoints.** The waypoints are hang, pull, dip, and support, over a 12 s
loop. The splines are cubic Hermite, with Catmull–Rom velocities at the
interior knots and zero velocity at the holds. The trajectory hands the IK
pd, vd, Rd = Roty(pitch), wd = ŷ·pitch_dot, and qnom. The spline velocities
are feedforward; pd and Rd give the feedback error.

**"Why weighted, and why damped?"**
**Weighted decides which joints do the work. Damped keeps the speeds finite
near singularities.** We weight the waist at 0.15, so it costs about 44×
more and the arms do the pulling. Damping adds γ²I before the inverse, which
caps the gain at 1/(2γ). Grip γ = 0.02: the grip Jacobian always has full rank,
because the pelvis columns are in it. Pelvis γ₂ = 0.05: that's where the
singularity lives.

**"How does it start?"**
**Newton–Raphson onto the bar.** It's the same step with λ = 1/dt, so
Δq = J# e, run 200 times from an arms-up guess. The guess picks the solution
branch.

---

## 20. Quiz questions and answers

**DOFs**

1. *How many DOFs?* 35 = 6 floating + 29 actuated (12 legs, 3 waist, 14 arms).
   The IK solves for 23 (no legs). The fingers (14) aren't in the IK.
2. *How many do you specify?* 16 (10 grip + 6 pelvis). 7 are left over.
3. *Are they all needed?* The 12 legs aren't. They're decoupled (zero columns
   in every task), so they're out of the solve and follow their posture
   directly. The 23 that matter are the pelvis, waist, and arms. Locking the waist made the shoulder rolls
   hit their limits.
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
10. *Why not constrain all 6?* The hand has to roll about 187° over the bar
    during the turnover.
11. *Why the `GRIP` offset?* The bar sits at the base of the fingers, not at
    the palm-frame origin. We use `p + R·GRIP` and `Jv − [r]× Jw`.

**Tasks and priority**

12. *Do the tasks have equal weight?* No: grip > pelvis > posture. Update 1
    was equal weight. They give the same answer when everything is reachable
    and differ only when the tasks conflict.
13. *Write the formula.* `q̇ = J1#ẋ1 + N1(J2N1)#(ẋ2 − J2J1#ẋ1) + (I − J12#J12)q̇_sec`.
14. *What does N1 mean physically?* The motions that leave both grips
    unchanged: moving the body while the hands stay on the bar.
15. *Are the joint weights task weights?* No. They're on the columns (DOFs)
    and decide which joints move. Priority is on the rows (tasks).
16. *Why can a joint still exceed a limit?* The push is level 3. It can't
    override motion that a primary task demands.

**Singularities and damping**

17. *What's the singularity?* A straight arm. `J2 N1` loses rank in pelvis z
    (σ goes to 0.006).
18. *What happens when the target is too low?* The hands stay at 0.3 mm. The
    pelvis stops at −0.78 and the elbows at 1.42, with speeds of 2 rad/s or
    less.
19. *Damping in SVD terms?* 1/σ becomes σ/(σ² + γ²). The max gain is
    1/(2γ), and the gain goes to 0 as σ → 0.
20. *Why two γ?* The grip Jacobian is never singular, because it includes
    the pelvis columns. The pelvis level is where the singularity is.
21. *Why the error cap?* λe grows with the distance to an impossible target.
    The cap limits the request to 2 m/s.
22. *What does damping cost?* Accuracy: the pelvis lags 5.8 mm vs 2.1 mm,
    and 15 mm at 0.30 m sideways.

**Mechanics**

23. *λ?* 20 /s. The error decays as `e^(−λt)`, a 50 ms time constant.
24. *Feedforward vs feedback?* Feedforward is the spline velocity (zero for
    the grip, since the bar is still). Feedback is `λe`.
25. *Why `Rotn` for the pelvis?* It's the exact rotation about a constant ω,
    so R stays orthonormal.
26. *How is the start found?* Newton–Raphson: λ = 1/dt gives Δq = J# e.
27. *Why Catmull–Rom?* So the motion flows through the interior knots. The
    holds get zero velocity.
28. *Who publishes the link transforms?* We publish `world → pelvis`;
    `robot_state_publisher` turns `/joint_states` into everything below it.
29. *What's missing from the model?* Dynamics and torques, collisions, and
    finger contact.

---

## 21. Symbols, gains, and where they live in the code

| Symbol | Value | Meaning | Code |
|---|---|---|---|
| x | 23 | `[v, ω, 17 upper-body joints]`, what the IK solves | `x` in `step()` |
| q̇ | 35 | `[v, ω, 29 joints]`, returned and published | `qdot` |
| J1, e1 | 10×23, 10 | grip task | `tasks()` → `Jgrip, egrip` |
| J2, e2 | 6×23, 6 | pelvis task `[I 0]` | `tasks()` → `Jpel, epel` |
| N1 | 23×23 | grip null-space projector | `step()` |
| λ | 20 /s | task feedback gain | `self.lam` |
| λ_s | 5 /s | posture gain | `self.lams` |
| λ_lim | 50 /s | joint-limit push gain (0.15 rad band) | `self.lamlim` |
| γ | 0.02 | grip damping | `self.gamma` |
| γ₂ | 0.05 | pelvis damping | `self.gamma2` |
| e_max | 0.10 m | pelvis feedback error cap | `self.emax` |
| W | 1; waist 0.15 | joint weights (columns) | `self.W` |
| dt | 0.01 s | step / timer period | `self.dt` |
| `GRIP` | (0.062, ∓0.038, 0) | palm → grip point | `g1.py` |
| `GRIPAXIS` | −z (left), +z (right) | palm axis along the bar | `g1.py` |
| `PERP` | `[[1,0,0],[0,0,1]]` | keeps the x, z rows | `g1.py` |
| `PHAND` | bar ± 0.22 ŷ | hand spots | `g1.py` |


---
---

# Part II: The Final Version (`muscleup_final/`)

Everything here uses only what we did in class: our HW5 `KinematicChain`,
the weighted, damped pseudo-inverse, a primary task with extra rows (HW7
P2b), secondary tasks in the null space (HW7 P2c joint centering, HW7 P3c
"keep the elbow bent"), and `goto`/`spline` keyframes. The ROS package is
now called `muscleup_final`. Updates 1 and 2 are in `archive/`.

## 22. What changed, in one table

| Problem in update 2 | Fix | Result |
|---|---|---|
| The body hung with its center of mass up to **18.8 cm behind the bar**. The hands roll freely on the bar, so they can't hold that (it needs 67 N·m about the bar; the wrists are rated 5 N·m). A real robot would swing. | New pelvis waypoints: x = −0.03 / −0.11 / −0.10 / −0.09 (hang / pull / dip / support), with the legs piked forward as a counterweight at the top | center of mass within 2.4 cm of the bar's vertical plane through the whole muscle-up |
| **Elbows drifted out into a "chicken wing"** (16–21 cm out, shoulder roll up to 2.22 against a 2.25 limit). Nothing controlled the arm's 7th DOF. | Joint center for the **shoulder roll** (tucked, 0.20 rad) in the secondary task | elbows 4–8 cm out; shoulder roll 0.04…0.56; no joint reaches a limit in the muscle-up |
| **Joints could pass their limits**: update 2's limit push was the lowest priority | Joint limits are **rows added to the primary task** | 0.0000 rad overshoot in every case |
| Past full extension the elbow could **bend backwards** (URDF limit 2.09; straight is 1.45) | Elbow limit set to **1.30 rad** (99.7 % of reach) | never past straight |
| After the arms had been straight, they **stayed straight** and the robot came back on a different arm configuration | Elbow joint center **bent** (0 rad) with a small weight (HW7 P3c) | recovers in 0.05–0.14 s; every loop repeats exactly |
| After full extension the forearm "unwound" (wrist roll 1.67 → 0.17) | Wrist joint centers at their muscle-up values (roll ±1.2, pitch −0.45) instead of 0 | same as above |
| A near-singular torso request made big fast steps and the hands slipped (up to 5 cm with `mode=height`) | Torso task capped at 2.5 rad/s; grip null space computed (almost) undamped | hands ≤ 1.3 mm in every case |

What did **not** change: the 5-row grip with free roll about the bar, the
floating base, the 6×23 hand Jacobian, the weighted damped pseudo-inverse,
grip-before-torso priority, the keyframe splines, the 100 Hz node.

---

## 23. How to run it

Everything is in [`commands.md`](commands.md): one `ros2 launch` per case
(`case:=extend_low`, `case:=asym`, ...), and at the bottom the offline
version that prints numbers (`python3 -m muscleup_final.run CASE`).

The offline check prints, for one loop of the case:

* **hands on the bar**: worst grip error per hand;
* **torso**: how far it fell short, per component;
* **joints**: max speed, biggest jump in one 10 ms step, velocity reversals
  (oscillation), any limit overshoot and which joints reached a limit;
* **arm out of reach**: which arm went straight first (elbow at 1.30);
* **recovery**: how long after the torso target comes back in range the
  torso is within 10 mm again; whether the next loop repeats exactly.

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
   constraints, and nothing chose the spare motion (posture weight 0 on
   the shoulders and elbows). Newton–Raphson landed on a branch with the
   elbows flared out, the shoulder roll at 2.22 (limit 2.25) and an elbow
   0.009 rad from its limit. Only the lowest-priority push held them.
   That's the "weird" look.
3. **Limits could be crossed** whenever a task needed it, because the push
   was the last thing solved.

---

## 25. The final IK

`muscleup_final/ik.py`, `G1.step()`. Same structure as update 2:

```
qdot = J1# xr1  +  N1 (J2 N1)# (xr2 - J2 J1# xr1)  +  N12 qsdot
J#   = W (JW)^T [(JW)(JW)^T + gamma^2 I]^-1           weighted, damped
N1   = I - J1# J1          N12 = null space of tasks 1 and 2
```

| | Task | Rows | Damping |
|---|---|---|---|
| 1 | **grip**: each hand to its own target point (3) + axis along the bar (2) | 10 | 0.02 |
| 1 | **joint limits**: a joint that would cross a limit this step must land exactly on it | 0–17 | (same) |
| 2 | **torso**: only the pelvis components the mode prescribes | 1–6 | 0.05 |
| — | **posture** (secondary): joint centers for waist, wrists, legs, shoulder roll, elbow; free torso components back to their waypoints | null space | — |

**Joint limits as task rows.** Solve; predict `q + dt·qdot`; for each
joint that would land past a limit, add a row `e_iᵀ` to task 1 with
`xr = (limit − q_i)/dt`; solve again (at most 8 times). It's the same idea
as HW7 P2b's extra task row `J7 = [0.5 0 1 0 0 0 0]`, with the row picking
out one joint. Being in task 1, it ranks with the grip, above the torso.
The joint lands exactly on its limit and the torso works around it. Each
step starts with no rows, so a joint leaves its limit as soon as nothing
pushes it there. The legs aren't in any task, so they are simply clipped.

**The elbow limit is 1.30, not the URDF's 2.09.** The arm is straight at
1.45: past that it bends backwards. And not 1.45 exactly: at the
singularity the elbow has no effect on the reach, so an elbow stopped
there would never bend again.

**The torso mode** (`mode:=`) picks which rows of `[I6 0]` are in task 2:

| Mode | Prescribed | Free |
|---|---|---|
| `full` (default) | x y z roll pitch yaw | — |
| `pos` | x y z | orientation |
| `upright` | x z pitch yaw | sideways y, roll |
| `height` | z | everything else |

Free components are pulled back toward their waypoint values by the
secondary task, so they move when the grips need them and come back when
they don't.

**The secondary task** is HW7 P2c's joint centering,
`qsdot = lams · w · (q_center − q)`, projected into the null space of tasks
1 and 2, so it can't disturb the hands or the torso. The centers and
weights `w`:

| Joint | Center | Weight | Why |
|---|---|---|---|
| waist, legs | 0 / the waypoint's hip and knee | 1 | stand straight; legs follow the keyframes |
| wrist roll, pitch | ±1.2, −0.45 | 1 | where they sit in a clean muscle-up |
| **shoulder roll** | **0.20** (tucked) | 3 | picks the elbow position on its swivel circle (section 31) |
| **elbow** | **0** (bent 90°) | 0.1 | HW7 P3c: bend again after being straight |
| other shoulder joints | — | 0 | left to the tasks |

**The speed cap.** When the torso target is out of reach near a
singularity, `(J2 N1)#` can still ask for a big step. A 6 rad/s step is
far outside where the linearization holds, and the hands moved (50 mm in
`reach mode=height dz=0.4`). Capping the torso task's motion at 2.5 rad/s
fixes it. Normal motion is far below the cap (the muscle-up peaks at
1.6 rad/s).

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
| What gives way? | the torso: it stops 170 mm short, almost all in z (x 7 mm) |
| What do the arms do? | both go straight together (t = 3.57, elbows at the 1.30 limit) |
| Joints jump? | no: max 0.014 rad in one step, 1.36 rad/s |
| Oscillate? | no: 0 velocity reversals |
| Any limit crossed? | no (0.0000) |
| Recovery? | the torso is back within 10 mm **0.14 s** after the target is in reach again |
| Resumes smoothly? | yes: the pull-up afterwards is the normal one, and the next loop repeats exactly |

**Why it behaves:** the grip is task 1, so only the torso can give. At
straight arms `J2 N1` loses rank in the pelvis z direction (σ → 0). The
damping turns the gain 1/σ into σ/(σ² + γ²) → 0, so the IK stops asking,
and the cap keeps the request finite. The elbow limit stops the arm just
short of straight, so it can bend again. The elbow center makes sure it
does.

**With a switch changed** (`commands.md`, section 4):

| Case | Result |
|---|---|
| `target=-1.5` (72 cm out of reach) | hands 0.4 mm, 2.9 rad/s, no oscillation, recovery 0.05 s: the size of the error doesn't matter |
| `priority=false` (update 1's equal weights) | hands **81 mm off the bar**, 41 rad/s, 0.41 rad jumps, 274 velocity reversals: least squares splits the error between the hands and the torso |
| `damping=false` | hands stay on (0.3 mm, thanks to the limit rows and the cap), but the joints **chatter** (591 velocity reversals) and the loop doesn't repeat. Same lesson as HW7 P3: without damping, a singularity makes the joints oscillate |

---

## 27. Straight arms at the top (`extend_high`)

Muscle-up to support (pelvis 0.12 above the bar), then the pelvis is
pushed up to 0.40, past arm lockout; hold; back to support; lower. The legs
straighten while pressing (hip −0.4), so the piked thighs don't pass
through the bar on the way back.

* Hands 0.3 mm. The torso stops 145 mm short (z).
* Both arms go straight together (t = 7.37), and the waist pitch reaches
  its limit (0.52) as the body leans to get higher.
* No limit crossed, no jump (0.029 rad), no oscillation.
* Recovers: back within 10 mm **0.11 s** after the target returns; the
  lowering is the normal one and the next loop repeats exactly.

Without the bent-elbow center this case did **not** recover: after the
press the arms stayed straight (elbow 1.30 instead of 0.25), and the
robot held support with its shoulders and wrists instead. The lowering
then ran up to 105 mm off. That's what the HW7 P3c-style elbow task is for.

---

## 28. Side to side, front to back, twist

**`side`** (top of the pull, pelvis slid 0.40 m left, then right):

* Sliding left, the **right** arm (the far one) goes straight first
  (t = 7.14); sliding right, the left one does (t = 11.68). The left wrist
  roll reaches its limit even earlier (t = 4.35), but it doesn't stop the
  motion: the limit row holds it and the other joints take over.
* The torso stops 100 mm short sideways; hands ≤ 1.3 mm.
* The sweep from far left to far right is the hardest moment (3.4 rad/s);
  still no limit crossed, no oscillation, recovery 0.09 s.

**`swing`** (pelvis 0.35 m in front of / behind the bar at the hang): the
shoulder pitches reach their limits first, and then both arms go straight.
The torso stops 50 mm short. Hands 0.2 mm.

**`twist`** (pelvis yaw ±1.6 rad at the top of the pull): the torso still
follows (4 mm). To do so, the right shoulder yaw reaches its limit (turning
left), then the right arm goes straight; mirrored when turning right.
Hands 0.6 mm.

---

## 29. Two grips, one torso: uneven bars and asymmetric grips

The grip task already takes a separate target for each hand, and each
hand's 5 rows are separate rows of task 1. So two grips just means two
different targets against the one shared floating torso. Nothing in the IK
changes. The bars are drawn from the targets: one short bar per hand when
the heights differ.

**`uneven`** (right bar 0.20 m higher; torso mode `upright`): hang,
pull-up, lower. Hands 0.2 mm, torso 6.5 mm. The free components do what
you'd expect: the pelvis shifts 70 mm toward the high bar and rolls 4°.

**`asym`**, the instructor's experiment:

1. **A feasible asymmetric grip:** right hand 0.10 m higher and 0.05 m
   wider, pelvis at z = −0.62 (bent-arm hang). Everything is met.
2. **Increase the asymmetry** (right grip raised toward +0.45 m):
   * the **right arm limits first**: it goes straight when its grip is
     **0.18 m** up (t = 2.21);
   * from then on the torso gives way. At the worst it is **278 mm
     higher and 79 mm closer to the high hand** than commanded, and its
     orientation holds (roll 0.2°). The orientation rows can still be
     met; the height can't;
   * the **left arm** absorbs it: its elbow bends from 0.25 to −0.75 as
     the body is hauled up toward the right grip;
   * the waist barely moves (0.08 rad), because its weight makes it
     "expensive";
   * the hands stay on (≤ 0.4 mm).
3. **Change the torso target instead** (pelvis lowered to z = −0.85): again
   the **right** arm goes straight first (pelvis at −0.67), and the left
   arm stays bent (elbow 0.25).
4. Both times it recovers (0.09 s) and the next loop repeats exactly.

**Why the right arm:** both arms hang from the same torso. The arm whose
grip is farther from its shoulder uses up its reach first. Raising its
grip and lowering the torso both make that arm's needed reach longer.

---

## 30. How much of the torso must you prescribe?

`case:=reach`: the right grip rises while the pelvis is commanded to stay
low and centered. Compare the modes
(`python3 -m muscleup_final.run compare reach dz=0.10`):

| Mode | Prescribed | Torso error | What the free components did |
|---|---|---|---|
| `full` | x y z roll pitch yaw | **20 mm** (can't reach) | nothing is free |
| `pos` | x y z | 21 mm | yawed 14°, **no help** |
| `upright` | x z pitch yaw | **6 mm** (reached) | slid 69 mm toward the high bar, rolled 5° |
| `height` | z | 7 mm (reached) | the same slide, plus 28 mm in x and 26° of yaw nobody asked for |

With a harder target (`dz=0.25`) no mode reaches it, but freeing the
sideways shift and roll still gets 29 mm closer (132 vs 161 mm).

**Conclusions:**

* **The freedom that helps is sideways shift + roll toward the high grip**,
  the direction the limiting arm runs out of. Freeing the orientation alone
  (`pos`) doesn't help.
* **Prescribing everything over-constrains** an asymmetric reach: it
  forces a level, centered torso that isn't needed.
* **Prescribing only the height under-constrains**: the free components
  wander (26° of yaw). Before the speed cap, that big motion made the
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

**How we drive it:** a joint center on the **shoulder roll**, in the
secondary task. The null-space projection keeps only the part of that pull
that leaves the hands and the torso alone, which is the swivel. It's
HW7 P3c's elbow-up trick applied to the shoulder.

**The dance** (`case:=chicken`, top of the pull): the shoulder-roll center
goes 0.20 → 1.2 rad and back, four times.

* The elbows swing from **0.07 m to 0.18 m** out from the shoulders.
* Hands 0.1 mm, torso 0.9 mm, 1.25 rad/s. **Nothing else moves**: that's
  what null-space motion means.
* `sync:=false` alternates the elbows; still nothing else moves.

**The swivel's size depends on the elbow bend.** The elbow moves on a
circle whose radius shrinks as the arm straightens:

| Pose | Elbows swing between |
|---|---|
| top of the pull (well bent) | 0.07 – 0.18 m |
| hang (`pose:=hang`) | 0.06 – 0.11 m |
| straight arms (`pose:=straight`) | 0.08 – 0.09 m: **they barely move** |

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
with its hands on the bar.** In the equations, `J2 N1` loses rank and
σ → 0. The damped inverse turns 1/σ into σ/(σ² + γ²) → 0, so the IK stops
asking, and the speed cap keeps the request finite. The elbow limit at 1.30
stops the arm just short of straight, so it never bends backwards.
Measured: hands 0.1 mm, torso 170 mm short (only in z), no jump, no
oscillation. The arm's 7th DOF also disappears there.

### "Does it recover when the target returns?"

**Yes: within 0.14 s at the bottom and 0.11 s at the top, and the motion
afterwards is the same as if nothing had happened.** The torso error drops
back under 10 mm, the pull-up that follows is the normal one, and the next
loop repeats exactly. It took three things:

* an elbow limit short of the singularity (at exactly straight it never
  bent again);
* a bent-elbow joint center (otherwise, after the top press, the arms
  stayed straight and the lowering ran 105 mm off);
* realistic wrist centers (otherwise the forearm twist unwound at full
  extension).

### "Which arm limits the asymmetric case?"

**The arm whose grip is farther from its shoulder: the right arm, when its
grip is raised.** It goes straight once its grip is 0.18 m up (from a
feasible 0.10 m). Then the shared torso gives way: it ends up 278 mm
higher and 79 mm closer to the high hand than commanded, with its
orientation held. The left arm bends more (elbow 0.25 → −0.75) to follow,
and the hands stay on (≤ 0.4 mm). Lowering the torso instead also limits
the right arm first.

### "What does the seventh DOF do?"

**It swings the elbow around the shoulder–wrist line without moving the
hand: elbows in or out.** We set it with a shoulder-roll joint center in
the null space. The chicken dance swings the elbows 0.07 ↔ 0.18 m while
the hands move 0.1 mm. Its range shrinks as the arm straightens and is
gone at full extension. In update 2 nothing set it, and the elbows drifted
out until the shoulders were at their limits.

### "How much of the torso pose must you specify?"

**Height, lean and yaw. For asymmetric grips, leave the sideways shift and
roll free.** Fully specified, a 0.10 m-higher grip is missed by 20 mm.
Freeing the sideways shift and roll reaches it (6 mm) by sliding 69 mm
and rolling 5° toward the high bar. Freeing only the orientation doesn't
help. Height alone also reaches it but lets the pelvis wander (26° of
yaw). And the x we do prescribe has to be chosen for balance: update 2's
x put the center of mass 19 cm behind the bar.

### "When the tasks conflict, which one gives way, and why?"

**The lower priority always gives way, and the order follows what is
physically impossible versus what is merely different:**

1. **Joint limits and the grip** (task 1) don't give. A joint can't pass
   its stop, and a hand off the bar means the robot falls.
2. **The torso** (task 2) gives next. A pelvis a few cm off its path is
   just a slightly different motion. Every out-of-reach test shows this:
   hands ≤ 1.3 mm while the torso falls 5–29 cm short.
3. **The posture** (secondary: elbows in/out, wrists, waist) gives to
   everything. With straight arms the chicken dance just stops, and nothing
   else is disturbed.

**Why priority, not weights:** with equal weights (update 1,
`priority=false`) least squares splits the error, so the hands come
81 mm off the bar and the joints thrash. With priority, a lower task can
only use motion in the null space of the higher ones, so it can't disturb
them. The damping decides *how* the torso gives way: smoothly, at bounded
speed.

---

## 33. Final-version quiz and symbols

**Quick answers**

1. *What's in task 1?* The grip (10 rows) plus a row for every joint that
   would otherwise cross a limit this step.
2. *Why are limits in task 1, with the grip?* A joint can't physically
   pass its stop; ranking the torso above it would ask for a pose the robot
   can't take.
3. *Why stop the elbow at 1.30, not 1.45?* At 1.45 (straight) the elbow
   doesn't change the reach, so an elbow stopped there never bends again.
   1.30 is 99.7 % of the reach.
4. *How is the muscle-up balanced?* The pelvis x waypoints were chosen so
   the center of mass stays over/under the bar (within 2.4 cm). The hands
   roll freely on the bar, so they can't hold an off-center body.
5. *How do you control the elbows?* A shoulder-roll joint center in the
   null space. The projection turns it into the elbow swivel.
6. *Why a bent-elbow center with weight 0.1?* It makes the arm bend again
   after being straight. With weight 1 it fought the torso at the top
   press and the joints oscillated.
7. *Why the 2.5 rad/s cap?* Near a singularity the torso task asks for
   large steps; at 10 ms they break the linearization and the hands slip.
8. *How do you know it recovers?* The torso error is back under 10 mm
   within 0.05–0.14 s, and the next loop repeats exactly.
9. *What does `damping=false` show?* At straight arms the joints chatter
   (591 velocity reversals), like HW7 P3 without damping.

**New symbols**

| Symbol | Value | Meaning | Code |
|---|---|---|---|
| `ELBOW_LOCK` | 1.30 rad | the IK's elbow limit | `robot.py` |
| `ELBOW_STRAIGHT` | 1.45 rad | elbow at full reach (singular) | `robot.py` |
| `ELBOW_BENT` | 0 rad | elbow joint center | `robot.py` |
| `TUCK` | 0.20 rad | shoulder-roll joint center (elbows in) | `robot.py` |
| `WRIST_ROLL`, `WRIST_PITCH` | ±1.2, −0.45 rad | wrist joint centers | `robot.py` |
| `WROLL`, `WELBOW` | 3, 0.1 | posture weights: shoulder roll, elbow | `ik.py` |
| `vmax` | 2.5 rad/s | torso task speed cap | `G1.vmax` |
| `MODES` | full, pos, upright, height | which torso components are prescribed | `ik.py` |
