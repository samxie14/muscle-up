# G1 Muscle-up: Study Guide

Organized the way the presentation instructions list what they'll ask:
**(a)** the DOFs, the tasks, and the Jacobians' size and structure;
**(b)** how we calculate the Jacobians and forward kinematics; **(c)** how
we implement the IK, including prioritization and weighting; **(d)** how we
tuned the parameters; then **Other** (overview, trajectory, sliders, demos,
ROS, quick reference). Each part starts with the key questions for it,
answer first; the numbered sections after them are the detail. The same
key questions are in [`PRESENTATION.md`](PRESENTATION.md), under the half
of the talk they belong to (Q1–Q6 Karen, Q7–Q14 Sam).

## About this guide

How every piece of the final code works, with every formula and number
explained, so either of us can walk through any part of it when quizzed.
It describes **only the current code** in `muscleup/`.

Notation follows the lecture notes: Inverse Kinematics (**IK**),
Generalized Inverse (**GI**), Multiple Kinematic Chains (**MKC**),
Trajectories (**Traj**), and Set 7. What is from class and what is ours is
marked throughout.

**Where every number comes from.** Three kinds, and nothing else:

1. **Set in the code**: gains, damping, caps, limits, waypoints, slider
   ranges, grip geometry. The guide says where each lives (§26).
2. **From the URDF**: joint limits (elbow straight at 1.45, URDF maximum
   2.09, wrist roll ±1.97, waist ±0.52), link lengths, effort limits.
3. **Worked out by us**, marked *(hand calc)*: from the other two with an
   equation that is written out next to the number, e.g.
   `λ · e_max = 20 × 0.10 = 2 m/s`.

> [!IMPORTANT]
> **✏️ Whiteboard derivations are in boxes like this one.** Every
> calculation in this guide (D1 to D25) is derived step by step in a box
> where it's used. Each box starts with the **Result** to write first; the
> lines below it are the steps, and the note on the right of a line gives
> the fact that justifies it. All 25 are collected, in the same words, in
> [`DERIVATIONS.md`](DERIVATIONS.md). Where the text says *(hand calc)* or
> "✏️ Dn", the box has the full working.
>
> Under the Result, each box says **who studies it** (🟦 Karen: parts
> (a)–(b); 🟧 Sam: parts (c)–(d); ⬜ Both: Other), its **Class source**
> (lecture-note section plus the HW / Set 7 / quiz problem it follows; KC,
> MKC, IK, GI, Traj = the notes in `archive/refs/`), and **Ours** for any
> step that isn't from class.

Everything else is described in words: **what you see** in RViz or in the
`ros2 bag` plots in `docs/images/` (the same way the homeworks were
checked). The tuning was guess and check in RViz (§15.1). If asked for a
number we don't have, say what we saw and why it happens, which is more
convincing than a number anyway.

**Contents**

* ✏️ [**All derivations (D1–D25), for the whiteboard**](DERIVATIONS.md)

* [Part (a): DOFs, tasks, and Jacobians (size and structure)](#part-a-dofs-tasks-and-jacobians-size-and-structure)
  * Key questions: [Q1](#q1-which-dofs-and-how-many), [Q2](#q2-which-tasks-and-how-many), [Q3](#q3-jacobians-size-and-structure)
  * [1. Frames and directions](#1-frames-and-directions)
  * [2. Degrees of freedom](#2-degrees-of-freedom)
    * [2.4 Every DOF, joint by joint](#24-every-dof-joint-by-joint-to-enumerate-on-the-board)
  * [3. Tasks and the reference velocity](#3-tasks-and-the-reference-velocity)
  * [4. The grip: 5 constraints per hand](#4-the-grip-5-constraints-per-hand)
  * In the code: §27.1 (the 23 columns), §27.2 (hand placement on the bar), §27.6 (grip error)

* [Part (b): How we calculate the Jacobians and forward kinematics](#part-b-how-we-calculate-the-jacobians-and-forward-kinematics)
  * Key questions: [Q4](#q4-how-do-you-calculate-forward-kinematics), [Q5](#q5-how-do-you-calculate-the-jacobian)
  * [5. Forward kinematics: `KinematicChain`](#5-forward-kinematics-kinematicchain)
  * [6. The hand Jacobian: grip point and floating base](#6-the-hand-jacobian-grip-point-and-floating-base)
  * In the code: §27.5 (`KinematicChain.fkin`, `G1.hand`, line by line)

* [Part (c): How we implement the IK (prioritization, weighting, singularities)](#part-c-how-we-implement-the-ik-prioritization-weighting-singularities)
  * Key questions: [Q7](#q7-which-ik-and-what-equations), [Q8](#q8-how-do-you-prioritize-or-weight-the-tasks), [Q9](#q9-are-the-tasks-always-achievable-how-do-you-handle-conflicts), [Q10](#q10-what-singularities-and-how-do-you-handle-them-why-damped), [Q12](#q12-is-there-anything-it-cant-handle)
  * [7. The damped inverse](#7-the-damped-inverse)
  * [8. Primary and secondary: why the hands win](#8-primary-and-secondary-why-the-hands-win)
  * [9. The joint goal and the 7th DOF](#9-the-joint-goal-and-the-7th-dof)
  * [10. Joint limits and the elbow lock](#10-joint-limits-and-the-elbow-lock)
  * [11. The two caps](#11-the-two-caps)
  * [12. One IK step, line by line](#12-one-ik-step-line-by-line)
  * [13. The start: Newton–Raphson](#13-the-start-newtonraphson)
  * [14. Singularities: out of reach and back](#14-singularities-out-of-reach-and-back)
  * In the code: §27.7–27.11 (rows, `solve`, limit loop, integrating, startup)

* [Part (d): How we tuned the parameters](#part-d-how-we-tuned-the-parameters)
  * Key questions: [Q11](#q11-how-did-you-tune-the-parameters), [Q14](#q14-could-you-have-tuned-it-better-than-guess-and-check)
  * [15. How we tuned the parameters](#15-how-we-tuned-the-parameters)
  * [16. How we checked it, and how it relates to class](#16-how-we-checked-it-and-how-it-relates-to-class)
  * In the code: §27.12 (the out-of-reach message we tuned against)

* [Other: the project, trajectory, sliders, demos, ROS, and quick reference](#other-the-project-trajectory-sliders-demos-ros-and-quick-reference)
  * Key questions: [Q6](#q6-how-do-you-generate-the-trajectory-and-timing), [Q13](#q13-whats-from-class-and-whats-yours)
  * [17. The project in one minute](#17-the-project-in-one-minute)
  * [18. The code at a glance](#18-the-code-at-a-glance)
  * [19. The trajectory: waypoints and splines](#19-the-trajectory-waypoints-and-splines)
  * [20. The sliders: how they work and why they're valid](#20-the-sliders-how-they-work-and-why-theyre-valid) (code: §27.3–27.4)
  * [21. The two demos: what they show](#21-the-two-demos-what-they-show)
  * [22. The ROS side: node, slider window, RViz](#22-the-ros-side-node-slider-window-rviz)
  * [23. From class vs ours](#23-from-class-vs-ours)
  * [24. "Walk us through X": spoken answers](#24-walk-us-through-x-spoken-answers)
  * [25. More quiz questions and answers](#25-more-quiz-questions-and-answers)
  * [26. Symbols, gains, and where they live](#26-symbols-gains-and-where-they-live)
  * [27. How we implemented it: the code, step by step](#27-how-we-implemented-it-the-code-step-by-step)

---

# Part (a): DOFs, tasks, and Jacobians (size and structure)

Which DOFs and how many, which tasks and how many, and the Jacobians' sizes and structure.

## Key questions

Say the **bold sentence** first, then back it up.

### Q1. Which DOFs, and how many?

**35 on the robot, 23 in the IK.** 6 for the floating pelvis (v, ω) plus 29
joints: 12 legs, 3 waist, 7 per arm. The 14 finger joints are published at
fixed angles that wrap the bar. The IK solves
`q̇_c = [v (3), ω (3), waist (3), left arm (7), right arm (7)]`, N = 23.
The legs don't move either hand or the pelvis frame, so their columns are
zero in every task Jacobian; we leave them out and publish them at 0.
The pelvis has to be in: the hands are what's fixed, so the body only moves
because the pelvis moves. We integrate its pose ourselves and broadcast
`world → pelvis` (§2).

✏️ **Board:** D1 (boxes below, or [DERIVATIONS.md](DERIVATIONS.md)). To name every joint: [§2.4](#24-every-dof-joint-by-joint-to-enumerate-on-the-board).

### Q2. Which tasks, and how many?

**Three tasks, 19 rows, plus a joint goal in the 4 directions left over.**

| Task | Rows | Priority |
|---|---|---|
| grip: per hand, grip point on the bar (3) + palm axis along the bar (2) | 10 | primary |
| joint limit: a row for each joint that would pass its limit this step | 0–17 (usually 0) | primary |
| torso: pelvis position (3) + orientation (3) | 6 | task t |
| waist held straight | 3 | task t |
| joint goal: elbows tucked, elbow bent, wrists in muscle-up pose | uses the 23 − 19 = 4 left | null space of task t |

The 4 left over are 2 per arm: the elbow swivel (the 7th DOF) and the roll
about the bar. Roll is left free on purpose: the wrists have to turn over
the bar in the transition (§4).

✏️ **Board:** D1, D4 (boxes below, or [DERIVATIONS.md](DERIVATIONS.md)).

### Q3. Jacobians: size and structure?

**3×10 per chain from HW5, turned into a 6×23 world Jacobian per hand; the
grip is 10×23, task t is 19×23.**

```
            pelvis v    pelvis ω       waist + this arm (10)    other arm (7)
J_hand = [    I₃      −[p − p_c]×        R_c Jv_grip                 0  ]    6 × 23
         [    0           I₃             R_c Jw                      0  ]

J_grip  = per hand [J_hand v rows ; PERP · J_hand ω rows]           10 × 23
J_p     = [J_grip ; limit rows]                                     10(+k) × 23
J_t     = [J_p ; J_torso = [I₆ 0] ; waist rows of I₂₃]              19(+k) × 23
```

`PERP = [[1,0,0],[0,0,1]]` keeps ω_x, ω_z and drops ω_y (roll about the
bar). The torso Jacobian is just `[I₆ 0]` because the pelvis velocity *is*
the first 6 unknowns. `J_grip` doesn't lose rank even with straight arms:
a straight arm only loses the "outward" direction, and the pelvis columns
supply it (translation moves both hands the same way, rotation moves them
differently). The straight-arm singularity lives in `J_t`, where the torso
rows also pin the pelvis (§6, §14).

✏️ **Board:** D1, D6, D7, D8, D9 (boxes below, or [DERIVATIONS.md](DERIVATIONS.md)).

---

## 1. Frames and directions

| Frame / thing | Where | Notes |
|---|---|---|
| `world` | floor, below the bar | **x** forward (the way the robot faces), **y** to the robot's left (along the bar), **z** up |
| bar | `PBAR = (0, 0, 1.6)`, along world y, radius 1.6 cm | with a bar offset: two short bars, right at +dz/2, left at −dz/2 |
| hand spots | `PBAR ± 0.22 ŷ` (left +, right −) | 0.44 m apart |
| `pelvis` | floating, `g1.pc`, `g1.Rc` | root of both kinematic chains |
| `*_hand_palm_link` | tip of each chain | left palm's −z, right palm's +z lie along +ŷ when gripping |
| grip point | palm frame + `GRIP = (0.062, ∓0.038, 0)` | where the bar's **center line** passes through the hand |

All waypoint positions are **relative to the bar** (the bars' midpoint):
pelvis z = −0.78 means 0.78 m below the bar, at world z = 0.82.

| Axis | Points | In the motion | Rotation about it | Sliders on it |
|---|---|---|---|---|
| x | forward | the body swings behind the bar (x ≈ −0.1) to get the chest over | roll (not used, held 0) | — |
| y | robot's left, along the bar | hands at ±0.22; typewriter swings to +A (left) then −A | **pitch**: + leans forward | typewriter amplitude |
| z | up | pelvis −0.78 in the hang, +0.19 in support | yaw (not used, held 0) | bottom, top, bar offset |

Side view (`muscleup_side.rviz`) looks along y: you see x and z. Front view
(`muscleup.rviz`) looks along x: you see the sideways (y) motion.

---

## 2. Degrees of freedom

### 2.1 The count

| Group | DOFs | In the IK? |
|---|---|---|
| floating pelvis | 6 (v_x, v_y, v_z, ω_x, ω_y, ω_z) | **yes**: in both hand Jacobians and the torso rows |
| waist | 3 (yaw, roll, pitch) | **yes**: in both hand Jacobians and the waist rows |
| left arm | 7 (shoulder pitch, roll, yaw; elbow; wrist roll, pitch, yaw) | **yes** |
| right arm | 7 | **yes** |
| legs | 12 (hip pitch, roll, yaw; knee; ankle pitch, roll, per leg) | no: published at 0 |
| **total** | **35** = 6 + 29 joints | **N = 23 solved** |
| fingers | 14 (index 0/1, middle 0/1, thumb 0/1/2 per hand) | no: fixed angles |

Two orderings (`robot.py`):

* **IK unknowns** `q̇_c = [v (3), ω (3), waist (3), left arm (7), right arm (7)]`,
  N = 23. `UPPER` lists the 17 joints; `U[name]` is a joint's column (already
  offset by 6).
* **Published state** `q_c` = 29 joints in `JOINTS` order (legs, waist, left
  arm, right arm); `J[name]` is a joint's index. `step()` returns
  `qdot = [v, ω, 29 joint rates]` (35 long, legs 0).

### 2.2 What we specify and what's left

| Rows | Count |
|---|---|
| grip, 5 per hand (primary) | 10 |
| torso: pelvis position + orientation | 6 |
| waist held straight | 3 |
| **task t total** | **19** |
| left for the joint goal | 23 − 19 = **4**, i.e. 2 per arm |

The 2 spare DOFs per arm: the **elbow swivel** (elbow circling the
shoulder–wrist line, the "7th DOF") and **roll about the bar**. The joint
goal (§9) picks them.

> [!IMPORTANT]
> **✏️ DERIVATION D1: Counting DOFs, rows and matrix sizes** · [in DERIVATIONS.md](DERIVATIONS.md#d1-counting-dofs-rows-and-matrix-sizes)
>
> **Result:** 35 DOFs on the robot, N = 23 in the IK, 19 task rows, 4 spare (2 per arm).
>
> **Study:** 🟦 **Karen**, part (a): DOFs, tasks, Jacobian sizes
>
> **Class source:** Quiz 1 P1–P2 and Practice Quiz 1 P1 (counting DOFs; a free 3D body has m = 6); GI §1 (M × N Jacobian, rank r) and GI §3 (spare dimensions when r < N, used for a secondary task).
>
> **Ours:** the G1 count itself.
>
> ```
> robot:    6 pelvis (v, ω) + 12 legs + 3 waist + 7 + 7 arms = 6 + 29 = 35     (+14 fingers, fixed)
> IK:       legs are in no task → zero columns → dropped
>           N = 6 + 3 + 7 + 7 = 23
> rows:     grip   2 hands × (3 position + 2 orientation) = 10
>           torso  3 position + 3 orientation             =  6
>           waist  3                                       =  3
>           task t = 10 + 6 + 3                            = 19
> spare:    23 − 19 = 4  →  2 per arm (elbow swivel, roll about the bar)
>           per arm: 7 joints − 5 grip rows = 2
> sizes:    J_hand 6×23    J_grip = J_p 10×23    J_t 19×23    J_torso = [I₆ 0] 6×23
>           J† = Jᵀ (J Jᵀ + γ²I)⁻¹  →  (23×19)(19×19) = 23×19
>           I − J_t† J_t  is 23×23, trace ≈ N − rank = 23 − 19 = 4
> ```

### 2.3 Which DOFs actually matter ("that's a lot to solve for")

* **Legs: not needed.** No hip or knee moves a hand or the pelvis frame,
  so their columns in every task Jacobian are zero. The damped inverse
  would give them zero velocity and the null-space projector is the
  identity on them. They'd only ever follow their joint goal, which is 0
  (hanging straight). So they're out of the solve and published at 0.
* **Pelvis: needed.** The hands are fixed to the bar; the body moves
  *because* the pelvis moves. It's also what gives way when a target is out
  of reach. Hard-setting it would force the grip to fail instead.
* **Waist: kept, held straight by task rows.** A person keeps their trunk
  straight. The rows are below the grip, so the waist still bends a little
  when the grip needs it (you can see it bend slightly with uneven bars).
* **Arms: needed.** 7 joints for 5 grip constraints: 2 spare per arm.

### 2.4 Every DOF, joint by joint (to enumerate on the board)

🟦 **Karen**, part (a). Every number below is read from `urdf/g1_29dof_hands.urdf` and `robot.py`.

**Frame and words.** Zero pose (every joint at 0), pelvis frame: **x forward, y to the robot's left, z up**. Positions are in metres from the pelvis origin. **Pitch** = about y (swing forward/back), **roll** = about x (tip sideways), **yaw** = about z (twist about the vertical). Positive = right-hand rule about the axis. Right side = left side with y → −y. At zero the arms hang with the **elbow bent 90°, forearm pointing straight forward**.

**Board pattern: 35 = 6 + 12 + 3 + 7 + 7** (walk outward from the pelvis):

```
pelvis   6   floating body: 3 translations (v) + 3 rotations (ω)      (Quiz 1: free 3D body, m = 6)
leg  ×2  6   hip 3 (pitch, roll, yaw)  ·  knee 1 (pitch)  ·  ankle 2 (pitch, roll)
waist    3   yaw, roll, pitch, stacked just above the pelvis
arm  ×2  7   shoulder 3 (pitch, roll, yaw)  ·  elbow 1 (pitch)  ·  wrist 3 (roll, pitch, yaw)
-------------------------------------------------------------------------------------
         6 + 2·6 + 3 + 2·7 = 35 DOFs     29 URDF joints + 6 pelvis
fingers  14  7 per hand (thumb 3, index 2, middle 2): real joints, but fixed at grip angles
IK       N = 6 pelvis + 3 waist + 7 + 7 arms = 23   (legs: no task sees them → dropped)
```

**Indices.** `J` = index in the published 29-joint `q_c` (`JOINTS` = left leg, right leg, waist, left arm, right arm). `col` = column in the IK unknowns `q̇_c = [v, ω, waist, left arm, right arm]` (`U[name]`). The 35-long `qdot` that `step()` returns is `[v, ω, 29 joints]`, so a joint's place there is 6 + J.

**Pelvis (floating base): 6 DOFs, IK columns 0–5.** Not URDF joints: the URDF's root link is `pelvis`. We integrate `p_c`, `R_c` ourselves (D18) and broadcast them as the `world → pelvis` transform.

| col | DOF | what it moves | set by |
|---|---|---|---|
| 0 | v_x | whole body forward/back | torso rows, `J_torso = [I₆ 0]` (D8) |
| 1 | v_y | sideways along the bar | torso rows |
| 2 | v_z | up/down: the pull and the press | torso rows, z spline (D20) |
| 3 | ω_x | roll: tip sideways | torso rows |
| 4 | ω_y | pitch: lean back/forward | torso rows, pitch spline (D20) |
| 5 | ω_z | yaw: turn about the vertical | torso rows |

**Legs: 12 joints, J 0–11. Not in the IK; published at 0 (hanging straight).**

| J (L/R) | joint (`left_`/`right_` +) | where, left (x, y, z) | axis | limits (rad) | show it by |
|---|---|---|---|---|---|
| 0 / 6 | `hip_pitch_joint` | hip, (0, 0.064, −0.10) | y | −2.53 … 2.88 | swing the leg forward/back |
| 1 / 7 | `hip_roll_joint` | hip, (0, 0.116, −0.13) | x (tilted 10°) | L −0.52 … 2.97, R −2.97 … 0.52 | swing the leg out sideways |
| 2 / 8 | `hip_yaw_joint` | top of thigh, (0.05, 0.116, −0.25) | z (tilted 10°) | −2.76 … 2.76 | twist the leg, toes in/out |
| 3 / 9 | `knee_joint` | knee, (0, 0.119, −0.44) | y | −0.09 … 2.88 | bend the knee |
| 4 / 10 | `ankle_pitch_joint` | ankle, (0, 0.119, −0.74) | y | −0.87 … 0.52 | toes up/down |
| 5 / 11 | `ankle_roll_joint` | ankle, (0, 0.119, −0.76) | x | −0.26 … 0.26 | tilt the sole in/out |

**Waist: 3 joints, J 12–14, IK columns 6–8.** Held straight by the 3 waist task rows (goal 0, K = 1).

| J | col | joint | where (x, y, z) | axis | limits (rad) | show it by |
|---|---|---|---|---|---|---|
| 12 | 6 | `waist_yaw_joint` | pelvis origin, (0, 0, 0) | z | −2.62 … 2.62 | twist the torso |
| 13 | 7 | `waist_roll_joint` | (0, 0, 0.035) | x | −0.52 … 0.52 | lean sideways |
| 14 | 8 | `waist_pitch_joint` | (0, 0, 0.054), into `torso_link` | y | −0.52 … 0.52 | bend forward/back |

**Arms: 7 joints each. Left J 15–21 / columns 9–15; right J 22–28 / columns 16–22.** Goal and K are the joint goal (D14); limits are `robot.py`'s (right mirrors roll).

| J (L/R) | col (L/R) | joint (`left_`/`right_` +) | where, left (x, y, z) | axis | limits (rad) | goal, K | show it by / role |
|---|---|---|---|---|---|---|---|
| 15 / 22 | 9 / 16 | `shoulder_pitch_joint` | shoulder, (0, 0.100, 0.29) | y (tilted 16°) | −3.09 … 2.67 | none, K = 0 | swing the arm forward and up overhead. **Drives the pull and press**; left to the tasks |
| 16 / 23 | 10 / 17 | `shoulder_roll_joint` | (0, 0.141, 0.29) | x | L −1.59 … 2.25, R −2.25 … 1.59 | ±0.20 (tuck), K = 3 | lift the arm out sideways; goal keeps the elbows tucked |
| 17 / 24 | 11 / 18 | `shoulder_yaw_joint` | upper arm, (0, 0.147, 0.19) | z (along the upper arm) | −2.62 … 2.62 | 0, K = 1 | twist the upper arm about its length: mostly the elbow swivel |
| 18 / 25 | 12 / 19 | `elbow_joint` | elbow, (0.016, 0.147, 0.10) | y | −1.05 … **1.30** (URDF 2.09; locked, D16) | 0 (bent 90°), K = 0.1 | bend/straighten; 0 = bent 90°, ≈ 1.45 = straight |
| 19 / 26 | 13 / 20 | `wrist_roll_joint` | forearm, (0.12, 0.149, 0.095) | x (along the forearm) | −1.97 … 1.97 | L +1.2, R −1.2, K = 1 | twist the forearm (turn the palm over) |
| 20 / 27 | 14 / 21 | `wrist_pitch_joint` | wrist, (0.15, 0.149, 0.095) | y | −1.61 … 1.61 | −0.45, K = 1 | flex the hand up/down |
| 21 / 28 | 15 / 22 | `wrist_yaw_joint` | wrist, (0.20, 0.149, 0.095) | z | −1.61 … 1.61 | 0, K = 1 | wave the hand side to side |

The chain ends at `left_hand_palm_link`, at (0.24, 0.152, 0.095) through the fixed `left_hand_palm_joint`. The grip point is the palm plus `GRIP` (D5, D7). Each hand's chain is pelvis → waist (3) → arm (7) → palm = **10 joints**, which is why `J_hand` has 6 + 10 nonzero columns (D8).

**Fingers: 14 joints, 7 per hand. Fixed, not solved.** Published at the angles in `FINGERS` (wrapped around the bar). Right = left with the sign flipped.

| joint (`left_hand_`/`right_hand_` +) | where, left | axis | left angle (rad) |
|---|---|---|---|
| `thumb_0_joint` | thumb base, (0.27, 0.152, 0.095) | y | 0.0 |
| `thumb_1_joint` | thumb middle | z | 0.444 |
| `thumb_2_joint` | thumb tip | z | 0.852 |
| `index_0_joint` | index knuckle, (0.32, 0.153, 0.124) | z | −1.260 |
| `index_1_joint` | index tip joint | z | −0.893 |
| `middle_0_joint` | middle knuckle, (0.32, 0.153, 0.067) | z | −1.260 |
| `middle_1_joint` | middle tip joint | z | −0.893 |

**To show them live:** load the URDF with `robot_state_publisher` and open RViz with the joint-slider GUI (`joint_state_publisher_gui`), as in the homework setup. You get one slider per URDF joint: 29 + 14 fingers = **43 sliders**. The pelvis has none: it isn't a joint, which is exactly why it's 6 extra unknowns in our IK.

Also in [DERIVATIONS.md](DERIVATIONS.md#g1-joint-map-every-dof).

---

## 3. Tasks and the reference velocity

Every task is written the lecture's way (IK §3.2): a Jacobian and a
**reference velocity**

```
ẋ_r(t_k) = ẋ_d(t_k) + λ e(t_{k−1})          e(t_{k−1}) = e(x_d(t_{k−1}), x_c(t_{k−1}))
```

with the error stored at the end of the previous tick.

| Task | Rows | Jacobian | Reference `ẋ_r` |
|---|---|---|---|
| **grip** (primary) | 10 | per hand `[Jh[0:3]; PERP @ Jh[3:6]]` | `[v_hand; 0; 0]` per hand `+ λ e_grip` |
| **joint at a limit** (primary) | 0–17 | that joint's row of `I_N` | `(limit − q_i)/dt` |
| **torso** (task t) | 6 | `[I₆ 0]` | `[v_d; ω_d] + λ · cap(e_torso)` |
| **waist straight** (task t) | 3 | the waist rows of `I_N` | `λ (0 − q_waist)` |

```
J_p = [J_grip; J_lim]              ẋ_rp = [ẋ_r,grip; ẋ_r,lim]
J_t = [J_p; J_torso; J_waist]      ẋ_rt = [ẋ_rp; ẋ_r,torso; ẋ_r,waist]
```

**Error functions** (`TransformHelpers`, IK §4/§3):

* `ep(p_d, p) = p_d − p`.
* `eR(R_d, R) = ½ Σᵢ R[:, i] × R_d[:, i]`: the rotation vector (axis ×
  sin angle) that turns R onto R_d.
* The grip's orientation error is `PERP @ (a × ŷ)` (§4).

> [!IMPORTANT]
> **✏️ DERIVATION D3: The rotation error eR** · [in DERIVATIONS.md](DERIVATIONS.md#d3-the-rotation-error-er)
>
> **Result:** `eR(R_d, R) = ½ Σᵢ R[:,i] × R_d[:,i] = n̂ sin θ`, the axis n̂ times the sine of the angle θ that turns R onto R_d; ≈ θ n̂ when small.
>
> **Study:** 🟦 **Karen**, part (a): DOFs, tasks, Jacobian sizes
>
> **Class source:** IK §7 (Orientation Error, steps (a)–(e), reproduced below) and IK §4 (task table: `e_R = ½(x̂_c × x̂_d + ŷ_c × ŷ_d + ẑ_c × ẑ_d)`); HW6 P3/P4 (`wr = wd + lam*eRlast`).
>
> **Ours:** the small-angle check at the bottom (a shortcut, not the class proof).
>
> ```
> IK §7:  e_R(R_A, R_B) = ½ (x̂_B × x̂_A + ŷ_B × ŷ_A + ẑ_B × ẑ_A)       A = R_d (desired), B = R (current)
> (a) relative rotation:   ΔR = R_Bᵀ R_A,     ΔR_ij = (column i of R_B) · (column j of R_A)
> (b) axis/angle:          θ = acos((ΔR11 + ΔR22 + ΔR33 − 1)/2)
>                          n̂ = 1/(2 sin θ) · (ΔR32 − ΔR23,  ΔR13 − ΔR31,  ΔR21 − ΔR12)
> (c) error, in B:         ᴮe = n̂ sin θ = ½ (ΔR32 − ΔR23, ΔR13 − ΔR31, ΔR21 − ΔR12)
>                          ΔR32 − ΔR23 = ẑ_B·ŷ_A − ŷ_B·ẑ_A    (and so on)
> (d) to the world:        e = R_B ᴮe = ½ [ x̂_B(ẑ_B·ŷ_A − ŷ_B·ẑ_A) + ŷ_B(x̂_B·ẑ_A − ẑ_B·x̂_A)
>                                          + ẑ_B(ŷ_B·x̂_A − x̂_B·ŷ_A) ]
> (e) group the x̂_A terms:  ẑ_B(ŷ_B·x̂_A) − ŷ_B(ẑ_B·x̂_A) = (ŷ_B × ẑ_B) × x̂_A     ((c × b) × a = b(c·a) − c(b·a))
>                                                      = x̂_B × x̂_A           (ŷ × ẑ = x̂)
>     same for ŷ_A, ẑ_A  ⇒   e = ½ (x̂_B × x̂_A + ŷ_B × ŷ_A + ẑ_B × ẑ_A) = n̂ sin θ   ✓
> sin θ (not θ): shortest way round, continuous through 180°
>
> quick small-angle check (ours):  rᵢ = column i of R,   R_d = R turned by a small θ
>     r_dᵢ ≈ rᵢ + θ × rᵢ
>     rᵢ × r_dᵢ = rᵢ × (θ × rᵢ) = θ(rᵢ·rᵢ) − rᵢ(rᵢ·θ) = θ − rᵢ(rᵢ·θ)      (a × (b × c) = b(a·c) − c(a·b))
>     Σᵢ = 3θ − θ = 2θ        (Σ rᵢrᵢᵀ = I)        ⇒   ½ Σᵢ = θ   ✓
> ```

**Why the torso Jacobian is just `[I₆ 0]`:** the pelvis's own velocity *is*
the first 6 entries of `q̇_c`.

**Feedforward vs feedback.** `ẋ_d` is the spline's velocity (and the
sliders' rates, §19.5). `λe` corrects drift. If the rows are met,
`ė = ẋ_d − J q̇ = −λe`, so `e(t) = e(0) exp(−λt)`. With **λ = 20 /s**
(as in the hw5/hw6 solutions; IK §3.2 suggests 0.1/dt = 10) the time
constant is 50 ms.

> [!IMPORTANT]
> **✏️ DERIVATION D2: Reference velocity: why the error decays, tau = 50 ms** · [in DERIVATIONS.md](DERIVATIONS.md#d2-reference-velocity-why-the-error-decays-tau--50-ms)
>
> **Result:** `ẋ_r = ẋ_d + λe` gives `e(t) = e(0) e^(−λt)`, τ = 1/λ = 50 ms; per tick the error shrinks by `(1 − λdt)` = 20 %, so `λ < 1/dt = 100`.
>
> **Study:** 🟦 **Karen**, part (a): DOFs, tasks, Jacobian sizes
>
> **Class source:** IK §3.2 (`ẋ_r(t_k) = ẋ_d(t_k) + λ e(t_(k−1))`, time constant T = 1/λ), IK §5 (the loop, steps 1–8); HW5 P3 (λ = 20, "10–100 range"); HW6 P3/P4 solutions (`vr = vd + lam*eplast`); Quiz 2 P5.
>
> **Ours:** only the per-tick `(1 − λdt)` bound, one line on top of IK §3.2.
>
> ```
> task:         J q̇ = ẋ_r = ẋ_d + λ e,      e = x_d − x
> rows met:     ẋ = J q̇ = ẋ_d + λ e
> error rate:   ė = ẋ_d − ẋ = ẋ_d − (ẋ_d + λe) = −λ e
> solve:        e(t) = e(0) e^(−λt)
> τ = 1/λ = 1/20 = 0.05 s = 50 ms
>
> per tick (dt = 0.01 s):   e_(k+1) = e_k − dt·λ e_k = (1 − λ dt) e_k = (1 − 0.2) e_k
>                           → 20 % of the error removed per tick
> no overshoot:             1 − λ dt > 0  ⇒  λ < 1/dt = 100
> ```

**The stored error.** `step()` integrates, then calls `fkin()` (forward
kinematics at the new `q_c`) and `error(target)`, storing
`self.err = {'grip', 'torso'}` for the next tick, exactly as IK §5 steps
5–8.

---

## 4. The grip: 5 constraints per hand

### 4.1 What they are

| # | Constraint | Error | Jacobian row |
|---|---|---|---|
| 1–3 | grip point on its spot on the bar (x, y, z) | `ep(p_hand_target, p)` | `Jh[0:3]` (v_x, v_y, v_z) |
| 4 | palm axis doesn't tilt about world x | `(a × ŷ)_x` | `Jh[3]` (ω_x) |
| 5 | palm axis doesn't tilt about world z | `(a × ŷ)_z` | `Jh[5]` (ω_z) |
| free | **roll about the bar (world y)** | — | `Jh[4]` (ω_y) **dropped** |

### 4.2 The code

```python
GRIPAXIS = {"left": -nz(), "right": nz()}   # robot.py: palm axis that lies along the bar
PERP = np.vstack((nx(), nz()))              # [[1,0,0],[0,0,1]]: keep world x and z rows

# ik.py step(): the rows
Jgrip = np.vstack([np.vstack((Jh[0:3], PERP @ Jh[3:6])) for (_, _, Jh) in self.hands.values()])

# ik.py error(): the error, stored for the next tick
egrip = [np.concatenate((ep(tg["hand"][s], p), PERP @ cross(R @ GRIPAXIS[s], ny())))
         for (s, (p, R, _)) in self.hands.items()]
```

### 4.3 Why `a × ŷ` is the right error

* `a = R · GRIPAXIS[s]` is the palm axis in world; we want `a = ŷ`.
* `a × ŷ` points along the axis you'd rotate about to turn `a` onto `ŷ`,
  with length sin(angle). That's the same kind of quantity as `eR`
  (axis × sin angle), with "current × desired" in the same order, so it
  pairs with ω in `J q̇ = λe`.
* Rotating at ω changes `a` at `ω × a`. Only ω perpendicular to `a ≈ ŷ`
  (ω_x, ω_z) changes it; spinning about ŷ doesn't. That's the roll freedom.
* `a × ŷ` is perpendicular to ŷ, so its y component is always 0.

> [!IMPORTANT]
> **✏️ DERIVATION D4: The grip orientation error a x y** · [in DERIVATIONS.md](DERIVATIONS.md#d4-the-grip-orientation-error-a-x-y)
>
> **Result:** error `PERP (a × ŷ)` with rows `PERP Jh[3:6]` (ω_x, ω_z); ω_y, roll about the bar, doesn't change it, so it's left free.
>
> **Study:** 🟦 **Karen**, part (a): DOFs, tasks, Jacobian sizes
>
> **Class source:** built from IK §7 (error = n̂ sin θ, so `|a × ŷ|` = sin of the angle), IK §6 (`Ṙ = [ω]×R`) and IK §4 (a task can be any subset of position/orientation rows).
>
> **Ours:** the 5-row grip (drop the row about the bar) is our design, not a class formula.
>
> ```
> a = R · GRIPAXIS   (palm axis, world),   want a = ŷ (along the bar)
> |a × ŷ| = sin(angle a→ŷ),  direction = axis that turns a onto ŷ       → same form as eR (D3)
> y part:   (a × ŷ)·ŷ = 0   ⇒ only x, z carry information   ⇒ PERP = [[1,0,0],[0,0,1]]
>
> how ω changes it:   ȧ = ω × a,   near the goal a ≈ ŷ
> d/dt (a × ŷ) = (ω × a) × ŷ ≈ (ω × ŷ) × ŷ
>              = ŷ (ω·ŷ) − ω (ŷ·ŷ)                  ((a × b) × c = b(a·c) − a(b·c))
>              = −(ω − ω_y ŷ) = −(ω_x, 0, ω_z)
> ⇒ ω_y (roll about the bar) doesn't change the error   → drop that row, roll is free
> ⇒ rows ω_x, ω_z = λ (a × ŷ)_x,z   give   ė = −λ e     (same decay as D2)
> ```

### 4.4 What `PERP` does, twice

1. `PERP @ cross(...)` keeps the 2 meaningful error components.
2. `PERP @ Jh[3:6]` keeps the ω_x, ω_z rows. Without the ω_y row, roll about
   the bar is in the **null space**, free for the IK to use.

All rows are in **world** coordinates, and the bar is the world y axis, so
"drop ω_y" means exactly "allow rotation about the bar", whatever the
hand's orientation.

### 4.5 Why leave roll free, and what decides it

* A real hand rolls around a bar, and in a muscle-up the wrists **must**
  turn over the top of the bar in the transition. Fixing all 6 would mean
  planning a hand-roll trajectory that matches what the arms do.
* No task asks for a roll. It comes out of the solve: the torso task
  swings the forearm from below the bar to above it, and the hand rolls
  with it; the damped inverse picks the smallest joint motion; the joint
  goal pulls the wrists toward their muscle-up values; the limit rows stop
  them at their stops.

### 4.6 Subtleties

* **Mirrored `GRIPAXIS`:** the palm frames are mirror images, so −z (left)
  and +z (right) both end up along +ŷ.
* **Two solutions:** `a × ŷ = 0` also at `a = −ŷ` (hand flipped). The start
  pose (§13) puts us on the right one, and the flipped one is unstable under
  feedback.
* **Velocity-level, not exact:** integrating over a 10 ms step and the
  small damping let the grip point drift a tiny amount; the `λ e` feedback
  pulls it back every tick. In RViz the hands never visibly leave the bar.

### 4.7 The fingers: fixed, never solved

The 14 Dex3 finger angles (`FINGERS`, `robot.py`) are constants published
with every `/joint_states`, so the fingers draw. We picked the angles by
eye in RViz so that the index, middle and thumb close around the 1.6 cm
bar. Because the grip point is **on the bar's
axis** and the only free motion is rotation **about that axis**, rigid
fingers stay wrapped at any roll: a cylinder rotated about its own axis
doesn't change.

---

# Part (b): How we calculate the Jacobians and forward kinematics

## Key questions

Say the **bold sentence** first, then back it up.

### Q4. How do you calculate forward kinematics?

**Our HW5 `KinematicChain`, one chain per hand: pelvis → waist (3) → arm
(7) → palm. The two arms are calculated separately, then solved together
in one IK.** At startup it walks the URDF from the palm back to the pelvis
and stores each joint's fixed shift and axis. `fkin(q)` multiplies
`T = T · Tshift · Rot(n, q_i)` down the chain, recording each joint's
position `p_i` and axis `n_i`, and returns the palm `(p, R)` in the pelvis
frame. The world grip point is then `p = p_c + R_c (p_palm + R · GRIP)`,
where `(p_c, R_c)` is the pelvis pose we integrate ourselves (§5).

✏️ **Board:** D5 (boxes below, or [DERIVATIONS.md](DERIVATIONS.md)).

### Q5. How do you calculate the Jacobian?

**The chain gives columns `n_i × (p_tip − p_i)` and `n_i`; we make two
changes.** (1) The bar doesn't pass through the palm origin, so shift to
the grip point: `Jv_grip = Jv − [r]× Jw`, with `r = R · GRIP` (a point on
a rotating body moves at `v + ω × r`). (2) The pelvis floats: differentiate
`p = p_c + R_c (…)` with the pelvis moving at (v, ω) to get the `I₃` and
`−[p − p_c]×` pelvis columns, and rotate the chain columns into world with
`R_c`. The chain's 10 columns go to the waist and that arm; the other arm's
are zero (MKC: chains from a common root) (§6).

✏️ **Board:** D6, D7, D8 (boxes below, or [DERIVATIONS.md](DERIVATIONS.md)).

---

## 5. Forward kinematics: `KinematicChain`

*Real code, explained line by line: §27.5.*

`KinematicChain.py` is the HW5 code, line for line the same as the hw5
solution (`KinematicChainSol.py`). One chain per hand: `pelvis → waist (3) → arm (7) → palm`.
The waist is shared by both chains.

**The arms are calculated separately, then solved together.** `node.py`
builds two chains, `KinematicChain(self, "pelvis", PALM[s], CHAIN[s])` for
`s` = left and right. Every tick, `G1.hand(s)` calls `chains[s].fkin()`
with only that chain's 10 angles (waist + that arm), so each arm gets its
own FK and its own 3×10 Jacobians. Only after that are both placed into the
23-column hand Jacobians (§6), and one IK solve handles both arms at once.
The waist columns appear in both hands' rows, which is how the two chains
are coupled (MKC: chains from a common root).

**Building the chain (`parse_HTML`).** Start at the tip frame (the palm)
and repeatedly find the one URDF joint whose child is the current frame,
until reaching the pelvis. Every child has exactly one parent, so the path
through the tree is unique. Each step stores:

* `Tshift`: the fixed transform from the URDF `<origin xyz rpy>`;
* the type (fixed / revolute / prismatic);
* `nlocal`: the joint axis in its local frame.

The active joints are numbered 0–9 and checked against
`CHAIN[s] = WAIST + ARM[s]`.

**`fkin(q)` with 10 joint angles:**

1. `T = I` (the pelvis frame).
2. Each step: fixed `T = T · Tshift`; revolute
   `T = T · Tshift · Rot(nlocal, q_i)`. After each active joint, record its
   position `p_i` and axis `n_i = R · nlocal` (in the pelvis frame).
3. The tip: `p_tip`, `R_tip`.
4. Columns, for revolute joint i:
   ```
   Jv[:, i] = n_i × (p_tip − p_i)     tip linear velocity from spinning joint i
   Jw[:, i] = n_i                     tip angular velocity
   ```

Returns `(p, R, Jv, Jw)`, **in the pelvis frame**, each Jacobian 3×10.

> [!IMPORTANT]
> **✏️ DERIVATION D5: Forward kinematics and the world grip point** · [in DERIVATIONS.md](DERIVATIONS.md#d5-forward-kinematics-and-the-world-grip-point)
>
> **Result:** `T = Π (Tshift · Rot(n, qᵢ))` down the chain; world grip point `p = p_c + R_c (p_palm + R·GRIP)`.
>
> **Study:** 🟦 **Karen**, part (b): forward kinematics and Jacobians
>
> **Class source:** KC §3.3 (URDF → chain: fixed `<origin>` then `Rot(n, θ)`), KC §4.1 (`T⁰ᵢ = T⁰ᵢ₋₁ · ⁱ⁻¹Tᵢ`, `nᵢ = R⁰ᵢ n_local`); HW5 P6 (fkin in KinematicChain.py: `T @ T_from_Rp(Rotn(nlocal, q), pzero())`); Quiz 1 P5, Practice Quiz 1 P3 (chains by hand); MKC §3 Step 2 (chaining a frame onto another).
>
> **Ours:** the GRIP offset values.
>
> ```
> T = I                                   (pelvis frame)
> each URDF step:   T ← T · Tshift        (fixed <origin xyz rpy>)
> revolute joint:   T ← T · Rot(n_local, qᵢ)
>                   record  pᵢ = position of T,   nᵢ = R_T · n_local
> tip:              (p_palm, R) = T        (pelvis frame)
> grip offset:      r = R · GRIP           (GRIP = (0.062, ∓0.038, 0) in the palm frame)
> world:            p = p_c + R_c (p_palm + r),      R_world = R_c R
> ```

> [!IMPORTANT]
> **✏️ DERIVATION D6: Jacobian column of a revolute joint** · [in DERIVATIONS.md](DERIVATIONS.md#d6-jacobian-column-of-a-revolute-joint)
>
> **Result:** `Jv[:,i] = nᵢ × (p_tip − pᵢ)`, `Jw[:,i] = nᵢ`.
>
> **Study:** 🟦 **Karen**, part (b): forward kinematics and Jacobians
>
> **Class source:** KC §4.2.2 (rotary joint: `ω_i = ω_(i−1) + n_i θ̇_i`), KC §5 (sum up the chain), KC §6 (the revolute column); HW5 P6 solution (`Jv[:,i] = cross(n[i], ptip − p[i])`); Quiz 2 P2, Practice Quiz 2 P2, HW4 P4 (Jacobian by geometry).
>
> ```
> joint i turns at q̇ᵢ about axis nᵢ through point pᵢ
> ⇒ everything past it rotates at   ω = nᵢ q̇ᵢ
> a point at p_tip on that body moves at   ω × (p_tip − pᵢ) = nᵢ × (p_tip − pᵢ) q̇ᵢ
> ⇒ Jv[:, i] = nᵢ × (p_tip − pᵢ)        Jw[:, i] = nᵢ
> all joints add:   v = Σ Jv[:,i] q̇ᵢ = Jv q̇,     ω = Jw q̇          (3×10 each)
> ```

---

## 6. The hand Jacobian: grip point and floating base

*Real code, explained line by line: §27.5.*

`G1.hand(s)` in `ik.py` turns the chain's palm data into the grip point's
world position and a 6×23 world Jacobian.

**Step 1: palm → grip point.** The bar doesn't pass through the palm
origin, it passes through `GRIP[s]` (palm frame). In the pelvis frame the
offset is `r = R · GRIP[s]`. A point fixed in a rotating body moves at
`v + ω × r`, which gives `Jv_grip = Jv − crossmat(r) @ Jw`; `Jw` is
unchanged (the hand rotates as one body). On the board:

> [!IMPORTANT]
> **✏️ DERIVATION D7: Shifting the Jacobian to the grip point** · [in DERIVATIONS.md](DERIVATIONS.md#d7-shifting-the-jacobian-to-the-grip-point)
>
> **Result:** `Jv_grip = Jv − [r]× Jw`, `Jw` unchanged.
>
> **Study:** 🟦 **Karen**, part (b): forward kinematics and Jacobians
>
> **Class source:** KC §4.2.1 (fixed transform: `v_i = v_(i−1) + ω × (p_i − p_(i−1))`, ω unchanged): the grip point is a fixed transform past the palm.
>
> ```
> r = R · GRIP   (palm origin → grip point, pelvis frame)
> rigid body:   v_grip = v_palm + ω × r
>                      = Jv q̇ + (Jw q̇) × r
>                      = Jv q̇ − r × (Jw q̇)          (a × b = −b × a)
>                      = (Jv − [r]× Jw) q̇           ([r]× b = r × b)
> ⇒ Jv_grip = Jv − [r]× Jw;   Jw unchanged (one rigid body has one ω)
>
>         [  0   −r_z   r_y ]
> [r]× =  [ r_z    0   −r_x ]
>         [−r_y   r_x    0  ]
> ```

**Where `GRIP = (0.062, ∓0.038, 0)` comes from** *(worked out by us)*. It's
the point in the palm frame that the closed fingers wrap around. With the
fixed finger angles, forward kinematics through the URDF's finger joints
(the same `T = T · Tshift · Rot(n, q)` product as §5, palm → finger link)
gives where the index, middle and thumb segments sit in the palm frame. The
bar's center is the point that is the same distance (bar radius plus the
finger's half-thickness) from all of them. The y sign flips between hands
because the palm frames are mirror images. Check it visually in RViz: the
bar runs through the middle of the closed fingers.

**Step 2: pelvis frame → world, with the pelvis moving.** The world grip
point is `p = p_c + R_c (p_palm + r)`. Differentiate with the pelvis
moving at (v, ω) and write the result as a matrix (derivation D8 below).

The chain's 10 columns go to `U[name]` for the waist and that arm; the other
arm's columns are zero. This is MKC §3 Step 1 (expand each chain to the
full joint list with zero columns). The pelvis columns are the rigid-body
velocity formula of MKC Step 2, with the pelvis as the moving frame. Making
the pelvis itself an unknown is **ours** (the notes only combine chains
relative to each other).

> [!IMPORTANT]
> **✏️ DERIVATION D8: The floating-base hand Jacobian** · [in DERIVATIONS.md](DERIVATIONS.md#d8-the-floating-base-hand-jacobian)
>
> **Result:** `J_hand = [[I₃, −[p − p_c]×, R_c Jv_grip, 0], [0, I₃, R_c Jw, 0]]`, 6×23; and `J_torso = [I₆ 0]`.
>
> **Study:** 🟦 **Karen**, part (b): forward kinematics and Jacobians
>
> **Class source:** MKC §3 Step 1 (put each chain's Jacobian in its own columns, zeros elsewhere) and Step 2 (differentiate through a rotating frame: `Ṙᵀ` gives the `[p]× Jω` term); IK §6 (`Ṙ = [ω]×R`).
>
> **Ours:** treating the pelvis as 6 extra unknowns (v, ω). In class the base was fixed; the algebra is the same as MKC Step 2.
>
> ```
> MKC Step 1 (full width): each chain's Jacobian goes in its own columns, 0 elsewhere
>    unknowns q̇_c = [v (3), ω (3), waist (3), left arm (7), right arm (7)],   N = 23
>    chain pelvis → waist → left arm → palm fills columns waist + left arm; right arm columns = 0
> MKC Step 2 (a frame that moves): here the moving frame is the pelvis (p_c, R_c) in the world
> p = p_c + R_c p_rel,          p_rel = p_palm + r   (pelvis frame)
> ṗ = ṗ_c + Ṙ_c p_rel + R_c ṗ_rel                          (product rule)
>   = v + [ω]× R_c p_rel + R_c Jv_grip q̇                   (Ṙ_c = [ω]× R_c, IK §6;  D7)
>   = v + ω × (p − p_c) + R_c Jv_grip q̇                    (R_c p_rel = p − p_c)
>   = v − [p − p_c]× ω + R_c Jv_grip q̇                     (a × b = −[b]× a)
> ω_hand = ω + R_c Jw q̇                                    (angular velocities add, KC §4.2.2)
>
>              v       ω              this chain (10)     other arm (7)
> J_hand = [   I₃   −[p − p_c]×        R_c Jv_grip            0  ]    v rows
>          [   0       I₃              R_c Jw                 0  ]    ω rows      → 6 × 23
> compare MKC:  J^v = R_fᵀ(J^v_r − J^v_f) + [p_r − p_f]× J^ω_f   (same [p]× J^ω term, other direction)
> torso task = pelvis (v, ω) = first 6 unknowns   ⇒   J_torso = [I₆ 0]
> ```

**Why the grip Jacobian doesn't lose rank, even with straight arms.** A
straight arm can't move its hand **outward along the arm** (away from the
shoulder); every other direction it can still do. The pelvis columns make up
for that. A pelvis translation `v` moves both hands by the same `v`; a
pelvis rotation `ω` moves them by `ω × (p − p_c)`, which is different for
the left and right hand because they're on opposite sides of the pelvis.
So any combination of "left hand outward" and "right hand outward" can be
produced by some pelvis `(v, ω)`, and the arms do the rest. That's why the
grip rows stay solvable: the rank loss shows up only in `J_t`, where the
torso rows also pin the pelvis (§14.2). It's also why `γ_p` can be small
(§7).

> [!IMPORTANT]
> **✏️ DERIVATION D9: Why the grip Jacobian keeps full rank** · [in DERIVATIONS.md](DERIVATIONS.md#d9-why-the-grip-jacobian-keeps-full-rank)
>
> **Result:** rank J_grip = 10 even with both arms straight, because the pelvis supplies the direction a straight arm loses. The rank loss appears only in J_t.
>
> **Study:** 🟦 **Karen**, part (b): forward kinematics and Jacobians
>
> **Class source:** background only: GI §2.5 (singularity = temporary rank deficiency, huge q̇ nearby), GI §4(c) (γ as small as the singular values may go); HW6 P2 (near-singular 3 DOF).
>
> **Ours:** the whole rank argument.
>
> ```
> straight arm: loses 1 direction, the hand moving outward along the arm (mostly vertical here)
> pelvis (v, ω) moves the hands by:
>    left:   v + ω × (p_L − p_c)
>    right:  v + ω × (p_R − p_c)
>    common part:  v            → any vector
>    difference:   ω × (p_L − p_R),  p_L − p_R ≈ 0.44 ŷ  → any vector ⊥ to the bar (via ω_x, ω_z)
> ⇒ any pair (left outward, right outward) can be made by some (v, ω); the arms do the rest
> ⇒ the 10 grip rows stay independent → rank 10 → small γ_p = 0.02 is safe
> in J_t the torso rows [I₆ 0] also fix (v, ω) → nothing left to cover outward
> ⇒ two rows of J_t nearly dependent → σ_min(J_t) → 0 (one per straight arm)
> ```

---

# Part (c): How we implement the IK (prioritization, weighting, singularities)

## Key questions

Say the **bold sentence** first, then back it up.

### Q7. Which IK, and what equations?

**Velocity IK at 100 Hz: the lecture's `ẋ_r = ẋ_d + λe`, damped inverses,
and the primary/secondary formula used twice.**

```
ẋ_r      = ẋ_d + λ e(t_{k−1})                       every task, λ = 20
J†       = Jᵀ (J Jᵀ + γ² I)⁻¹                        damped inverse
q̇_goal  = λ_s K (q_goal − q)                        joint goal, λ_s = 5
q̇_s     = J_t† ẋ_rt + (I − J_t† J_t) q̇_goal        everything, goal in what's left   (γ_t = 0.05)
q̇_s     ← q̇_s · min(1, v_max / fastest(q̇_s))      speed cap, v_max = 2.5
q̇_c     = J_p† ẋ_rp + (I − J_p† J_p) q̇_s           grip first, q̇_s in its null space (γ_p = 0.02)
if a joint would pass its limit: add a primary row holding it there, solve again (≤ 8 times)
integrate p_c, R_c (exact rotation about ω), q_c;  FK;  store e for next tick
```

The torso error in `ẋ_r` is capped at e_max = 0.10. Startup is
Newton–Raphson: the same step with λ = 1/dt, 300 times, from an arms-up
guess (§8, §12, §13).

✏️ **Board:** D2, D10, D11, D12, D13, D17, D18, D19 (boxes below, or [DERIVATIONS.md](DERIVATIONS.md)).

### Q8. How do you prioritize or weight the tasks?

**Strict priority, not weights: grip (and joint limits) first, torso and
waist second, joint goal last.**

* **Why the grip first:** a hand off the bar means the robot falls; a torso
  a few cm off its path is just a slightly different muscle-up.
* **When everything is reachable** the second line changes nothing: task t
  already contains the grip rows, so `q̇_s` already meets them and
  `q̇_c ≈ q̇_s`.
* **When the torso target is out of reach**, damped least squares would
  split the error between torso and hands. The second line puts the hands
  back, so the torso takes all of it. Without the second line the hands
  slide off when the target is out of reach.
* **Why the grip rows are in task t too:** so the secondary picks a torso
  motion the hands can follow. Without them the torso wandered far off its
  path even in the normal motion.
* **Our first version used equal weights** (one solve): out of reach, the
  hands slid along the bar. That's why we went to priorities.
* **Weights exist only inside the joint goal:** `K` = 3 shoulder roll
  (elbows tucked), 1 shoulder yaw, wrists and waist, 0.1 elbow (bend back,
  but don't fight the press), 0 shoulder pitch (left to the tasks) (§8,
  §9).

✏️ **Board:** D13, D14 (boxes below, or [DERIVATIONS.md](DERIVATIONS.md)).

### Q9. Are the tasks always achievable? How do you handle conflicts?

**No, and on purpose: the sliders make the torso target unreachable.** The
grip always wins and the torso stops at the edge of reach, then recovers
when the target comes back (the next loop is the normal one).
The slider ranges never make the **grip** itself impossible, so the
primary can always be met (§14).

✏️ **Board:** D13 (boxes below, or [DERIVATIONS.md](DERIVATIONS.md)).

### Q10. What singularities, and how do you handle them? Why damped?

**A straight arm: no joint can move the hand farther from the shoulder.**
The smallest σ of `J_t` gets small near the default hang and goes to 0
past it. Seven pieces handle it:

| Piece | From | What we saw without it |
|---|---|---|
| damped inverse | class (GI §1.5, Set 7 3(b)) | joints chatter every tick at straight arms |
| primary/secondary, grip first | class (GI §3) | hands slide off the bar out of reach |
| bent-elbow joint goal | class (Set 7 3(c)) | elbow stays at the lock, never returns to normal |
| elbow lock at 1.30 rad | ours | elbow goes past straight; without the goal too, bent backwards at the URDF's 2.09 |
| torso error cap | ours | far out of reach, the waist folds to its limit |
| speed cap | ours | far out of reach, the joints spin very fast |
| slider rate limit | ours | a slider jump throws the hands off the bar |

The class never had a target that *stays* out of reach, which is why we
added the last four (§14.3).

**"Why a damped inverse at all?"** Our motion *lives* at the singularity
(straight-arm hang and support by design, and the sliders go past them). A
pseudo-inverse's gain 1/σ blows up exactly there; the damped gain
σ/(σ² + γ²) is at most 1/(2γ) and goes to 0 in a direction that can't be
reached, so the solver gives up smoothly instead of exploding. Cost: a
little tracking error, which we put on the torso (§7.1).

✏️ **Board:** D9, D11, D16, D17 (boxes below, or [DERIVATIONS.md](DERIVATIONS.md)).

### Q12. Is there anything it can't handle?

**Within what the sliders can ask for, no: every slider range keeps both
grips reachable, so the grip (the primary) can always be met and the torso
is the only thing that gives way.** The one thing this structure can't
handle is a grip target the arms can't reach at all, for example two bars
farther apart than the arms can span. Then the primary itself is
impossible and nothing below it can absorb the error, so the hands would
come off the bar. We chose the slider ranges so that can't happen.
Outside the IK, be upfront about what isn't modeled: forces and torques
(could the G1's shoulders actually lift it?), dynamics and swinging,
collisions with the bar, and finger contact. Also, the startup guess picks
which solution branch it uses (which way the elbows and palms face) (§13,
§14).

---

## 7. The damped inverse

GI §1.5 (`J_Dinv`), written `J†` here and `dinv()` in `ik.py`:

```python
def dinv(J, gamma):
    return J.T @ np.linalg.inv(J @ J.T + gamma**2 * np.eye(len(J)))
```

**What it minimizes** (GI §2.5): `‖J q̇ − ẋ‖² + γ²‖q̇‖²`. With γ = 0 it's the
pseudo-inverse: the smallest `q̇` that meets (or best fits) the task.

> [!IMPORTANT]
> **✏️ DERIVATION D10: The damped inverse from least squares** · [in DERIVATIONS.md](DERIVATIONS.md#d10-the-damped-inverse-from-least-squares)
>
> **Result:** `J† = Jᵀ (J Jᵀ + γ² I)⁻¹` minimizes `‖J q̇ − ẋ‖² + γ² ‖q̇‖²`: the left inverse of the task with extra rows `γI q̇ → 0`.
>
> **Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)
>
> **Class source:** GI §2.5 (cost `½‖v − Jq̇‖² + ½γ²‖q̇‖²` = extra rows `[J; γI]`, left inverse, reproduced below), GI §1.5 (both forms equal: multiply out), GI §1.2–1.3 (left/right inverse); HW6 P2(c) (γ = 0.01, 0.1); Set 7 P3(b) (γ = 0.05); Practice Quiz 2 P4.
>
> ```
> GI §2.5:   q̇ = argmin  ½‖ẋ − J q̇‖² + ½γ²‖q̇‖²
> same as extra task rows:   [ J  ] q̇ → [ ẋ ]          ‖[J; γI] q̇ − [ẋ; 0]‖² = ‖Jq̇ − ẋ‖² + γ²‖q̇‖²
>                            [ γI ]      [ 0 ]          A = [J; γI] is (M+N)×N: tall, always full column rank
> left inverse (GI §1.3):    q̇ = (AᵀA)⁻¹ Aᵀ b
>       AᵀA = JᵀJ + γ²I,      Aᵀb = Jᵀẋ + γI·0 = Jᵀẋ
>       q̇ = (JᵀJ + γ²I)⁻¹ Jᵀ ẋ                       (23×23 inverse)
> (same by calculus:  ∂/∂q̇ = −Jᵀ(ẋ − Jq̇) + γ²q̇ = 0)
> GI §1.5, multiply out:   Jᵀ (J Jᵀ + γ² I) = JᵀJJᵀ + γ²Jᵀ = (Jᵀ J + γ² I) Jᵀ
>              ⇒   (Jᵀ J + γ² I)⁻¹ Jᵀ = Jᵀ (J Jᵀ + γ² I)⁻¹
>                  q̇ = Jᵀ (J Jᵀ + γ² I)⁻¹ ẋ = J† ẋ            (19×19 inverse: the code's dinv)
> γ = 0:  J⁺ = Jᵀ (J Jᵀ)⁻¹, the right inverse (GI §1.2); J Jᵀ singular at a singularity → fails
> γ > 0:  eigenvalues of J Jᵀ + γ² I are σ² + γ² ≥ γ² > 0 → always invertible
> ```

**In SVD terms** (GI §1.6), each gain 1/σ becomes

```
σ / (σ² + γ²)   ≈ 1/σ      when σ ≫ γ    (healthy direction: almost exact)
                = 1/(2γ)   at σ = γ      (largest possible gain)
                ≈ σ/γ² → 0 as σ → 0      (singular direction: the solver gives up)
```

| Inverse | γ | Max gain 1/(2γ) *(hand calc, ✏️ D11)* | Why |
|---|---|---|---|
| `J_p†` (grip + limit rows) | γ_p = 0.02 (ours) | 25 | `J_grip` doesn't lose rank (the pelvis covers what a straight arm can't, §6), so small γ keeps the grip nearly exact |
| `J_t†` (task t) | γ_t = 0.05 (Set 7 3(b)) | 10 | the straight-arm singularity lives in `J_t` (§14) |

> [!IMPORTANT]
> **✏️ DERIVATION D11: The damped gain in SVD terms and its maximum** · [in DERIVATIONS.md](DERIVATIONS.md#d11-the-damped-gain-in-svd-terms-and-its-maximum)
>
> **Result:** each direction's gain `1/σ` becomes `σ/(σ² + γ²)`: ≈ 1/σ when σ ≫ γ, → 0 as σ → 0, at most `1/(2γ)` at σ = γ (25 for γ_p, 10 for γ_t).
>
> **Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)
>
> **Class source:** GI §1.6 (SVD; damped `sᵢ/(sᵢ² + γ²)`; explicit blending), GI §4(c) (choosing γ); HW6 P2(c)–(e) (this exact formula, γ = 0.01 vs 0.1); Quiz 2 P3 (achieved velocity `s²/(s² + γ²)`).
>
> **Ours:** the maximum 1/(2γ) (one derivative).
>
> ```
> J = U Σ Vᵀ                    (U, V orthogonal;  Σ = diag(σ))
> J Jᵀ + γ² I = U Σ² Uᵀ + γ² U Uᵀ = U (Σ² + γ² I) Uᵀ
> J† = V Σ Uᵀ · U (Σ² + γ² I)⁻¹ Uᵀ = V diag( σ / (σ² + γ²) ) Uᵀ
> compare J⁺ = V diag(1/σ) Uᵀ
>
> g(σ) = σ / (σ² + γ²)
>    σ ≫ γ:   ≈ σ/σ² = 1/σ          (nearly exact)
>    σ → 0:   ≈ σ/γ² → 0            (gives up that direction)
> max:   g'(σ) = (σ² + γ² − 2σ²) / (σ² + γ²)² = 0   ⇒   σ = γ
>        g(γ) = γ / (2γ²) = 1/(2γ)
>        vs undamped 1/σ = 1/γ there  →  exactly half: γ is the σ where damping takes over
> numbers:   γ_p = 0.02 → 1/0.04 = 25        γ_t = 0.05 → 1/0.10 = 10
> ```

**The trade-off** (GI §4(c)): damping costs accuracy always, and buys
bounded speeds near singularities. Set 7 3(b) showed γ = 0.01 oscillating
and γ = 1.0 lagging; 0.05 was the middle. In our normal muscle-up the arms
are nearly straight at the hang, so one σ of `J_t` is already small there,
comparable to γ_t. That's why the torso lags its target slightly at the
bottom of the hang: the damping gives up a little tracking to keep the
joints smooth (§21.1).

### 7.1 Why a damped inverse, and not something else

**Short answer: our task *lives* at the singularity. The hang and the
support are straight-arm poses by design, and the sliders ask for more than
straight arms can give. The damped inverse is the one inverse from class
that stays bounded and smooth there.**

1. **A plain inverse `J⁻¹` doesn't exist.** `J_t` is 19×23 and `J_p` is
   10×23: more unknowns than rows. We need a generalized inverse (GI §1).
2. **The pseudo-inverse blows up exactly where we operate.** `J⁺` has gain
   `1/σ` in each direction. With straight arms the smallest σ of `J_t`
   goes to 0, so `1/σ → ∞`: to fix even a tiny torso error along the
   unreachable direction it asks for enormous joint speeds. That's Set 7
   3(a)'s velocity spike. Worse, a pseudo-inverse has no notion of
   "can't": when the target is out of reach there is no exact solution,
   and it keeps pushing.
3. **The damped inverse turns "impossible" into "give up gracefully".** It
   minimizes `‖J q̇ − ẋ_r‖² + γ²‖q̇‖²` (GI §2.5): fit the task, but pay for
   speed. Per direction the gain becomes `σ/(σ² + γ²)`:
   * healthy directions (σ ≫ γ): about `1/σ`, essentially exact;
   * near singular (σ → 0): goes to 0, so the solver stops trying in that
     direction instead of exploding;
   * never more than `1/(2γ)`: 10 for γ_t = 0.05 *(hand calc, ✏️ D11: the
     derivative of σ/(σ² + γ²) is zero at σ = γ, giving γ/(2γ²) = 1/(2γ))*.

   So when the pelvis is commanded too low, the damped secondary simply
   doesn't move the pelvis farther in the direction it can't go, and the
   primary correction (§8) makes sure that whatever error is left lands
   on the torso, not the hands.
4. **It's smooth.** The gain changes continuously as σ passes through γ.
   The alternative of throwing away small singular values (a truncated
   pseudo-inverse, "if σ < threshold, set the gain to 0") switches
   abruptly when σ crosses the threshold, which jerks the joints. Our
   arms go into and out of straight every loop, so smoothness matters.
5. **Avoiding the singularity isn't an option.** In other projects you can
   plan the motion to stay away from singular poses. A muscle-up starts
   and ends with straight arms, and showing what happens past reach is the
   point of the sliders.

You can see point 2 directly: `before_no_damping.png` (§14.7) is a run
with γ ≈ 0, and the shoulder velocity chatters every tick once the arms
are straight.

**What it costs, and how we limit the cost.**

* A small tracking error everywhere, largest near straight arms (the
  slight torso lag at the hang). We accept it: the torso is the task we're
  willing to give on.
* The null-space projector `I − J†J` is only approximately a projector, so
  a little of the joint goal leaks into the tasks; the `λe` feedback pulls
  it back.
* That's why we use **two** γ: γ_t = 0.05 on task t (where the
  singularity is) and a small γ_p = 0.02 on the grip, which never loses
  rank (§6), so the grip stays nearly exact.
* Bigger γ would calm things even more but lags every motion, so we kept
  Set 7's 0.05 and added the caps (§11), which only act out of reach.

---

## 8. Primary and secondary: why the hands win

### 8.1 The lecture's formula

GI §3: a primary task `(J_p, ẋ_p)` and any secondary joint velocity:

```
q̇ = J_p† ẋ_p + (I − J_p† J_p) q̇_secondary
```

* `J_p† ẋ_p`: the smallest joint velocity that does the primary task.
* `I − J_p† J_p`: the **null-space projector**. It keeps only the part of
  `q̇_secondary` that leaves the primary alone (`J_p (I − J_p† J_p) ≈ 0`).

> [!IMPORTANT]
> **✏️ DERIVATION D12: The null-space projector** · [in DERIVATIONS.md](DERIVATIONS.md#d12-the-null-space-projector)
>
> **Result:** `J (I − J⁺J) = 0`, so the secondary can't disturb the task; `I − J_t†J_t` keeps 23 − 19 = 4 directions.
>
> **Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)
>
> **Class source:** GI §1.4 (`J J⁺ J = J`), GI §3 (`q̇ = J†v + (I − J†J) q̇_sec`; with J⁺ the achieved task velocity is independent of the secondary; damped blends); Set 7 P2(c) (joint centering in the null space).
>
> ```
> pseudo-inverse property:   J J⁺ J = J        (from SVD: U Σ (1/Σ) Σ Vᵀ = U Σ Vᵀ)
> J (I − J⁺ J) q̇_s = (J − J J⁺ J) q̇_s = (J − J) q̇_s = 0
> ⇒ whatever q̇_s is, the projected part changes none of the task rows
> damped:   J J† = U diag( σ²/(σ² + γ²) ) Uᵀ ≈ I   when σ ≫ γ   ⇒   J (I − J† J) ≈ 0
> size:     null space dimension = N − rank = 23 − 19 = 4 = trace(I − J⁺J)
> ```

### 8.2 Our two lines (`G1.solve()`)

```
q̇_s = J_t† ẋ_rt + (I − J_t† J_t) q̇_goal          secondary: all 19+ rows, joint goal in what's left
q̇_s ← q̇_s · min(1, vmax / fastest(q̇_s))          speed cap (§11)
q̇_c = J_p† ẋ_rp + (I − J_p† J_p) q̇_s              primary: the grip, q̇_s in its null space
```

```python
Jtinv = dinv(Jt, self.gammat)
qsdot = Jtinv @ xrt + (np.eye(N) - Jtinv @ Jt) @ qgdot
...                                                   # speed cap
Jpinv = dinv(Jp, self.gamma)
return Jpinv @ xrp + (np.eye(N) - Jpinv @ Jp) @ qsdot
```

Both lines are the same GI §3 formula. The first uses task t as its
"primary" and the joint goal (GI §3.3) as its secondary. The second uses the
grip (+ limits) as the primary and `q̇_s` as the secondary. Nesting the
formula twice is ours. We call the second line the **primary correction**:
it keeps whatever of `q̇_s` doesn't disturb the grip, and replaces the rest
with what the grip needs.

### 8.3 Why it works

* **Everything reachable** (the normal motion): task t contains the grip
  rows, so `q̇_s` already meets them (`J_p q̇_s ≈ ẋ_rp`). Then
  `J_p† ẋ_rp ≈ J_p† J_p q̇_s`, the two terms that differ from `q̇_s` cancel,
  and `q̇_c ≈ q̇_s`. The IK is just "meet all rows, joint goal in the rest".
* **Torso out of reach:** `J_t` asks for the impossible (hands on the bar
  *and* the pelvis lower than the arms reach). Damped least squares trades
  the rows off, so `q̇_s` alone would let the hands drift. The primary line
  removes that drift: multiply it by `J_p`,
  ```
  J_p q̇_c = J_p J_p† ẋ_rp + (J_p − J_p J_p† J_p) q̇_s ≈ ẋ_rp + 0        (J_p J_p† ≈ I since γ_p is small)
  ```
  The grip is met every tick and the shortfall lands on the torso. In RViz
  with the hang slider pulled well below reach, the hands stay on the bar
  and the pelvis just stops. **Without the correction** (one damped solve)
  the hands slide off their spots on the bar (`before_no_primary.png`,
  §14.7).

> [!IMPORTANT]
> **✏️ DERIVATION D13: The primary correction holds the grip** · [in DERIVATIONS.md](DERIVATIONS.md#d13-the-primary-correction-holds-the-grip)
>
> **Result:** `q̇_c = J_p† ẋ_rp + (I − J_p† J_p) q̇_s` meets the grip (`J_p q̇_c ≈ ẋ_rp`) whatever q̇_s is, and equals q̇_s when everything is reachable.
>
> **Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)
>
> **Class source:** GI §3 (same formula, achieved `J_p q̇ = J_p J_p⁺ v_p`); Set 7 P2(b) (extra primary rows) and P3(c).
>
> **Ours:** nesting it twice: the full task-t solution becomes the secondary of a grip-only primary.
>
> ```
> (1) multiply by J_p:
>     J_p q̇_c = J_p J_p† ẋ_rp + (J_p − J_p J_p† J_p) q̇_s
>             ≈ ẋ_rp + (J_p − J_p) q̇_s = ẋ_rp            (J_p J_p† ≈ I: γ_p small, rank 10 by D9)
>     → grip met every tick; any shortfall lands on the torso
>
> (2) reachable: q̇_s already meets the grip rows (they're in task t): J_p q̇_s = ẋ_rp
>     q̇_c = J_p† (J_p q̇_s) + q̇_s − J_p† J_p q̇_s = q̇_s
>     → the correction changes nothing in the normal motion
> ```

### 8.4 Why the grip rows are also in task t

With only the torso and waist in task t (GI §3.1's "explicit secondary
motion"), the secondary moves the pelvis without regard for the hands and
the correction undoes most of it, so the torso wanders far from its path
even in the normal muscle-up. With the grip stacked in, the secondary finds a pelvis
motion the hands can follow.

### 8.5 Why the waist rows

The plain damped inverse uses the waist as freely as any arm joint.
Without the rows the waist pitch rides all the way to its limit (±0.52 in
the URDF) in the normal muscle-up: the body folds at the waist. The rows `q̇_waist = λ(0 − q_waist)` are Set 7 2(b)'s extra task
row. They're in task t, not the primary, so the waist still bends a little
when the grip needs it.

### 8.6 Why the grip goes first

A hand off the bar is physically impossible (the robot falls); a pelvis a
few cm off its spline is just a slightly different muscle-up. Joint limits
go with the grip for the same reason: a joint can't pass its stop. There is
no force or contact model: "hands on the bar" means the grip error is small.

### 8.7 How we got here: the hands used to slip

The grip wasn't always primary. Our records of the earlier versions are in
`archive/` (the update 1 and update 2 READMEs).

1. **Update 1: one equal-weight solve.** All task rows (both grips and the
   pelvis) went into a single damped least-squares solve. Least squares
   minimizes the *total* squared error, so when the pelvis target couldn't
   be reached the error was split evenly between the pelvis and the hands:
   the hands **slid off their spots on the bar**, more the farther out of
   reach the target was.
2. **Update 2: grip first.** We made the grip priority 1, the pelvis
   priority 2 and posture priority 3, so the pelvis works only in what the
   grip leaves free. The hands stopped sliding. That version used a
   weighted pseudo-inverse and three priority levels, which weren't taught
   in class.
3. **Final: the lecture's primary + secondary.** The same idea, written
   with GI §3 as taught: the grip (plus joint limits) is the primary task,
   and everything else, including the torso, lives in its null space
   (§8.2).

---

## 9. The joint goal and the 7th DOF

### 9.1 The goal

GI §3.3: `q̇_goal = λ_s (q_goal − q)`, λ_s = 5 /s (Set 7), times a per-joint
multiple `kgoal`. It's projected through `I − J_t† J_t`, so it only picks
among motions that leave the grip, torso and waist alone. The pelvis part
of `q̇_goal` is 0 (the pelvis is fully in task t).

| Joint | `q_goal` | × λ_s | Why |
|---|---|---|---|
| **shoulder roll** | **±0.20** (`TUCK`) | 3 (`KROLL`) | picks the elbow's place on its swivel circle: elbows in |
| shoulder yaw | 0 | 1 (`KYAW`) | stops the upper arm twisting |
| **elbow** | **0** (bent 90°, `ELBOW_BENT`) | 0.1 (`KELBOW`) | bends the arm again after it was straight (Set 7 3(c)) |
| shoulder pitch | — | 0 | left entirely to the tasks |
| wrist roll, pitch, yaw | ±1.2, −0.45, 0 | 1 | where they sit in a clean muscle-up, so the forearm doesn't unwind |
| waist | 0 | 1 | also held by its rows |

`joint_goal(roll_left, roll_right)` in `robot.py` builds the 29-long
`q_goal`; the scenario calls it every tick with the shoulder-roll goal from
the waypoints (`sl`, `sr`, held at `TUCK` in both cases).

**Why gain 0.1 on the elbow:** strong enough to bend the arm back after it
was straight, weak enough not to fight the torso at the top press.

> [!IMPORTANT]
> **✏️ DERIVATION D14: Joint goal time constants** · [in DERIVATIONS.md](DERIVATIONS.md#d14-joint-goal-time-constants)
>
> **Result:** each joint relaxes to its goal with τᵢ = 1/(λ_s Kᵢ): roll 67 ms, yaw/wrists/waist 200 ms, elbow 2 s.
>
> **Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)
>
> **Class source:** GI §3.3 (`q̇_sec = λ_s (q_goal − q)`), GI §3.1 (λ_s sets the convergence speed); Set 7 P2(c) (λ = 5 joint centering) and P3(c) (elbow-only goal, λ_s = 5); per-joint weights like W in HW6 P1 / Quiz 2 P4; τ = 1/λ as in IK §3.2.
>
> **Ours:** the per-joint K values.
>
> ```
> q̇ᵢ = λ_s Kᵢ (q_goal,i − qᵢ)       (if nothing else acted on the joint)
> ⇒  (q_goal − q)˙ = −λ_s Kᵢ (q_goal − q)   ⇒   decays as e^(−λ_s Kᵢ t),   τᵢ = 1/(λ_s Kᵢ)
> λ_s = 5 /s:
>    shoulder roll   K = 3    → τ = 1/15  ≈ 67 ms     (elbows tucked firmly)
>    yaw, wrists,    K = 1    → τ = 1/5   = 200 ms
>    waist
>    elbow           K = 0.1  → τ = 1/0.5 = 2 s       (slow: bends back, doesn't fight the press)
>    shoulder pitch  K = 0    → no pull                (left to the tasks)
> (it's projected by I − J_t†J_t, D12, so only the part that leaves the tasks alone acts)
> ```

### 9.2 The 7th DOF

With the shoulder and the whole hand pose fixed, a 7-joint arm has one
motion left: the **elbow swivel**, the elbow circling the shoulder–wrist
line while the hand stays still. Elbows in = tucked, out = winged.
(Our grip fixes 5 of the hand's 6, so each arm has 2 spare: the swivel and
the roll about the bar.)

We drive it with the **shoulder-roll goal**. The projection
`I − J_t† J_t` keeps only the part of that pull that doesn't disturb the
hands or torso, which is the swivel. It's Set 7 3(c)'s secondary joint
task applied to the shoulder.

* The swivel circle's radius shrinks as the arm straightens; at full
  extension it's zero and the 7th DOF is gone. That's one more way to see
  the straight-arm singularity (§14).
* With a damped inverse the null space is only approximately a null space,
  so a little of the goal leaks into the tasks, and the feedback pulls it
  back.

---

## 10. Joint limits and the elbow lock

### 10.1 Limits as primary rows

In `step()`: solve; predict `q + dt·q̇_c`; for every joint that would land
past a limit add a row `e_iᵀ` (its row of `I_N`) to the **primary** with
`ẋ_r = (limit − q_i)/dt`; solve again (at most 8 times). After each solve
the locked joints' rates are written in directly, because the damped solve
meets a row only approximately.

* It's Set 7 2(b)'s extra task row, with the row picking one joint. Putting
  it in the primary and the re-solve loop are ours.
* In the primary, it ranks with the grip: the joint lands exactly on its
  limit and the torso works around it.
* Each tick starts with no lock rows, so a joint leaves its limit as soon
  as nothing pushes it there.
* Because the locked rate is written in as exactly `(limit − q_i)/dt`, the
  joint lands on its limit, not past it.
* The legs are in no task and stay at 0, so they need no limit handling.

> [!IMPORTANT]
> **✏️ DERIVATION D15: The joint-limit row** · [in DERIVATIONS.md](DERIVATIONS.md#d15-the-joint-limit-row)
>
> **Result:** a locked joint gets the row `eᵢᵀ q̇ = (limit − qᵢ)/dt`, which lands it exactly on the limit.
>
> **Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)
>
> **Class source:** Set 7 P2(b) (add a joint as an extra primary task row, `ẋ_r = −λ x₇`); IK §3.2 (`q_k = q_(k−1) + dt q̇`).
>
> **Ours:** rate `(limit − q)/dt`, i.e. λ = 1/dt so it lands in one tick (same idea as D19).
>
> ```
> predict:     qᵢ⁺ = qᵢ + dt q̇ᵢ          lock joint i if qᵢ⁺ > q_hi or qᵢ⁺ < q_lo
> want:        qᵢ + dt · rate = limit    ⇒    rate = (limit − qᵢ) / dt
> row:         eᵢᵀ q̇ = rate,   eᵢᵀ = row i of I₂₃ (picks joint i's column)
> example:     elbow at 1.295, lock 1.30:   rate = 0.005 / 0.01 = 0.5 rad/s → lands on 1.30
> ```

### 10.2 The elbow lock: 1.30 instead of 2.09

`ELBOW_LOCK = 1.30` in `robot.py` replaces the URDF's upper elbow limit.
The elbow is 0 when bent 90° and **1.45 when straight**; the URDF allows
2.09, which bends the arm backwards. Exactly at 1.45 the elbow no longer
changes the reach (its column of `J_t` loses its effect), so an arm stopped
there can get stuck. Ours, not from class.

**How much reach 1.30 gives up** *(hand calc, ✏️ D16)*. Shoulder to wrist, with
upper arm `a`, forearm `b` and a bend `φ` away from straight (law of
cosines, D16 below). So the arm keeps at least 99.7 % of its full reach: it still looks
straight.

> [!IMPORTANT]
> **✏️ DERIVATION D16: Elbow lock reach: law of cosines** · [in DERIVATIONS.md](DERIVATIONS.md#d16-elbow-lock-reach-law-of-cosines)
>
> **Result:** locking at 1.30 instead of straight (1.45) keeps ≥ `cos(0.075)` ≈ 99.7 % of the arm's reach.
>
> **Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)
>
> **Class source:** law of cosines, as in Set 7 P3's start pose (`acos((0.7 − 0.15)/(2·0.4))`) and the 3 DOF / planar IK of HW4 P1–P2 and Quiz 1 P4.
>
> **Ours:** the reach-ratio bound.
>
> ```
> upper arm a, forearm b, bend φ away from straight  →  inside angle at the elbow = π − φ
> d² = a² + b² − 2ab cos(π − φ) = a² + b² + 2ab cos φ          (cos(π − φ) = −cos φ)
> straight:  d(0) = a + b
> a = b:     d² = 2a² (1 + cos φ) = 4a² cos²(φ/2)              (1 + cos φ = 2 cos²(φ/2))
>            d / d(0) = 2a cos(φ/2) / 2a = cos(φ/2)
> a = b is the worst case:
>            (d / d(0))² = [(a + b)² − 2ab(1 − cos φ)] / (a + b)²  = 1 − [2ab/(a + b)²](1 − cos φ)
>            2ab/(a + b)² ≤ ½                                  ((a − b)² ≥ 0), equality at a = b
> numbers:   φ = 1.45 − 1.30 = 0.15 rad
>            cos(0.075) ≈ 1 − 0.075²/2 = 1 − 0.0028 = 0.997   →  ≥ 99.7 % of full reach
> ```

**What each part does** (seen in RViz with the pelvis held too low, then
the sliders reset):

| | Elbow while too low | After the reset |
|---|---|---|
| lock + bend goal (ours) | stops at 1.30 | back to the normal muscle-up |
| no lock, bend goal on | goes almost straight | still recovers |
| lock, no bend goal | stops at 1.30 | **stays at 1.30**: never returns to normal |
| neither | runs to **2.09** (bent backwards, `before_no_elbow_lock.png`) | stays there |

So the **bend goal** is what brings the arm back; the lock keeps the arm
from going straight or backwards on the way (a safety margin).

---

## 11. The two caps

The lecture's `ẋ_r = ẋ_d + λe` assumes the target can be reached. When it
can't:

1. **`λe` grows without bound.** Command the hang at −1.5 and the pelvis
   stops at about −0.78, so the error is 0.72 m and `λe` asks for
   `20 × 0.72 ≈ 14 m/s` *(hand calc, ✏️ D17)*.
2. **Near the singularity a step can be big.** The secondary can still ask
   for several rad/s; in one 10 ms step that's far enough that the
   linearization no longer holds, and the correction can't fully undo what
   the step did to the hands.

**Neither cap is from class; we added both.** The homework never had a
target that stays out of reach. Both sit above anything the normal
muscle-up needs, so **neither acts during the normal motion**.

### 11.1 Torso error cap, `emax = 0.10` (m and rad)

```python
et = [v * min(1, emax / |v|)  for v in (e_torso[0:3], e_torso[3:6])]   # position and rotation separately
```

The torso feedback is at most `λ · emax = 2 m/s` (and 2 rad/s) *(hand
calc)*, however far the target is. The true error is still what's reported.

**Why 0.10** (guess and check, §15.1): with every slider at its extreme,
larger caps made the torso oscillate back and forth at the edge of reach;
0.10 stayed calm. Smaller caps also work but make the torso slower to
catch up when the target comes back. The normal muscle-up's torso error is
far below 0.10 (you can't see a gap between commanded and actual pelvis in
`plot_muscleup.png` except a little at the hang), so the cap never touches
the normal motion. 2 m/s of feedback is about 7× the fastest spline speed
(0.30 m/s, §19.4), so the torso still catches up fast *(hand calc, ✏️ D17:
2 / 0.30 ≈ 7)*.

**Without any cap**, far out of reach, the waist folds to its limit and
the joints spin up (`before_no_caps.png`, §14.7).

### 11.2 Speed cap, `vmax = 2.5` (rad/s for joints; m/s and rad/s for the pelvis)

```python
fast = max(max |joint rates in qsdot|, |v|, |ω|)
if fast > vmax:
    qsdot = qsdot * vmax / fast         # scale the whole vector, keep its direction
```

* Applied to `q̇_s`, **before** the primary correction, so the grip can
  still get what it needs. That's why a joint can briefly go a bit past
  2.5 (the typewriter plot at 0.40 shows about 3 rad/s): the extra is the
  grip being held.
* **Scale, don't clip:** scaling keeps the direction, so the rows are met
  in the same proportions, just slower. Clipping single joints would change
  the direction and break the rows.

**Why 2.5** (guess and check): just above the fastest joint speed in the
normal muscle-up (the elbow, about 2.3 rad/s, readable off
`plot_muscleup.png`), so the cap never acts during the normal motion.
Lower values visibly slowed the press: the torso fell behind its path.
Out of reach it keeps the secondary's request small enough that one
10 ms step stays in the range where the linearization holds.

> [!IMPORTANT]
> **✏️ DERIVATION D17: The two caps** · [in DERIVATIONS.md](DERIVATIONS.md#d17-the-two-caps)
>
> **Result:** uncapped feedback would ask 14 m/s; the cap limits it to `λ e_max = 2 m/s` (≈ 7× the fastest spline speed); scaling q̇_s keeps its direction.
>
> **Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)
>
> **Class source:** motivation only: GI §2.5 (near a singularity the speeds are "not achievable"), GI §4(c); joint-speed scaling in HW6 P1 (`ν = q̇ / q̇_max`).
>
> **Ours:** both caps.
>
> ```
> why: hang at −1.5, pelvis stuck at −0.78  →  e = 1.5 − 0.78 = 0.72 m
>      λ e = 20 × 0.72 = 14.4 m/s                     (grows without bound)
>
> error cap:   e ← e · min(1, e_max / |e|)             (same direction, |e| ≤ e_max)
>              (position and rotation separately)
>              max feedback = λ e_max = 20 × 0.10 = 2 m/s (and 2 rad/s)
>              vs fastest spline speed 0.30 m/s (D23):  2 / 0.30 ≈ 7×
>
> speed cap:   s = min(1, v_max / fastest(q̇_s)),    q̇_s ← s q̇_s
>              J (s q̇_s) = s (J q̇_s)   → every row scaled by the same s
>              → same direction, same proportions, just slower
>              (clipping one joint changes the direction → rows no longer met in proportion)
>              v_max = 2.5 > 2.3 (fastest normal joint, the elbow) → never acts normally
> ```

### 11.3 The two together

They back each other up: with the hang commanded very far below reach,
removing either one alone still mostly behaves, but removing **both**
fails completely: the joints thrash, the pelvis jumps, the hands come off
the bar and the arms end in a wrong pose that never recovers
(`before_no_caps.png`).

### 11.4 Why not just more damping?

Damping acts on every motion, all the time. When we tried bigger γ_t
(0.1, 0.2) the out-of-reach cases calmed down, but the torso visibly lagged
its path in the **normal** muscle-up too. The caps only act when something
is out of reach, so we keep Set 7's 0.05 and let the caps handle the rest.

---

## 12. One IK step, line by line

*Real code, explained line by line: §27.7–27.10.*

`G1.step(tg)` in `ik.py`, slightly simplified:

```python
lam = lam or self.lam                                 # 20, or 1/dt during Newton–Raphson

# primary: grip rows, Jacobian from fkin() and error stored last tick
Jgrip = [Jh[0:3]; PERP @ Jh[3:6]]  per hand           # 10 x 23
xrgrip = [vhand; 0; 0] per hand + lam * err["grip"]   # IK 3.2

# torso: pelvis position and orientation, error capped
et = cap(err["torso"], emax)                          # §11.1
Jtor = eye(6, N)
xrtor = [vd; wd] + lam * et

# waist straight: 3 extra rows (Set 7 2(b))
Jwst = eye(N)[waist columns]
xrwst = lam * (0 - q_waist)

# joint goal (GI 3.3), upper body only
qgdot = [0]*6 + lams * kgoal * (qgoal - qc)[upper body]

# solve; a joint landing past a limit gets a primary row; solve again (≤ 8 times)
lock = {}
repeat:
    Jp, xrp = [Jgrip; Jlim], [xrgrip; lock rates]
    Jt, xrt = [Jp; Jtor; Jwst], [xrp; xrtor; xrwst]
    qcdot = solve(Jp, xrp, Jt, xrt, qgdot)            # §8.2
    qcdot[locked] = lock rates
    new joints past a limit → add to lock, else stop

# 35-long qdot: [v, w, 29 joints], legs 0
# integrate q_c(t_k) = q_c(t_k-1) + dt qcdot
pc += dt * v
Rc = Rotn(w/|w|, |w| dt) @ Rc                         # exact rotation about w
qc += dt * qdot[6:]

# forward kinematics and error for the next tick (IK 5, steps 6–8)
self.fkin();  self.error(tg)
```

**Sizes** (no joint at a limit):

| Quantity | Size |
|---|---|
| `J_grip`, `J_p` | 10×23 |
| `J_t` | 19×23 |
| `J_t†` | 23×19 |
| `I − J_t† J_t` | 23×23, trace ≈ 4 (the 4 spare DOFs) |
| `q̇_c` (solved) | 23 |
| `qdot` (returned, published) | 35 |

**Pelvis rotation update.** ω is constant over the 10 ms step, so rotating
by `|ω| dt` about `ω/|ω|` is the exact integral and keeps `R_c`
orthonormal. `R + dt[ω]×R` would slowly stop being a rotation.

> [!IMPORTANT]
> **✏️ DERIVATION D18: Exact pelvis rotation update** · [in DERIVATIONS.md](DERIVATIONS.md#d18-exact-pelvis-rotation-update)
>
> **Result:** `R_c ← Rot(ω/|ω|, |ω| dt) R_c` is exact for constant ω; the Euler step `R + dt[ω]×R` drifts off a rotation by dt² per step.
>
> **Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)
>
> **Class source:** IK §6 (`Ṙ = [ω]×R`), IK §6.1 (rotation about a constant axis: `R = R₀ Rot(n, α)`, `ω = R₀ n α̇`; a constant ω over dt is exactly this with α = |ω|dt); HW5 P4 (gimbal, `Rotn`).
>
> **Ours:** the Euler-drift check.
>
> ```
> Ṙ = [ω]× R,  ω constant over dt   ⇒   R(t + dt) = e^([ω]× dt) R(t)
> e^([ω]× dt) = Rot(ω̂, |ω| dt)                     (Rodrigues: rotate by angle |ω|dt about ω̂)
> Euler instead:   R⁺ = (I + dt [ω]×) R
>    (I + dt[ω]×)ᵀ (I + dt[ω]×) = (I − dt[ω]×)(I + dt[ω]×)      ([ω]×ᵀ = −[ω]×)
>                               = I − dt² [ω]×²   ≠ I
>    → R⁺ is not orthonormal; the dt² error adds up every tick
> ```

---

## 13. The start: Newton–Raphson

In `G1.__init__`:

1. Put the pelvis exactly on the first target (`p_c = p_d`, `R_c = R_d`).
2. Joints at `q_goal`, then the arms straight up: shoulder pitch −2.8,
   shoulder roll ±0.2, elbow 0.5.
3. Run `step()` 300 times with **λ = 1/dt** and zero desired velocity.

With λ = 1/dt and `ẋ_d = 0`, one step moves `dt · q̇ = dt · J†(e/dt) = J†e`:
IK §1's Newton–Raphson update `q_i = q_{i−1} + c J⁻¹ e` with c = 1, but
damped, and with the caps, joint goal and limit rows still active, for a
fixed 300 iterations instead of "until ‖e‖ < 1e-6". Each iteration removes
most of the remaining error, so 300 is far more than enough for the grips
to land on the bar (the damping stops it short of a perfect 1e-6). The
pelvis is an unknown too, so it moves a little off its target during the
start; the feedback removes that in the first ticks.

> [!IMPORTANT]
> **✏️ DERIVATION D19: Newton-Raphson from the IK step** · [in DERIVATIONS.md](DERIVATIONS.md#d19-newton-raphson-from-the-ik-step)
>
> **Result:** with `ẋ_d = 0` and `λ = 1/dt`, one IK step is `Δq = J† e`, a (damped) Newton–Raphson step.
>
> **Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)
>
> **Class source:** IK §1 (`qᵢ = qᵢ₋₁ + c J⁻¹ e`, c = 1; the initial guess picks the multiplicity), IK §3.2 (velocity IK "subsumes" Newton–Raphson); HW4 P2 (Newton–Raphson, full steps).
>
> ```
> one tick:    Δq = dt q̇ = dt · J† (ẋ_d + λ e)
> startup:     ẋ_d = 0,  λ = 1/dt
>              Δq = dt · J† (e / dt) = J† e
> Newton–Raphson (IK §1):   q_k = q_(k−1) + c J⁻¹ e,   c = 1   ✓   (J⁻¹ → damped J†)
> 300 iterations from the arms-up guess; the guess picks the branch
> ```

**Why the guess matters** (IK §1): Newton–Raphson converges to the solution
nearest the guess, and that branch (which way the elbows point, which way
the palm axis faces) is carried through the whole motion. Arms up with a
slight outward roll puts both on the right branch.

---

## 14. Singularities: out of reach and back

### 14.1 The singularity, physically

An arm is singular when it's **straight**: no joint motion can move the
hand farther from the shoulder. For the G1 the elbow is 0 bent 90° and
1.45 straight. The muscle-up's hang and support use nearly straight arms
on purpose, and the sliders ask for more than straight arms can give.

### 14.2 In our equations

It shows up in `J_t`: with straight arms "hands on the bar" and "pelvis
lower" can't both be met, and two rows become nearly dependent, so a
singular value of `J_t` goes to 0 (one per straight arm). At the default
hang the arms are nearly straight, so those σ are already small; past
reach, with the elbows at the lock, they're smaller still.

What the damping does with it: the gain in that direction is
`σ/(σ² + γ_t²)`, which is at most `1/(2γ_t) = 10` and goes to 0 as σ → 0,
where the undamped `1/σ` would go to infinity (§7.1). `J_grip` doesn't
have this problem because the pelvis columns cover the outward direction
(§6): that's why γ_p can be small.

### 14.3 How we handle it: seven pieces

What we want: hands stay on, torso stops at the edge of reach, no
oscillation, and the arm bends again when the target returns.

| # | Piece | From class? | What we saw without it |
|---|---|---|---|
| 1 | **damped inverse**, γ_t = 0.05, γ_p = 0.02 (§7) | yes: GI §1.5, Set 7 3(b) | joints chatter every tick once the arms are straight (`before_no_damping.png`) |
| 2 | **elbow-bend joint goal**, null space (§9) | yes: Set 7 3(c) | after being straight, the elbow **stays at the lock** and the motion never returns to normal |
| 3 | **primary correction** (§8) | yes: GI §3 | the hands slide off their spots on the bar out of reach (`before_no_primary.png`) |
| 4 | **elbow lock 1.30** as a primary limit row (§10) | ours, built from Set 7 2(b) | the elbow goes almost straight and can get stuck; with 2 also off it ends **bent backwards at 2.09** (`before_no_elbow_lock.png`) |
| 5 | **torso error cap** `emax = 0.10` (§11.1) | ours | far out of reach the waist folds to its limit; larger caps oscillate |
| 6 | **speed cap** `vmax = 2.5` (§11.2) | ours | far out of reach the joints spin very fast |
| 7 | **slider rate limit** 0.3 m/s (§22.3) | ours | a slider jump throws the hands off the bar (`before_no_rate_limit.png`) |

5 + 6 together: without both, far out of reach, the joints thrash and the
arms never recover (`before_no_caps.png`).

**One-sentence version:** three pieces are from class (damping, the
bent-elbow secondary task, primary/secondary); the class never had a target
that stays out of reach, so we added four limits (elbow lock, error cap,
speed cap, slider rate limit), each fixing a failure we saw.

### 14.4 Too low and too high: what you see

Drag the hang slider below −0.78 (or start with `bottom:=-0.95`), or the
support slider above +0.19 (`top:=0.35`):

* **The arms go straight and the elbows stop at the 1.30 lock**, both
  together because the case is symmetric. The terminal prints "arm
  straight (elbow at the lockout): out of reach".
* **The hands stay on the bar.** The primary correction holds them.
* **The pelvis just stops** at about where the arms run out (−0.78 at the
  bottom, +0.19 at the top) instead of following the command lower or
  higher.
* **No chatter.** The damping gives up the unreachable direction smoothly.
* **The size of the impossible request doesn't matter**: −0.95 and −1.20
  look the same, because the error cap limits how hard the feedback pushes
  (§11.1).
* **The waist stays straight** at the top: its rows stop the body folding
  at the waist to gain a few cm.
* With uneven bars, the arm on the higher bar locks first, at the hang,
  and the arm on the lower bar locks in support (§21.2).

**Recovery.** Drag the slider back (or *reset to start*): the torso
catches up within a fraction of a second (the feedback time constant is
`1/λ = 50 ms`, *hand calc, ✏️ D2*), the bend goal bends the arms again, and the
next loop is the normal muscle-up.

### 14.5 Every slider at its limit at once

Bottom −1.20, top +0.60, bar offset +0.40, held, then *reset to start*.
This asks for every singularity at once: both arms straight at the hang,
locked out at the top, the higher-bar arm short at the bottom and the
lower-bar arm at the top. The hands stay on, only the elbows sit at a limit
(the 1.30 lock), and after the reset it is the normal muscle-up again.

Each tick: rate limit (targets move at ≤ 0.3 m/s, rates fed forward) → error
cap → damped secondary gives up the unreachable direction → speed cap →
primary correction holds the hands → elbows stop at 1.30 → the bend goal
brings them back once the target returns.

### 14.6 Past the slider ends

* **Bar offset past ±0.40, amplitude past 0.40:** still handled, but the
  torso is already far short of its target and the joints start to get
  restless; nothing new to see, so the sliders stop there.

### 14.7 Plots from development runs (one piece removed)

These were recorded in RViz with one piece temporarily removed (a
temporary edit on the VM, then restored), on a run that commanded the
pelvis below straight-arm reach. They show what the table in §14.3
describes.
Plots made with `archive/plots/plotbag.py` from a `ros2 bag record` of
`/joint_states /pose /tf`: elbow and shoulder-pitch positions over their
velocities, then commanded vs actual pelvis z.

![before no damping](images/before_no_damping.png)
*No damping (γ ≈ 0): while the arms are straight the shoulder-pitch velocity
chatters ±0.6 rad/s every tick (the solid blue band).*

![before no caps](images/before_no_caps.png)
*No emax and no vmax, target −3.0: once the arms are straight the joints
thrash at up to about 150 rad/s and the pelvis jumps by up to 70 cm; the
arms end in a wrong pose and never recover.*

![before no primary](images/before_no_primary.png)
*No primary correction, target −1.5: the joints look smooth, but the
pelvis goes 6 cm lower than straight arms allow. It can only get there by
pulling the hands off the bar.*

![before no elbow lock](images/before_no_elbow_lock.png)
*No elbow lock and no bend goal: the elbows run to 1.42, then snap to 2.09
(the URDF limit, bent backwards) and stay there.*

![before no rate limit](images/before_no_rate_limit.png)
*No slider rate limit, sliders jumped to their extremes at once (recorded
on an earlier version of the slider window): an 80 rad/s
elbow spike in one tick and a 25 cm pelvis jump, then the shoulders drive
to their limit.*

---

# Part (d): How we tuned the parameters

## Key questions

Say the **bold sentence** first, then back it up.

### Q11. How did you tune the parameters?

**Start from the class values, then guess and check in RViz.** Change a
value, run it with the sliders at their extremes, and watch for three
things: the hands leaving the bar, the torso oscillating or lagging, and
joints chattering (§15).

| Parameter | Value | How we picked it |
|---|---|---|
| λ | 20 /s | hw5/hw6 solutions; 50 ms time constant |
| λ_s | 5 /s | Set 7 |
| γ_t | 0.05 | Set 7 3(b). Without damping the joints chatter at straight arms; bigger values made the torso lag in every motion |
| γ_p | 0.02 | the grip Jacobian doesn't lose rank, so small damping keeps the grip nearly exact |
| e_max | 0.10 | bigger values made the torso oscillate at the edge of reach; 0.10 stayed calm |
| v_max | 2.5 | just above the fastest joint in the normal motion, so it never acts normally; lower values slowed the press |
| elbow lock | 1.30 rad | still looks straight (≥ 99.7 % of reach, law of cosines, §10.2); at 1.45 the elbow can get stuck |
| K elbow | 0.1 | enough to bend the arm back after straight, not enough to fight the press |
| BOTTOM, TOP | −0.78, +0.19 | found with the node: the lowest/highest height where the terminal doesn't say "out of reach" |
| slider rate | 0.3 m/s | the normal motion's own peak pelvis speed |

✏️ **Board:** D2, D11, D16, D17, D24, D25 (boxes below, or [DERIVATIONS.md](DERIVATIONS.md)).

### Q14. Could you have tuned it better than guess and check?

**Yes: measure instead of eyeballing, and set some values from an
equation instead of a guess.** Be upfront that we didn't do this; guess and
check worked because there are few parameters and every failure (hands off
the bar, oscillation, chatter) is obvious in RViz. What we'd do (§15.3):

1. **Turn what we watched into numbers.** Record a `ros2 bag` per setting,
   always with the same slider moves (set from the launch file, not by
   hand), and compute three numbers that match the three things we
   watched: the largest grip error (hands leaving the bar), the torso
   error (lag or oscillation), and the largest change in joint speed from
   one tick to the next (chatter). Then sweep one parameter over a range
   and pick from the plot instead of one guess at a time.
2. **Set some values from equations:**
   * **λ:** each tick the error shrinks by about `(1 − λ dt)`, so
     `λ dt < 1` avoids overshoot, i.e. `λ < 100` at 100 Hz. λ = 20 shrinks
     it 20 % per tick, a 50 ms time constant *(hand calc, ✏️ D2)*.
   * **γ:** the damped gain `σ/(σ² + γ²)` is half the undamped `1/σ` at
     `σ = γ`, so γ is the σ where damping takes over. Log the smallest σ
     of `J_t` while dragging the bottom slider and set γ to its value at
     the elbow lock.
   * **e_max:** `λ e_max` is the largest speed the torso feedback can ask
     for (2 m/s for us). Set it near the normal motion's fastest torso
     speed.
3. **Variable damping** (a standard extension, not something we did):
   γ = 0 when the smallest σ is large, rising as it falls. That removes the
   trade-off we tuned by hand: a bigger γ calms straight arms but makes the
   torso lag everywhere.

✏️ **Board:** D2, D11, D17 (boxes below, or [DERIVATIONS.md](DERIVATIONS.md)).

---

## 15. How we tuned the parameters

### 15.1 How we tuned: guess and check

We started from the class values and only changed what we had to:

| Parameter | Value | Where it came from |
|---|---|---|
| λ | 20 /s | hw5/hw6 solutions (time constant 1/λ = 50 ms) |
| λ_s | 5 /s | Set 7 |
| γ_t | 0.05 | Set 7 3(b) |
| γ_p | 0.02 | ours: small because `J_grip` doesn't lose rank (§6) |
| e_max | 0.10 | guess and check (§11.1) |
| v_max | 2.5 | just above the normal fastest joint (§11.2) |
| K (goal gains) | 3, 1, 0.1, 0 | guess and check (§9.1) |

The loop each time: change one value, launch, drag the sliders to their
extremes and back, and watch for three things, the same three Set 7 asked
about: **the hands leaving the bar**, **the torso oscillating or lagging**,
and **joints chattering or spiking** (also in the `ros2 bag` plots).

### 15.2 Where the slider ranges and defaults come from

**How we found the edge of reach.** Use the node itself: start the
muscle-up with `bottom:=` (or `top:=`) at a few heights, or drag the
slider slowly, and watch the terminal. As soon as the command is past
reach it prints "arm straight (elbow at the lockout): out of reach", and in
RViz the pelvis stops following. The lowest hang (and highest support)
where that message does **not** appear and the elbows aren't at the lock
is the edge of reach: about −0.78 and +0.19. We use those as the defaults,
so the normal motion goes as straight-armed as it can without locking.

| Number | Value | Why |
|---|---|---|
| `BOTTOM`, default hang | −0.78 | the lowest hang still in reach: arms nearly straight, nothing locked (found as above) |
| `TOP`, default support | +0.19 | the highest support still in reach, the same way |
| bottom slider, low end | −1.20 | 42 cm past reach *(hand calc, ✏️ D25: 1.20 − 0.78)*, far enough to show it doesn't matter how far (the error cap, §11.1) |
| bottom slider, high end | −0.50 | a bent-arm hang that stays below PULL (−0.45), so the pull still goes up |
| top slider, low end | −0.05 | a bent-arm support that stays above DIP (−0.15), so the press still goes up |
| top slider, high end | +0.60 | 41 cm past reach, for the same reason as −1.20 |
| `OFFSET_MAX` | ±0.40 | past that the joints get restless and most of the loop is out of reach |
| `WIDTH`, default grip | 0.22 per side (0.44 apart) | a normal muscle-up grip, a bit wider than the shoulders |
| `SIDEWAYS_MAX` | 0.40 | the wrist rolls hit their limits from about 0.20; past 0.40 nothing new to see |
| `RATE` | 0.3 m/s | the muscle-up's own peak pelvis speed (§19.4, §22.3) |
| `ELBOW_LOCK` | 1.30 rad | keeps ≥ 99.7 % of the reach *(hand calc, ✏️ D16, §10.2)* |
| `emax`, `vmax` | 0.10, 2.5 | guess and check, §15.1 |

> [!IMPORTANT]
> **✏️ DERIVATION D25: Geometry and slider-range numbers** · [in DERIVATIONS.md](DERIVATIONS.md#d25-geometry-and-slider-range-numbers)
>
> **Result:** hands 0.44 m apart; the slider ends are 42 cm and 41 cm past reach.
>
> **Study:** 🟧 **Sam**, part (d): tuning
>
> **Class source:** arithmetic on the values in `robot.py` and `scenarios.py`.
>
> **Ours:** all of it.
>
> ```
> hands:          ±0.22 from the middle  →  2 × 0.22 = 0.44 m apart
> pelvis height:  bar 1.6 + (−0.78) = 0.82 m above the floor at the hang
> bottom slider:  1.20 − 0.78 = 0.42 m past reach
> top slider:     0.60 − 0.19 = 0.41 m past reach
> ```

**What tells you it's out of reach** while a demo runs: the terminal
prints "left/right arm straight (elbow at the lockout): out of reach" once
per loop, and in RViz the arms are straight and the torso stops short of
the motion it was doing before. There's no indicator in the window.

**The exact condition:** the message prints when, on some tick, the IK's
solved velocity would carry that arm's elbow past `ELBOW_LOCK = 1.30` rad,
so the joint-limit loop locks it (it's in `lock`). That is, the targets
ask the arm to be straighter than we allow. It prints once per arm per
loop. The code and the fine print are in §27.12.

### 15.3 What we'd do better than guess and check

We didn't do any of this; it's the answer to "could you have done better?"
(Q14). Guess and check was enough because there are only a handful of
parameters and every failure is easy to see in RViz. Its weakness is that
"looks fine" isn't a number, so two settings can't be compared fairly, and
each try changes one value at a time.

**1. Measure the three things we watched.** For each setting, run the same
slider moves (given as launch arguments so they're identical every run),
record a `ros2 bag`, and compute:

| What we watched | Number to compute instead |
|---|---|
| hands leaving the bar | largest grip error over the run |
| torso lagging or oscillating | torso error, its largest value and how long it stays big |
| joints chattering | largest change in joint speed from one tick to the next |

Then sweep one parameter (say γ_t from 0.01 to 0.2) and plot the three
numbers against it. Pick the value where the grip error stays small and
the chatter is gone with the least torso lag.

**2. Set some values from an equation.**

* **λ.** With the feedback alone, each tick the error goes from `e` to
  about `(1 − λ dt) e`. For no overshoot we need `λ dt < 1`, so `λ < 100`
  at 100 Hz. λ = 20 removes 20 % of the error per tick, a time constant of
  `1/λ = 50 ms` *(hand calc, ✏️ D2)*. Bigger is faster tracking but closer to the
  tick rate.
* **γ.** Along a direction with singular value σ the damped gain is
  `σ/(σ² + γ²)`. At `σ = γ` it is `1/(2γ)`, half of the undamped `1/σ`
  *(hand calc, ✏️ D11)*. So γ picks the σ below which the solver starts giving up.
  We'd print the smallest σ of `J_t` while dragging the bottom slider and
  set γ_t to its value when the elbow reaches the lock: damping then
  only matters at straight arms.
* **e_max.** The biggest speed the torso feedback can ask for is
  `λ e_max` (2 m/s for us). Choosing e_max so that's near the normal
  motion's fastest torso speed means the cap never acts in the normal
  motion but stops large requests far out of reach.

**3. Variable damping** (a standard extension of damped least squares).
Instead of a fixed γ, make it 0 while the smallest σ is large and let it
rise as σ falls. That removes the trade-off we tuned by hand, where a
bigger γ_t calms the straight arms but makes the torso lag in every
motion.

---

## 16. How we checked it, and how it relates to class

The class judged runs by **recording `/joint_states` with a ROS bag and
plotting** joint positions and velocities (ROS Runtime Tips §4;
`ros2 run utils plotdata`), and in Set 7 by looking for velocity
**spikes** (pseudo-inverse), **oscillation** (γ = 0.01), **lag**
(γ = 1.0) and an **elbow flip**. We checked ours the same way, plus the
two things our task adds:

| What we watch | How you see it | Class equivalent |
|---|---|---|
| no spikes | joint velocity plot has no tall narrow peaks | Set 7 3(a) |
| no chatter | velocity plot isn't a solid band flipping every tick | Set 7 3(b), small γ |
| torso lag or stopping short | commanded vs actual pelvis z in the plot; the torso in RViz | Set 7 3(b), large γ |
| hands on the bar | RViz: the fingers stay around the bar | our primary task |
| elbows near straight or at a stop | elbow angle plot; the terminal's limit messages | Set 7 3(c); our limit rows |
| no drift, no flip | each loop looks like the last | Set 7 3(b)'s elbow flip |

To record your own: `ros2 bag record /joint_states /pose /twist` while a
case runs, then `ros2 run utils plotdata`, or `archive/plots/plotbag.py`
(the plots in this guide). `/pose` and `/twist` are the **desired** pelvis
pose and velocity, so you can plot commanded against actual.

**What isn't modeled:** forces and torques (could 25 N·m shoulders lift
the G1?), dynamics and swinging, collisions with the bar, finger contact.

---

# Other: the project, trajectory, sliders, demos, ROS, and quick reference

## Key questions

Say the **bold sentence** first, then back it up.

### Q6. How do you generate the trajectory and timing?

**Only the pelvis is planned: four waypoints (HANG, PULL, DIP, SUPPORT),
cubic splines, a 13 s loop.** "Waypoints" and "segments" are the
Trajectories notes' terms (Traj §1.4). Interior waypoints get the average of
their neighbors' slopes so the body flows through PULL and DIP; holds and
the ends get zero velocity. Pelvis x is chosen to keep the center of mass
roughly over the bar (§19).

✏️ **Board:** D20, D21, D22, D23 (boxes below, or [DERIVATIONS.md](DERIVATIONS.md)).

### Q13. What's from class and what's yours?

**From class:** `ẋ_d + λe`, the damped inverse, primary/secondary, joint
goal and bent-elbow goal, extra task rows, chains from a common root, HW5
`KinematicChain`, cubic splines, Newton–Raphson. **Ours:** the floating
pelvis as 6 unknowns, the 5-row grip with free roll, nesting the
primary/secondary formula twice, joint limits as primary rows, the elbow
lock, the two caps, the sliders with their rate limit and feedforward
(§23).

---

## 17. The project in one minute

The Unitree G1 humanoid (29 joints, three-finger hands) hangs from a bar in
RViz and does a **muscle-up**: hang, pull up, transition (chest over the
bar, wrists turn over), press to straight-arm support, lower. It loops
every 13 s.

* **What we command:** only the **pelvis path** (position + forward lean)
  through waypoints, joined by cubic splines, plus where the hands grip.
* **What the IK must keep:** both hands on the bar (5 constraints each,
  rolling about the bar is free) and every joint inside its limits.
* **How:** the lecture's velocity IK (IK §3.2) with the **primary +
  secondary** structure (GI §3) and **damped** inverses (GI §1.5). The grip
  and joint limits are primary; the torso and a straight waist come next; a
  joint goal (elbows tucked, wrists, elbow bent) fills the null space.
* **The pelvis floats:** it isn't attached to anything, so its 6 velocity
  components are unknowns of the IK alongside the 17 upper-body joints
  (N = 23). We broadcast `world → pelvis` ourselves.
* **Pushing the limits:** sliders push the pelvis past where straight arms
  can reach and split the bar into two uneven bars. When a
  target is out of reach, **the hands stay on and the torso gives way**,
  smoothly, and it recovers when the target comes back.

Two demos: the **muscle-up with sliders** and the **typewriter** (a pull-up
that swings side to side along the bar).

---

## 18. The code at a glance

| File | What's in it |
|---|---|
| `muscleup/robot.py` | joint names and order, limits (with the elbow lock), bar and grip geometry, finger angles, `joint_goal()` |
| `muscleup/KinematicChain.py` | our HW5 chain: URDF → steps → `fkin(q)` returns `(p, R, Jv, Jw)` |
| `muscleup/ik.py` | `G1`: the IK. `hand`, `fkin`, `error`, `step`, `solve`, and `dinv` |
| `muscleup/scenarios.py` | the two cases as waypoints, `Scenario.target(t)`, the slider hooks and ranges |
| `muscleup/node.py` | the ROS node (`final`): 100 Hz loop, publishing, the slider window |
| `launch/final.launch.py` | starts `robot_state_publisher`, RViz (with our config), and the node |
| `rviz/muscleup_side.rviz`, `rviz/muscleup.rviz` | side view (default) and front view |
| `urdf/g1_29dof_hands.urdf` | the robot |

**The pipeline, every 10 ms:**

```
 launch: URDF text ──► robot_state_publisher ──► /robot_description
                                                     │
          KinematicChain(node,'pelvis','<side>_hand_palm_link', waist + arm)   (once, at startup)
                                                     │
 ┌───────────────────── TrajectoryNode.update()  (node.py) ──────────────────────┐
 │ 1. sliders: move each value toward the window's at ≤ 0.3 m/s, sc.knob(...)    │
 │ 2. tg = sc.target(t): pd, vd, Rd, wd (pelvis), hand, vhand (grips), qgoal     │
 │ 3. out = g1.step(tg):  build rows → solve (secondary, cap, primary) →         │
 │                        joint-limit rows → integrate pc, Rc, qc → fkin, error  │
 │ 4. terminal messages (phases, joints reaching a limit, arm straight)          │
 │ 5. publish TF world→pelvis, /joint_states (29 + 14 fingers), /pose, /twist,   │
 │    bar markers                                                                │
 └───────────────────────────────────────────────────────────────────────────────┘
                                                     │
 robot_state_publisher: /joint_states ──► TF for every link below the pelvis ──► RViz
```

| Who owns what | |
|---|---|
| `world → pelvis` transform | our node: the integrated floating base `g1.pc`, `g1.Rc` |
| every transform below the pelvis | `robot_state_publisher`, from the URDF and our `/joint_states` |
| the 14 finger joints | published at fixed angles; without them those links have no TF and don't draw |

---

## 19. The trajectory: waypoints and splines

*Real code, explained line by line: §27.3.*

### 19.1 What gets planned

The terms are the lecture's (Traj §1.4): a trajectory is split into
**segments**, and the intermediate points it must pass through are
**waypoints**. In the code a case is a list of waypoints
`(time, {field: value})`.

**Only the pelvis and a few task inputs.** Never joint angles. A waypoint
sets any of these fields (unset fields carry over from the previous
waypoint):

| Field | Meaning | Used by |
|---|---|---|
| `x`, `y`, `z` | pelvis position from the bar (midpoint), m | all |
| `pitch` | pelvis lean about world y, + forward | all |
| `sl`, `sr` | left/right shoulder-roll goal | both (held at `TUCK`) |
| `lz`, `rz` | left/right grip offset up | bar offset slider |

`Scenario.target(t)` turns the splined fields into the IK's target:

| Output | Value |
|---|---|
| `pd`, `vd` | `PBAR + (x, y, z)`, `(ẋ, ẏ + Ȧ u(t), ż)` (Ȧ u(t): typewriter slider feedforward) |
| `Rd`, `wd` | `Roty(pitch)`, `ŷ · pitch_dot` (IK §6.2: one Euler rotation) |
| `hand` | grip targets `PBAR + (0, ±0.22, lz/rz)` |
| `vhand` | their rates, plus the bar-offset slider feedforward |
| `qgoal` | `joint_goal(sl, sr)` |
| `bars` | where to draw the bar(s) |

The roll and yaw of the pelvis aren't fields: they're held at 0, but they
**are** still rows of the torso task (all 6 pelvis components are
prescribed).

> [!IMPORTANT]
> **✏️ DERIVATION D20: Desired pelvis velocity from the waypoint fields** · [in DERIVATIONS.md](DERIVATIONS.md#d20-desired-pelvis-velocity-from-the-waypoint-fields)
>
> **Result:** `p_d = PBAR + (x, y, z)`, `v_d = (ẋ, ẏ, ż)`; `R_d = Roty(pitch)` gives `ω_d = ŷ · pitch_dot`.
>
> **Study:** ⬜ **Both**, Other: trajectory and sliders
>
> **Class source:** IK §6.2 (Euler angles: each `Rot` adds `ω = R n α̇`), IK §6 (`Ṙ = [ω]×R`); HW6 P3 (`R_d = Rotz(π/2 s_R)`, `ω_d = e_z (π/2) ṡ_R`); HW5 P4.
>
> ```
> position:   p_d = PBAR + (x, y, z)          ⇒   v_d = (ẋ, ẏ, ż)      (PBAR constant)
> lean:       R_d = Roty(pitch(t))
>             Ṙ_d = [ŷ]× Roty(pitch) · pitch_dot          (rotation about a fixed axis ŷ)
> compare     Ṙ = [ω]× R   ⇒   ω_d = ŷ · pitch_dot
> numbers:    pelvis z = −0.78 from the bar  →  world z = 1.6 − 0.78 = 0.82 m
> ```

### 19.2 The waypoints

| Waypoint | x | z | pitch | Body |
|---|---|---|---|---|
| `HANG` | −0.03 | −0.73 (−0.78 in both cases) | 0 | hanging; the cases override z to −0.78, arms nearly straight |
| `PULL` | −0.11 | −0.45 | −0.20 | top of the pull, leaning back so the chest can clear the bar |
| `DIP` | −0.10 | −0.15 | 0 | chest passing the bar, upright |
| `SUPPORT` | −0.09 | +0.12 (+0.19 in the muscle-up) | +0.30 | straight-arm support, leaning forward |

x is chosen so the **center of mass stays roughly under/over the bar**:
we picked it by eye in the side view so the body hangs below the bar in the
hang and sits over it in support, leaning back in the pull to clear the
chest. The hands can roll on the bar,
so they can't hold a body whose center of mass is in front of or behind
it. The legs hang straight.

### 19.3 Splines and waypoint velocities

Each field, between two waypoints, is a cubic (Traj §2.3,
`spline(t, T, p0, pf, v0, vf)`):

```
p(τ) = c0 + c1 τ + c2 τ² + c3 τ³
c0 = p0,  c1 = v0,  c2 = 3(pf − p0)/T² − vf/T − 2v0/T,  c3 = −2(pf − p0)/T³ + vf/T² + v0/T²
```

> [!IMPORTANT]
> **✏️ DERIVATION D21: Cubic spline coefficients** · [in DERIVATIONS.md](DERIVATIONS.md#d21-cubic-spline-coefficients)
>
> **Result:** `c0 = p0`, `c1 = v0`, `c2 = 3(pf − p0)/T² − vf/T − 2v0/T`, `c3 = −2(pf − p0)/T³ + (vf + v0)/T²`.
>
> **Study:** ⬜ **Both**, Other: trajectory and sliders
>
> **Class source:** Traj §2.3 (Cubic Spline: same four conditions, same c0…c3; also the matrix form `Y`), Traj §1.2 (smoothness: C¹ = continuous velocity); HW4 P3 (cubic vs quintic); HW5 P1 solution (`spline(t, T, p0, pf, v0, vf)`); Quiz 2 P1 (segments with matched velocities).
>
> ```
> p(τ) = c0 + c1 τ + c2 τ² + c3 τ³        ṗ(τ) = c1 + 2c2 τ + 3c3 τ²        τ ∈ [0, T]
> p(0) = p0   ⇒   c0 = p0
> ṗ(0) = v0   ⇒   c1 = v0
> p(T) = pf   ⇒   c2 T² + c3 T³  = pf − p0 − v0 T            (i)
> ṗ(T) = vf   ⇒   2c2 T + 3c3 T² = vf − v0                   (ii)
> (ii) − (2/T)(i):   c3 T² = vf − v0 − 2(pf − p0)/T + 2v0
>                ⇒   c3 = −2(pf − p0)/T³ + (vf + v0)/T²
> (i)/T² − c3 T:     c2 = (pf − p0)/T² − v0/T − c3 T
>                ⇒   c2 = 3(pf − p0)/T² − vf/T − 2v0/T
> C¹ at waypoints: neighbors share p and v; 4 coefficients are used up ⇒ acceleration can jump
> linear in (p0, pf, v0, vf) ⇒ scaling all waypoints by A scales the curve by A (used in D24)
> ```

**Waypoint velocities** (`Scenario.vel()`, ours):

* **Interior waypoint:** the average of its neighbors,
  `(P[k+1] − P[k−1]) / (T[k+1] − T[k−1])`, so the body flows through PULL
  and DIP without stopping (the HW5 P1(b) problem: otherwise it would stop
  dead at every waypoint).
* **A waypoint that starts or ends a hold** (same value as a neighbor) and the
  first and last waypoint: velocity 0, a real stop. This is checked per field.
* Position and velocity are continuous at every waypoint (**C¹**);
  acceleration jumps (a cubic can't avoid it; a quintic, Traj §2.4, would).

`t % period` loops it; every case ends where it starts, so each loop
repeats the previous one (you can see it in the plots: the second loop is
a copy of the first).

### 19.4 The muscle-up, segment by segment

```
time  0     1.5        3.5        5.0       6.5       8.5       10.0      11.5      13.0
      HANG ─ HANG ───── PULL ───── DIP ───── SUPPORT ─ SUPPORT ─ DIP ───── PULL ───── HANG
       hold     pull up   transition   press      hold      lower     lower     lower
```

Waypoint velocities (z, pitch), with the default heights (bottom −0.78, top
+0.19):

```
v(PULL, 3.5 s)  z: (DIP − HANG)/(5.0 − 1.5)    = (−0.15 + 0.78)/3.5 = +0.180 m/s     pitch: (0 − 0)/3.5      = 0
v(DIP,  5.0 s)  z: (SUPPORT − PULL)/(6.5 − 3.5) = (0.19 + 0.45)/3.0  = +0.213 m/s     pitch: (0.30 + 0.20)/3.0 = +0.167 rad/s
```

(PULL's pitch velocity is 0 because its neighbors HANG and DIP both have
pitch 0, so the lean back peaks exactly at PULL.)

> [!IMPORTANT]
> **✏️ DERIVATION D22: Waypoint velocities** · [in DERIVATIONS.md](DERIVATIONS.md#d22-waypoint-velocities)
>
> **Result:** interior waypoint velocity = slope between its neighbors; 0 at the ends and at holds. PULL z 0.180 m/s; DIP z 0.213 m/s, pitch 0.167 rad/s.
>
> **Study:** ⬜ **Both**, Other: trajectory and sliders
>
> **Class source:** HW5 P1(b) (give an interior waypoint a nonzero velocity so the joint doesn't stop there), Traj §1.4 (segments, waypoints). Class answer: "imagine a single 4 s spline", i.e. the midpoint velocity of one rest-to-rest cubic = **1.5 ×** the neighbor slope (`vpan = 1.5·π/4`).
>
> **Ours:** we use the neighbor slope itself (1× instead of 1.5×): simpler, works for any spacing, still C¹; the cost is that acceleration can jump at the waypoint (the class value avoids that only for two equal rest-to-rest legs).
>
> ```
> interior k:   v_k = (P[k+1] − P[k−1]) / (T[k+1] − T[k−1])
> ends, or a held value (P[k] equals a neighbor):   v_k = 0
>
> muscle-up z:      HANG −0.78 @ 1.5 s,  PULL −0.45 @ 3.5 s,  DIP −0.15 @ 5.0 s,  SUPPORT +0.19 @ 6.5 s
>    v_z(PULL) = (−0.15 − (−0.78)) / (5.0 − 1.5) = 0.63 / 3.5 = 0.180 m/s
>    v_z(DIP)  = (0.19 − (−0.45))  / (6.5 − 3.5) = 0.64 / 3.0 = 0.213 m/s
> muscle-up pitch:  HANG 0,  PULL −0.20,  DIP 0,  SUPPORT +0.30
>    v_pitch(PULL) = (0 − 0) / 3.5 = 0                  → the lean back peaks exactly at PULL
>    v_pitch(DIP)  = (0.30 − (−0.20)) / 3.0 = 0.167 rad/s
> ```

**Worked example, z on the pull** (HANG at 1.5 s → PULL at 3.5 s): `p0 = −0.78`,
`pf = −0.45`, `v0 = 0` (leaving a hold), `vf = +0.18`, `T = 2`:

```
c2 = 3(0.33)/4 − 0.18/2 − 0  = 0.2475 − 0.09  = +0.1575
c3 = −2(0.33)/8 + 0.18/4 + 0 = −0.0825 + 0.045 = −0.0375
z(τ) = −0.78 + 0.1575 τ² − 0.0375 τ³        check: z(2) = −0.78 + 0.63 − 0.30 = −0.45 ✓
```

**What the pelvis does** *(hand calc, ✏️ D23: the spline formula above, evaluated
with the waypoint velocities; this is just `Scenario.curve`)*:

| t (s) | segment | x | z | ż (m/s) | pitch |
|---|---|---|---|---|---|
| 0–1.5 | hold | −0.030 | −0.780 | 0 | 0 |
| 2.0 | pull | −0.041 | −0.745 | +0.129 | −0.03 |
| 2.5 | pull | −0.065 | −0.660 | +0.202 | −0.10 |
| 3.0 | pull | −0.092 | −0.552 | +0.219 | −0.17 |
| 3.5 | **PULL** (passes through) | −0.110 | −0.450 | +0.180 | −0.20 |
| 4.25 | transition | −0.110 | −0.306 | +0.202 | −0.13 |
| 5.0 | **DIP** (passes through) | −0.100 | −0.150 | +0.213 | 0 |
| 5.75 | press | −0.094 | +0.060 | +0.287 | +0.18 |
| 6.5 | **SUPPORT** (stops) | −0.090 | +0.190 | 0 | +0.30 |

The body never stops between 1.5 and 6.5 s. The fastest the spline moves
the pelvis is **0.30 m/s, at t ≈ 5.5 s in the press**. The way down
(8.5 → 13 s) mirrors the way up.

> [!IMPORTANT]
> **✏️ DERIVATION D23: Worked spline and the 0.30 m/s peak** · [in DERIVATIONS.md](DERIVATIONS.md#d23-worked-spline-and-the-030-ms-peak)
>
> **Result:** pull: `z(τ) = −0.78 + 0.1575τ² − 0.0375τ³` (ends at −0.45 ✓); fastest pelvis speed 0.30 m/s at t ≈ 5.5 s in the press.
>
> **Study:** ⬜ **Both**, Other: trajectory and sliders
>
> **Class source:** Traj §2.3 (coefficients), plugged in; the peak from setting the derivative of ż to 0 (calculus).
>
> **Ours:** the numbers.
>
> ```
> pull, HANG (1.5 s) → PULL (3.5 s):  p0 = −0.78, pf = −0.45, v0 = 0 (leaves a hold), vf = 0.18, T = 2
>    pf − p0 = 0.33
>    c2 = 3(0.33)/4 − 0.18/2 − 0     = 0.2475 − 0.09  = 0.1575
>    c3 = −2(0.33)/8 + (0.18 + 0)/4  = −0.0825 + 0.045 = −0.0375
>    z(τ) = −0.78 + 0.1575 τ² − 0.0375 τ³
>    check:  z(2) = −0.78 + 0.63 − 0.30 = −0.45 ✓     ż(2) = 0.63 − 0.45 = 0.18 ✓
>    t = 2.0 (τ = 0.5):   z = −0.745,   ż = 0.1575 − 0.028 = 0.129 m/s
>
> press, DIP (5.0 s) → SUPPORT (6.5 s):  p0 = −0.15, pf = 0.19, v0 = 0.213, vf = 0 (hold), T = 1.5
>    pf − p0 = 0.34
>    c2 = 3(0.34)/2.25 − 0 − 2(0.213)/1.5 = 0.453 − 0.284 = 0.169
>    c3 = −2(0.34)/3.375 + (0 + 0.213)/2.25 = −0.201 + 0.095 = −0.107
>    ż(τ) = 0.213 + 2(0.169) τ + 3(−0.107) τ² = 0.213 + 0.338 τ − 0.320 τ²
>    max:  z̈ = 0.338 − 0.640 τ = 0   ⇒   τ = 0.53   (t ≈ 5.5 s)
>    ż_max = 0.213 + 0.338(0.53) − 0.320(0.53)² = 0.213 + 0.179 − 0.090 ≈ 0.30 m/s
> ```

### 19.5 How the sliders reach the waypoints

The sliders never touch the IK. They rewrite waypoint values
(`Scenario.knob()`), and the spline does the rest:

| Slider | Method | Changes | Feedforward added in `target()` |
|---|---|---|---|
| bottom, top | `heights(b, t)` | pelvis z at the hang waypoints `[0, 1, 8]` and support waypoints `[4, 5]` | none: the feedback absorbs it (≤ about 15 mm lag while dragging) |
| bar offset dz | `offset(dz, ḋz)` | `lz = −dz/2`, `rz = +dz/2` on every waypoint | hand z rates `∓ḋz/2` |
| typewriter amplitude A | `shift(A, Ȧ)` | pelvis `y = A · yunit` on every waypoint | pelvis `Ȧ u(t)` in y |

The slider rate is real target motion, so it goes into `ẋ_d` of
`ẋ_r = ẋ_d + λe`: a bar moving at 0.3 m/s is tracked instead of trailed by
`0.3/λ = 15 mm` *(hand calc, ✏️ D24)*.

**The typewriter's pattern.** `yunit = [0, 0, 0, 0, +1, −1, +1, −1, 0, 0, 0]`,
one number per waypoint. The spline is linear in the waypoint values, so
`y(t) = A · u(t)` with `u(t)` the spline through `yunit`. While A changes,
`ẏ = Ȧ u(t) + A u̇(t)`; the spline gives `A u̇`, and `target()` adds `Ȧ u`.

### 19.6 The typewriter's waypoints

* **Typewriter** (13 s): straight-arm hang (`STRAIGHT`, z −0.78) 0–1.5,
  pull to PULL by 3.5, hold to 4.0, sides at 5.0 (+A), 6.5 (−A), 8.0 (+A),
  9.5 (−A), center at 10.5, hold to 11.0, lower to the hang by 13.0. The
  first and last side aren't full stops (their neighbors differ), so the
  spline passes them slightly beyond A before turning.

---

## 20. The sliders: how they work and why they're valid

*Real code, explained line by line: §27.4.*

Expect a lot of questions here. The short answer: **the sliders only move
the target; the IK never knows they exist.** They are a user input to the
trajectory generator, rate-limited so the target stays smooth, with its
velocity fed forward so `ẋ_d` is still the true derivative of `x_d`.

### 20.1 What each slider does

| Slider (case) | Range | Start | What it rewrites | Edge case it aims at |
|---|---|---|---|---|
| bottom (muscle-up) | −1.20 to −0.50 | −0.78 | pelvis z at the 3 HANG waypoints | straight arms at the hang |
| top (muscle-up) | −0.05 to +0.60 | +0.19 | pelvis z at the 2 SUPPORT waypoints | arms locked out in support |
| bar offset dz (muscle-up) | ±0.40 | 0 | every waypoint: left grip z = −dz/2, right grip z = +dz/2 | one arm runs out before the other |
| side to side A (typewriter) | 0 to 0.40 | 0 | pelvis y = A × (0, 0, 0, 0, +1, −1, +1, −1, 0, 0, 0) per waypoint | wrist roll limit |

### 20.2 How they work, every 10 ms

```
 Tk window (own thread)                        TrajectoryNode.update(), every 10 ms
 ┌─────────────────────────────┐               ┌──────────────────────────────────────────────┐
 │ one Scale per slider        │── values ────►│ knob[k] += clip(want − knob[k], ±0.3·dt)     │
 │ ▲ start marker under each   │   (floats)    │ rate[k]  = that step / dt                    │
 │ [reset to start]            │               │ sc.knob(knobs, rates) → waypoints rewritten  │
 └─────────────────────────────┘               │ tg = sc.target(t)  → x_d, ẋ_d (+ feedforward) │
                                               │ g1.step(tg)        → the IK, unchanged       │
                                               └──────────────────────────────────────────────┘
```

1. The Tk window runs in its own daemon thread and writes one float per
   slider into `win.values`.
2. Every tick the node moves its own copy toward that value by at most
   `0.3 m/s × 0.01 s = 3 mm`, and records the rate it moved at.
3. `Scenario.knob()` writes the values into the waypoint table
   (`heights`, `offset`, `shift`) and stores the rates.
4. `Scenario.target(t)` splines the updated waypoints into `x_d`, `ẋ_d`,
   and adds the slider rates to `ẋ_d`.
5. `G1.step()` runs exactly as it would for a fixed trajectory.

### 20.3 Why it's valid to use them

1. **The IK only ever sees `(x_d, ẋ_d)`.** Every task is still
   `ẋ_r = ẋ_d + λe`. Whether the target comes from a fixed spline or a
   spline whose waypoints are being moved makes no difference to the math.
   The instructions ask about "user or random inputs": this is ours.
2. **The target stays continuous, with bounded speed.** Without the rate
   limit, one mouse move can jump a slider 0.5 m: a step in `x_d`. For the
   bar offset that's a step in the **grip** target, which is
   primary and uncapped. Before we had the limit, a slider jump threw the
   hands off the bar for a moment. With the limit, a target never moves
   faster than 0.3 m/s, which is the normal muscle-up's own peak pelvis
   speed. So a drag never asks for anything faster than the normal
   motion.
3. **`ẋ_d` stays the true derivative of `x_d`** (feedforward):
   * offset: grip z = ∓dz/2, so `ẋ_d` gets `∓ḋz/2`;
   * typewriter: `y = A u(t)`, so `ẏ = Ȧ u + A u̇`; the spline gives
     `A u̇`, we add `Ȧ u`;
   * bottom and top: not fed forward (the slider moves one waypoint and its
     effect on z(t) depends on the spline). The feedback absorbs it: at most
     about `0.3 / λ = 15 mm` of lag, and only while you drag *(hand calc, ✏️ D24)*.

   Without feedforward a bar moving at 0.3 m/s would trail by 15 mm.

> [!IMPORTANT]
> **✏️ DERIVATION D24: Sliders: rate limit, lag and feedforward** · [in DERIVATIONS.md](DERIVATIONS.md#d24-sliders-rate-limit-lag-and-feedforward)
>
> **Result:** ≤ 3 mm per tick; a yank from −0.78 to −1.20 takes 1.4 s; without feedforward a 0.3 m/s target trails by `v/λ = 15 mm`; feedforward `∓ḋz/2` and `ẏ = Ȧu + Au̇`.
>
> **Study:** ⬜ **Both**, Other: trajectory and sliders
>
> **Class source:** IK §3.2 (feedforward ẋ_d + feedback λe, bandwidth λ, time constant 1/λ); product rule as in IK §6.2 / HW5 P4 (`wd = nO·betadot + Rotn(nO, beta) @ ny()·alphadot`).
>
> **Ours:** the rate limit and the lag estimate.
>
> ```
> rate limit:    per tick ≤ RATE · dt = 0.3 × 0.01 = 0.003 m = 3 mm
> yank time:     −0.78 → −1.20 is 0.42 m;   0.42 / 0.3 = 1.4 s
>
> lag without feedforward (target moving at v, rows met):
>    ė = ẋ_d − ẋ = v − λ e          (the feedback only sees λe)
>    steady state ė = 0   ⇒   e = v / λ = 0.3 / 20 = 0.015 m = 15 mm
>
> feedforward keeps ẋ_d = d/dt x_d:
>    bar offset:   lz = −dz/2,  rz = +dz/2      ⇒   l̇z = −ḋz/2,   ṙz = +ḋz/2
>    typewriter:   y(t) = A u(t)                (spline linear in waypoints, D21)
>                  ẏ = Ȧ u + A u̇               (product rule: spline gives A u̇, we add Ȧ u)
> ```

4. **They're how we test the edge cases on demand.** Each slider aims at
   one limit (last column of the table). Instead of a separate hard-coded
   "too low" case, one slider sweeps from in reach, through the
   singularity, to 42 cm past it and back, live, so you also see the
   recovery.
5. **The ranges aren't arbitrary.** The starts are the edges of reach
   (found with the node: the last height where the terminal doesn't say
   "out of reach"). The ends are set well past reach to show that the size
   of the impossible request doesn't matter: because of the error cap, a
   hang far past reach looks the same as one just past it. No range makes
   the grip itself impossible.
6. **No hidden state.** After *reset to start*, the next full loop is the
   normal muscle-up again.
7. **Thread safety.** Tk writes and the node reads a dict of floats; each
   value is replaced in one assignment, so no lock is needed. If Tk can't
   open, the node logs a warning and runs at the start values.

### 20.4 Slider questions they might ask

* **"Isn't moving the target cheating?"** **No: the IK's job is to follow
  whatever target it gets, and the sliders let us give it targets it
  *can't* reach.** The point is that the hands never leave the bar anyway.
* **"What if I drag mid-motion?"** The waypoints change now. The spline at
  the current time moves by at most 3 mm per tick, and the feedforward and
  feedback track it. Only the segments that touch the moved waypoints
  change.
* **"What if I yank it?"** It still moves at 0.3 m/s: bottom −0.78 to
  −1.20 takes 1.4 s *(hand calc, ✏️ D24)*.
* **"Why 0.3 m/s?"** The normal muscle-up's peak pelvis speed (in the
  press, t ≈ 5.5 s).
* **"Why a clip, not a filter?"** The IK only needs a continuous target
  with bounded speed and a matching `ẋ_d`. A clip gives exactly that with
  a known worst-case speed; a filter would also work.
* **"Does the bar really move?"** For the bar offset the grip targets
  move, and the bars are drawn from them. To the IK it's a moving bar,
  tracked with its velocity fed forward.
* **"How do you know it's out of reach?"** The terminal prints "arm
  straight (elbow at the lockout): out of reach" once per loop, and in RViz
  the arms are straight and the torso stops short. It prints when the IK
  would push that elbow past the 1.30 lock on a tick, so the limit loop
  has to hold it there (§27.12).

---

## 21. The two demos: what they show

### 21.1 Demo 1: the muscle-up (defaults: bottom −0.78, top +0.19)

What you see:

* **Hands on the bar** the whole loop; the wrists turn over the bar in the
  transition without any target for the roll.
* **Smooth joints**, no chatter, nothing reaching a limit. The fastest
  joint is the elbow, about 2.3 rad/s leaving support (`plot_muscleup.png`).
* **Elbows nearly straight** at the hang and in support, but not at the
  1.30 lock: these defaults are the edge of reach (§15.2).
* **The waist stays straight.**
* **Commanded and actual pelvis overlap** except a small lag at the
  bottom of the hang.

**Why the small lag at the hang when everything is reachable:** we're near
straight arms on purpose. There one σ of `J_t` is already about as small as
γ_t = 0.05, so damping trades a little tracking for smooth joints (§7).
Only there, and the torso catches up as the arms bend.

![shot muscleup](images/shot_muscleup.png)
*Pressing up toward support, side view, slider window at the defaults
(hang −0.78, support +0.19, bar offset 0).*

![plot muscleup](images/plot_muscleup.png)
*Default muscle-up, recorded in RViz: left arm dashed over the right (they
match exactly); fastest joint is the elbow, −2.3 rad/s at t ≈ 10.5 s
leaving support; no chatter; commanded and actual pelvis z overlap except
about 1 cm in the hang.*

### 21.2 Demo 1 slider: bar offset

**Bar offset** (dz = right bar − left bar; each bar moves dz/2). What you
see as you drag it from 0 toward ±0.40:

* **Which arm runs out first:** the arm on the **higher bar** at the hang
  (its grip is farther from its shoulder), the arm on the **lower bar** in
  support. At +0.20 the right elbow locks during the hang and the left one
  later, pressing into support.
* **The more offset, the longer each loop spends out of reach**, and the
  farther the torso stops short.
* **The torso gives way toward the high bar** by itself; nobody scripts
  it. The waist bends only slightly.
* **Hands stay on both bars** throughout.
* Each hand has its own 5 grip rows and target, so nothing in the IK
  changes; the bars are drawn from the targets (two short bars when
  uneven).

![shot asym muscleup](images/shot_asym_muscleup.png)
*Uneven bars: the bar offset slider splits the bar into two short bars,
one hand on each.*
* Why the slider stops at ±0.40: past that the joints start to get
  restless and most of the loop is out of reach; nothing new to see.

### 21.3 Demo 2: the typewriter

Straight-arm hang → pull-up → side to side twice along the bar (left,
right, left, right) → middle → lower, 13 s. One slider: amplitude A (0 to
0.40 m). Only the torso target moves; the hands stay put.


What you see as you drag A up from 0:

* **Small A (up to about 0.15):** the torso follows the swing; nothing
  reaches a limit.
* **What limits first: the near wrist roll**, from about A = 0.20 (watch
  the terminal: the wrist roll is the first joint reported at its limit). Swinging
  toward the left hand, the left forearm must twist to keep the palm axis
  along the bar, and the left wrist roll hits ±1.97. Its limit row (primary)
  holds it; the body can't follow further.
* **What gives way: the torso, sideways.** Hands stay on, elbows stay bent,
  nothing passes a limit; on each swing back the torso catches up.
* **Why it trails a little even in reach:** the torso is below the grip,
  damped, and chasing a moving target.
* **Why at the top of the pull-up:** bent elbows leave room to move; at the
  straight-arm hang even a small sideways shift locks an elbow.
* **A little restlessness from about 0.20** comes from the wrist limit
  rows switching on and off at each side; the hands stay on and every loop
  repeats.

![shot typewriter](images/shot_typewriter.png)
*Typewriter at A = 0.27, front view: torso swung toward one hand, past the
point (about 0.20) where the near wrist roll reaches its limit.*

![plot typewriter 020](images/plot_typewriter_020.png)
*Amplitude 0.20: the wrist rolls sit flat at their ±1.97 limit at the end of
each swing; joints under 2.3 rad/s.*

![plot typewriter 040](images/plot_typewriter_040.png)
*Amplitude 0.40: the same wrist-roll limit, held longer; joints up to about
3 rad/s.*

---

## 22. The ROS side: node, slider window, RViz

### 22.1 The node (`node.py`, `TrajectoryNode`)

**Startup:**

1. Read parameters: `case` (`muscleup`, `typewriter`) and the
   slider start values (`bottom`, `top`, `offset`, `sideways`;
   empty = the case default; a case ignores options it doesn't take).
2. Build the two chains (reads `/robot_description`).
3. Build the scenario and `G1` (Newton–Raphson onto the bar).
4. If the case lists sliders, open the slider window.
5. Publishers and TF broadcaster; wait for a `/joint_states` subscriber;
   start the 100 Hz timer with `t = −dt` (first tick is t = 0).

**Each tick (`update`):**

1. `t += dt`.
2. Sliders: move each value toward the window's at ≤ 0.3 m/s; pass values
   and rates to `sc.knob()`.
3. `tg = sc.target(t)`, `out = g1.step(tg)`.
4. Terminal: phase names at their times, and once per loop the first joint
   per arm that reaches a limit, and "arm straight (elbow at the lockout):
   out of reach". This is the only out-of-reach message; in RViz you see it
   as straight arms and a torso that stops short.
5. Publish:

| Output | Content |
|---|---|
| TF `world → pelvis` | `g1.Rc`, `g1.pc`: the floating base |
| `/joint_states` | 29 joints `g1.qc` + 14 finger constants, with velocities |
| `/pose`, `/twist` | the **desired** pelvis pose and velocity (for plotting) |
| `/visualization_marker_array` | the bar(s), cylinders rotated by `Rotx(π/2)` to lie along y |

### 22.2 The slider window (`Sliders` class)

```
 Tk window (own thread)                        TrajectoryNode.update(), every 10 ms
 ┌─────────────────────────────┐               ┌────────────────────────────────────────────┐
 │ one Scale per sc.sliders    │── values ────►│ knob[k] += clip(want − knob[k], ±RATE·dt)   │
 │ ▲ start marker under each   │   (floats)    │ rate[k] = that step / dt                    │
 │ [reset to start]            │               │ sc.knob(knobs, rates) → waypoints rewritten │
 │                             │               │ tg = sc.target(t); out = g1.step(tg)        │
 └─────────────────────────────┘               └────────────────────────────────────────────┘
```

* Each case lists its sliders as `(key, label, lo, hi, start)`; the window
  builds one Tk `Scale` per entry. The muscle-up lists three, the
  typewriter one.
* **Threads:** Tk has its own main loop, ROS has `spin`, so Tk runs in a
  daemon thread. They share only `win.values`, a dict of floats written by
  Tk and read by the node. Each value is replaced in one assignment, so no
  lock is needed.
* **The IK never knows about the sliders**; it just gets the next target.
* A blue triangle under each slider marks its start value; *reset to
  start* puts every slider back (the target then returns at 0.3 m/s). If Tk
  can't open, the node logs a warning and runs without the window.

### 22.3 Why the rate limit, and why 0.3 m/s

A slider can jump 0.5 m in one mouse move: a step in `x_d`. For the
heights the error cap would bound it, but for the bar offset
it's a step in the **grip** target, which is primary and uncapped. Before
we had the limit, jumping the sliders threw the hands off the bar for a
moment (`before_no_rate_limit.png`). 0.3 m/s is the muscle-up's own peak pelvis speed (§19.4), so a drag never asks
for faster target motion than the normal motion, which the IK tracks
easily. Yanking bottom from −0.78 to −1.2 takes 1.4 s *(hand calc, ✏️ D24:
0.42/0.3)*.

### 22.4 RViz configuration and launch

* We ship two configs in `rviz/`: `muscleup_side.rviz` (default, looks along
  the bar) and `muscleup.rviz` (front, shows sideways motion), chosen with
  `view:=`. Both: fixed frame `world`, Grid, RobotModel, TF, and a
  MarkerArray display for the bars.
* **Why our own:** the class configs in `utils` (`viewurdfplus.rviz` etc.)
  have no MarkerArray display for our bars and no cameras for a full-size
  robot 1.6 m up. ROS Runtime Tips §2.3 says to do exactly this: set RViz up,
  save the `.rviz` into the package's `rviz/` folder, `colcon build
  --symlink-install`.
* **How it's wired:** `setup.py` installs `rviz/*` (and `launch/*`,
  `urdf/*`) into the share folder; the launch file passes
  `['-d', PathJoinSubstitution([share, 'rviz', LaunchConfiguration('view')])]`.
  `PathJoinSubstitution` because the file name is a launch argument, only
  known when the launch runs.
* **The launch file** (`final.launch.py`) also declares `case` and the four
  slider options (default empty), reads the URDF for
  `robot_state_publisher`, and shuts everything down when RViz closes.

---

## 23. From class vs ours

Each item with the lecture section or homework it comes from.

| From class | Ours |
|---|---|
| velocity IK with `ẋ_d + λe` and the stored error (IK §3.2, §5) | the floating pelvis as 6 unknowns |
| damped inverse (GI §1.5), γ = 0.05 (Set 7 3(b)) | a second γ (0.02) for the grip |
| primary + secondary (GI §3), joint goal (GI §3.3), elbow-bent goal (Set 7 3(c)) | nesting GI §3 twice (task t as the secondary, then the grip correction) |
| extra task rows (Set 7 2(b)) | joint limits as primary rows with a re-solve; the 1.30 elbow lock |
| chains from a common root, full-size Jacobians (MKC) | the 5-row grip with `PERP @ (a × ŷ)` and free roll |
| `KinematicChain` (hw5), `spline` (Traj §2.3), Euler-angle orientation (IK §6.2) | the average-of-neighbors waypoint velocities |
| Newton–Raphson (IK §1) | doing it with the damped IK step, 300 fixed iterations |
| node and launch structure (hw solutions); saving our own `.rviz` (Runtime Tips §2.3) | the two caps, the slider window and its rate limit, per-joint goal gains |

---

## 24. "Walk us through X": spoken answers

About a minute each out loud. Say the bold sentence first.

**"Walk us through your DOFs."**
**35 in total, 23 in the IK: 6 for the floating pelvis, 3 waist, 7 per
arm.** The 12 leg joints are in no task Jacobian, so they're out of the
solve and hang straight. The 14 finger joints are fixed angles. We specify
19 rows (10 grip, 6 torso, 3 waist), which leaves 4: per arm the elbow
swivel and the roll about the bar, chosen by the joint goal.

**"Walk us through how one hand is constrained."**
**Three position rows and two orientation rows; roll about the bar is
free.** The HW5 chain gives the palm pose and Jacobian; we shift to the
grip point with `Jv − [r]×Jw` and add the pelvis columns for a 6×23 world
Jacobian. Position: the first three rows and `ep`. Orientation: the palm
axis `a` should lie along the bar; `a × ŷ` is the small rotation that would
align it. We keep its x and z parts with `PERP`, and the matching ω_x, ω_z
rows. Dropping ω_y leaves the roll free, which the wrists need to turn over
the bar.

**"Walk us through one IK step."**
**Solve everything with the joint goal in the null space, cap it, then
correct the grip: the lecture's primary/secondary formula, twice.**
1. Build the grip rows (primary) and the torso and waist rows, each with
   `ẋ_d + λe` from last tick's error; the torso error capped at 0.10.
2. Secondary: `q̇_s = J_t†ẋ_rt + (I − J_t†J_t)q̇_goal`, damped.
3. Scale `q̇_s` down if anything is faster than 2.5.
4. Primary: `q̇_c = J_p†ẋ_rp + (I − J_p†J_p)q̇_s`.
5. If a joint would pass its limit, add a primary row holding it there and
   solve again.
6. Integrate the pelvis position, its rotation (exact, about ω) and the
   joints; forward kinematics; store the error.

**"Walk us through what happens at a singularity."**
**When the pelvis is commanded lower than straight arms reach, the arms go
straight, and the pelvis can't go lower without the hands leaving the bar.**
`J_t`'s smallest σ goes to 0. Damping turns 1/σ into σ/(σ² + γ²), so
the solver gives up that direction instead of asking for infinite speed;
the error cap keeps the request bounded however far the target is; the
primary correction holds the hands on the bar; the elbows stop at the 1.30
lock. The pelvis just stops at −0.78. When the target comes back, the
bent-elbow goal bends the arm again and the next loop is the normal one.

**"Walk us through the trajectory."**
**Only the pelvis is planned: position and lean, through four waypoints,
over a 13 s loop.** HANG, PULL, DIP, SUPPORT and back. Each field is a cubic
spline; interior waypoints get the average of their neighbors' slope so the
body flows through PULL and DIP; holds and the ends get zero velocity. The
spline gives `p_d, v_d, R_d, ω_d` (feedforward and the target for the
feedback); the x values were chosen to keep the center of mass over the
bar.

**"Why damped? And why two γ?"**
**Our motion lives at the singularity, and damping is what keeps speeds
finite there; the grip and the rest need different amounts.** The hang and
support are straight-arm poses by design and the sliders go past them, so
a pseudo-inverse's 1/σ would blow up exactly where we spend our time.
Damping adds γ²I before inverting, which turns 1/σ into σ/(σ² + γ²): at
most 1/(2γ), and going to 0 in a direction that can't be reached, so the
solver gives up smoothly instead of exploding. It costs a little tracking
everywhere, which we accept on the torso. The grip Jacobian doesn't lose
rank (the pelvis covers what a straight arm can't), so γ_p = 0.02 keeps it
nearly exact; task t is where the singularity is, so γ_t = 0.05, as in
Set 7 (§7.1).

**"How does it start?"**
**Newton–Raphson onto the bar.** The same IK step with λ = 1/dt and zero
desired velocity is `Δq = J†e`; 300 of them from an arms-up guess. The guess
picks the solution branch.

**"How do the sliders work?"**
**They rewrite waypoints; the IK never knows.** Tk runs in its own thread
and writes one float per slider. Every 10 ms the node moves its copy toward
it at ≤ 0.3 m/s and passes value and rate to the scenario, which rewrites
the relevant waypoint fields; the rate is fed forward into `ẋ_d`. Out of
reach is handled the same way as everywhere else.

---

## 25. More quiz questions and answers

**DOFs**

1. *How many DOFs?* 35 = 6 floating + 29 joints. The IK solves 23; legs at
   0; 14 fingers fixed.
2. *How many specified?* 19: 10 grip, 6 torso, 3 waist. 4 spare.
3. *Are all needed?* Not the 12 legs: zero columns in every task.
4. *Why does an unactuated pelvis get DOFs?* It moves: with the hands fixed,
   moving the pelvis is how the body moves. We integrate it and broadcast
   its TF.
5. *Redundancy per arm?* 7 − 5 = 2: elbow swivel, roll about the bar.
6. *What's in a chain?* pelvis → 3 waist → 3 shoulder → elbow → 3 wrist →
   palm: 10 joints, waist shared.

**The grip**

7. *Name the 5 constraints.* Grip point x, y, z; no tilt of the palm axis
   about world x or z.
8. *How are the 2 orientation rows coded?* Error `PERP @ cross(R @ GRIPAXIS, ŷ)`,
   rows `PERP @ Jh[3:6]`, `PERP = [[1,0,0],[0,0,1]]`.
9. *Why only 2 components?* `a × ŷ` is perpendicular to ŷ.
10. *Why not constrain all 6?* The wrists must roll over the bar.
11. *Why the `GRIP` offset?* The bar sits at the base of the fingers, not at
    the palm origin: `p + R·GRIP`, `Jv − [r]×Jw`.
12. *How do fixed fingers allow roll?* The grip point is on the bar axis and
    the only free motion is rotation about it; a cylinder rotated about its
    axis doesn't change.

**Primary and secondary**

13. *Write the formulas.* `q̇_s = J_t†ẋ_rt + (I − J_t†J_t)q̇_goal`, then
    `q̇_c = J_p†ẋ_rp + (I − J_p†J_p)q̇_s`.
14. *What's in the primary?* 10 grip rows + a row per joint that would
    cross a limit this step.
15. *What does `I − J_t†J_t` mean physically?* Motions that change none of
    the task rows: elbow swivel and hand roll while hands, torso and waist
    stay put.
16. *Equal weights?* No: when they conflict, the correction puts the hands
    back and the torso gives. When reachable it makes no difference.
17. *Why grip rows in task t too?* So the secondary picks a torso motion
    the hands can follow; without them the torso wanders far off its path
    even in the normal motion.
18. *Why waist rows?* Without them the waist pitch rides to its limit and
    the body folds.

**Singularities, damping, caps**

19. *What's the singularity?* A straight arm; a singular value of `J_t`
    goes to 0.
20. *Too low, what happens?* Hands stay on, pelvis stops at about −0.78,
    elbows at the 1.30 lock, no chatter, terminal says "out of reach".
21. *Damping in SVD terms?* 1/σ → σ/(σ² + γ²): max 1/(2γ), → 0 as σ → 0.
22. *Without damping?* The joints chatter every tick once the arms are
    straight (Set 7 3(b)'s oscillation; `before_no_damping.png`).
23. *Without the primary correction?* The hands slide off their spots on
    the bar out of reach.
24. *Why the error cap? Why 0.10?* `λe` grows without bound; by guess and
    check, larger caps made the torso oscillate at the edge of reach.
25. *Why the speed cap? Why 2.5?* Big steps break the linearization and the
    hands slip; 2.5 is just above the normal fastest joint (about 2.3).
26. *Why not more damping instead?* Bigger γ_t makes the normal motion lag
    too; the caps only act out of reach.
27. *What does damping cost here?* A small torso lag at the near-straight
    hang.

**Joint goal, limits, recovery**

28. *How do you control the elbows (7th DOF)?* A shoulder-roll goal in the
    null space; the projection turns it into the swivel.
29. *Why gain 0.1 on the elbow goal?* Enough to bend the arm back; more
    fights the torso at the top press.
30. *Why stop the elbow at 1.30, not 1.45?* At 1.45 the elbow doesn't change
    the reach and can get stuck; 2.09 bends it backwards. 1.30 keeps at
    least 99.7 % of the reach (law of cosines, §10.2).
31. *How do you know it recovers?* Reset the sliders and watch: the torso
    catches up almost at once (time constant 1/λ = 50 ms) and the next
    loop is the normal muscle-up.
32. *What brings the arm back?* The bend goal; without it the elbow stays
    at the lock forever.
33. *Why limits in the primary?* A joint can't pass its stop; the torso has
    to work around it. The locked rate lands it exactly on the limit.

**Mechanics and ROS**

34. *λ?* 20 /s, time constant 50 ms (hw5/hw6 solutions; the notes suggest 10).
35. *Feedforward vs feedback?* `ẋ_d` (spline + slider rates) vs `λe`.
36. *Why `Rotn` for the pelvis?* Exact for constant ω; R stays orthonormal.
37. *Who publishes the link transforms?* We publish `world → pelvis`;
    `robot_state_publisher` does everything below from `/joint_states`.
38. *Why your own RViz config?* The class configs have no display for the
    bars and no cameras for this robot; Runtime Tips §2.3 says to save your
    own.
39. *Is it balanced?* The pelvis x waypoints keep the center of mass
    roughly under/over the bar (picked by eye in the side view); the hands
    can roll, so they couldn't hold an off-center body.
40. *What's missing?* Dynamics, torques, collisions, finger contact.

---

## 26. Symbols, gains, and where they live

| Symbol | Value | Meaning | Code |
|---|---|---|---|
| N | 23 | IK unknowns: pelvis (6) + 17 upper-body joints | `N`, `robot.py` |
| `q_c`, `p_c`, `R_c` | 29, 3, 3×3 | joint command, pelvis position, orientation | `g1.qc`, `g1.pc`, `g1.Rc` |
| `q̇_c` | 23 | `[v, ω, 17 joints]`, solved | `qcdot` |
| `qdot` | 35 | `[v, ω, 29 joints]`, returned, published | `qdot` |
| `J_p`, `ẋ_rp` | 10 (+ lock rows) × 23 | primary: grip + limits | `Jp`, `xrp` |
| `J_t`, `ẋ_rt` | 19 (+) × 23 | task t: primary + torso + waist | `Jt`, `xrt` |
| `e` | grip 10, torso 6 | error stored last tick | `g1.err` |
| `q_goal`, `q̇_goal` | 29, 23 | joint goal, its velocity | `qgoal`, `qgdot` |
| `q̇_s` | 23 | secondary velocity | `qsdot` |
| `J†` | | damped inverse `Jᵀ(JJᵀ + γ²I)⁻¹` | `dinv(J, gamma)` |
| λ | 20 /s | task feedback gain | `g1.lam` |
| λ_s | 5 /s | joint goal gain | `g1.lams` |
| `kgoal` | 3 / 1 / 0.1 / 0 / 1 | goal gain multiple: shoulder roll / yaw / elbow / shoulder pitch / rest | `KROLL`, `KYAW`, `KELBOW` |
| γ_p, γ_t | 0.02, 0.05 | primary, task t damping | `g1.gamma`, `g1.gammat` |
| e_max | 0.10 m / rad | torso error cap | `g1.emax` |
| v_max | 2.5 | speed cap on `q̇_s` | `g1.vmax` |
| dt | 0.01 s | step / timer period | `g1.dt` |
| `GRIP` | (0.062, ∓0.038, 0) | palm → grip point | `robot.py` |
| `GRIPAXIS` | −z (left), +z (right) | palm axis along the bar | `robot.py` |
| `PERP` | `[[1,0,0],[0,0,1]]` | keeps the x, z rows | `robot.py` |
| `ELBOW_LOCK` | 1.30 rad | the IK's elbow limit (straight 1.45) | `robot.py` |
| `TUCK` | 0.20 rad | shoulder-roll goal, elbows in | `robot.py` |
| `ELBOW_BENT` | 0 rad | elbow goal | `robot.py` |
| `WRIST_ROLL`, `WRIST_PITCH` | ±1.2, −0.45 rad | wrist goals | `robot.py` |
| `WIDTH` | 0.22 m | each hand from center (default) | `robot.py` |
| `BOTTOM`, `TOP` | −0.78, +0.19 | default hang and support heights | `scenarios.py` |
| `OFFSET_MAX` | 0.40 m | bar offset slider range | `scenarios.py` |
| `SIDEWAYS_MAX` | 0.40 m | typewriter amplitude range | `scenarios.py` |
| `STRAIGHT` | pelvis z −0.78 | straight-arm hang of the typewriter | `scenarios.py` |
| `RATE` | 0.3 m/s | slider rate limit | `node.py` |

---

## 27. How we implemented it: the code, step by step

Saying "we coded it up" isn't enough; expect "show me where that happens"
or "how does the code actually do that?". This section follows the code
in the order it runs, with each step's real lines (trimmed slightly) and
what each one does. File and function names are the ones in the repo, so
you can open them on the laptop if asked.

**The whole thing in one breath:** `final.launch.py` starts RViz,
`robot_state_publisher` and our node. The node builds two
`KinematicChain`s and a `Scenario`, and `G1` puts the robot on the bar
with Newton–Raphson. Then every 10 ms, `TrajectoryNode.update()` does
four things: moves the slider values (rate-limited) into the waypoints,
asks the scenario for the target at time t, runs one IK step, and
publishes.

### 27.1 Bookkeeping: how 23 unknowns map to 29 joints (`robot.py`)

```python
JOINTS = LEG["left"] + LEG["right"] + WAIST + ARM["left"] + ARM["right"]   # 29, /joint_states order
J = {name: i for (i, name) in enumerate(JOINTS)}        # name -> index in q_c (29 long)

UPPER = WAIST + ARM["left"] + ARM["right"]              # the 17 joints the IK moves
U = {name: 6 + i for (i, name) in enumerate(UPPER)}     # name -> column in the 23-column Jacobian
N = 6 + len(UPPER)                                      # 23: pelvis v, w first, then 17 joints
IUP = [J[n] for n in UPPER]                             # where those 17 sit inside q_c

CHAIN = {s: WAIST + ARM[s] for s in SIDES}              # each chain: 3 waist + 7 arm = 10 joints
```

* There are two index maps because the state and the unknowns differ.
  `q_c` stores all 29 joints, because RViz needs every one. The IK solves
  for 23 numbers: the pelvis's 6, then 17 joints. `J[name]` finds a joint
  in `q_c`, and `U[name]` finds its column in the Jacobian.
* The legs are in `JOINTS` (we publish them) but not in `UPPER`. They get
  no column, so they never move and stay at 0, hanging straight.
* **Limits** come from the URDF. The right arm mirrors the left (for
  shoulder roll, `(lo, hi) → (−hi, −lo)`). Then the elbow's upper limit is
  replaced by `ELBOW_LOCK = 1.30` (§10.2). `QLO`/`QHI` are the same limits
  as arrays in `UPPER` order, so the limit check is vectorized.

### 27.2 Hand placement on the bar (`robot.py`, `scenarios.py`)

There are three separate things: where the bar is, where each hand should
be on it, and which point of the hand has to be there.

```python
# robot.py
BAR_HEIGHT = 1.6;  BAR_RADIUS = 0.016;  WIDTH = 0.22
PBAR = pxyz(0.0, 0.0, BAR_HEIGHT)                       # bar center; bar runs along world y

GRIP = {"left": pxyz(0.062, -0.038, 0.0), "right": pxyz(0.062, 0.038, 0.0)}  # in the palm frame
GRIPAXIS = {"left": -nz(), "right": nz()}               # palm axis that should lie along the bar

# scenarios.py, Scenario.target(t)
hand = {"left":  PBAR + pxyz(0,  WIDTH, f["lz"]),       # left hand 0.22 m toward +y
        "right": PBAR + pxyz(0, -WIDTH, f["rz"])}       # right hand 0.22 m toward −y
```

* **The target** for each hand is a point on the bar's center line,
  `WIDTH = 0.22` m each side of the middle. `lz`/`rz` are 0 normally; the
  bar offset slider moves them up and down.
* **The point on the hand** that has to reach that target is `GRIP`. It is
  a fixed offset in the palm frame, sitting inside the curled fingers,
  where the bar's center goes. We track this point instead of the palm
  origin. That's why the Jacobian gets shifted (§27.5): the palm link's
  origin isn't on the bar.
* **The palm's orientation:** `GRIPAXIS` is the palm-frame axis that runs
  across the palm, through the fingers' curl. The grip error makes it
  parallel to world y, the bar. Left and right are mirrored, hence `−z`
  and `+z`.
* **The fingers** never enter the IK. `FINGERS` is a dict of fixed angles
  (the right hand mirrored with `* m`) that curls them around a bar of
  this radius. The node appends them to every `/joint_states`; without
  them, `robot_state_publisher` has no TF for the finger links and RViz
  doesn't draw them.
* **The bar you see** comes from `bars(f)`. It draws one 1.2 m cylinder
  when the grips are level, or two short ones, one through each hand's
  target, when the offset slider splits them. It's drawn from the same
  `lz`/`rz` the IK is given, so the bar is always where the hands are
  aimed.

### 27.3 Waypoints to a target, every tick (`scenarios.py`)

```python
FIELDS = ('x', 'y', 'z', "pitch", "sl", "sr", "lz", "rz")    # one column per field

# Scenario.__init__: each waypoint only lists what changes; the rest carries over
vals = dict(HANG, **EVEN)
for (t, wp) in waypoints:
    vals = dict(vals, **wp)
    self.T.append(t)
    rows.append([vals[f] for f in FIELDS])
self.P = np.array(rows)                                  # waypoints x 8 table

def vel(self, k, P):                                     # slope at waypoint k
    if k == 0 or k == len(T) - 1: return zeros           # ends: stop
    v = (P[k+1] - P[k-1]) / (T[k+1] - T[k-1])            # average of the two neighbors
    hold = (P[k] == P[k-1]) | (P[k] == P[k+1])
    return np.where(hold, 0.0, v)                        # a held value: stop there

def curve(self, t, P):
    t = t % self.period                                  # loop forever
    k = segment containing t
    return spline(t - T[k], T[k+1] - T[k], P[k], P[k+1], vel(k), vel(k+1))   # cubic, class's spline()
```

* **The waypoint table.** The whole motion is one table `P`: a row per
  waypoint, a column per field (pelvis x, y, z, pitch; the two
  shoulder-roll goals; the two grip heights). A scenario only writes what
  changes, so `PULL` doesn't repeat the grip fields.
* **One cubic per segment per column**, from the class `spline()` (the
  Trajectories notes' cubic with given end positions and velocities). The
  velocities come from `vel()`. Interior waypoints get the average of
  their neighbors' slopes, so the body flows through PULL and DIP. A held
  value gets 0, so the hold stays still (§19.3).
* **`target(t)`** turns the spline values into what the IK needs:

```python
return {"pd": PBAR + pxyz(x, y, z),        "vd": vxyz(xdot, ydot + ydot_ff, zdot),   # pelvis position
        "Rd": Roty(pitch),                 "wd": ny() * pitchdot,                    # pelvis lean
        "hand": hand, "vhand": vhand,                                                # grip targets (27.2)
        "qgoal": joint_goal(sl, sr),                                                 # joint goal (27.7)
        "bars": bars(f)}                                                             # for drawing
```

  The pelvis is placed relative to the bar (`PBAR + …`), so `z = −0.78`
  means 78 cm below the bar. The lean is a rotation about world y, so
  its angular velocity is `ŷ · pitch rate`.

### 27.4 The sliders, from the mouse to the waypoints (`node.py`, `scenarios.py`)

There are three layers: a window that only records numbers, a rate limit
in the node, and scenario methods that rewrite waypoint columns.

**1. The window (`Sliders`, `node.py`).** It's a Tk window in its own
thread, because Tk's `mainloop()` and ROS's `spin` both block forever:

```python
self.values = {k: start for (k, _, _, _, start) in specs}      # shared with the node
threading.Thread(target=self.run, daemon=True).start()         # daemon: dies with the node
...
s = tk.Scale(root, from_=lo, to=hi, resolution=0.01, orient="horizontal", variable=var,
             command=lambda v: self.values.__setitem__(key, float(v)))   # a move writes one float
```

The only thing shared between the threads is `values`, a dict of floats.
Each write replaces one entry in a single assignment, so the node never
reads half a value and no lock is needed. *Reset to start* sets every
slider and every `values[key]` back to its start. If Tk can't open (no
display), `ok` turns False and the node logs a warning and runs without
sliders.

**2. The rate limit (`TrajectoryNode.update`).** The node never uses the
window's number directly. It keeps its own copy and moves it toward the
window's value by at most 3 mm per tick:

```python
for k in self.knobs:
    d = np.clip(self.win.values[k] - self.knobs[k], -RATE * self.dt, RATE * self.dt)  # ≤ 0.3 m/s × 0.01 s
    self.knobs[k] += d
    rates[k] = d / self.dt                     # how fast it actually moved: used as feedforward
self.sc.knob(self.knobs, rates)
```

**3. Into the waypoints (`Scenario.knob` → `heights`, `offset`, `shift`).**

```python
def heights(self, bottom, top):                # bottom/top sliders
    self.P[self.bottom_waypoints, z] = bottom  # muscle-up: waypoints [0, 1, 8] are the hangs
    self.P[self.top_waypoints, z] = top        # [4, 5] are the supports

def offset(self, dz, dzdot=0.0):               # bar offset slider
    self.P[:, lz] = -dz/2                      # left bar down by half
    self.P[:, rz] = dz/2                       # right bar up by half: pelvis heights stay
    self.dzdot = dzdot                         # relative to the bars' midpoint

def shift(self, a, adot=0.0):                  # typewriter amplitude
    self.P[:, y] = a * self.yunit              # yunit = [0,0,0,0,+1,−1,+1,−1,0,0,0]
    self.ydot = adot
```

**4. Feedforward, in `target()`.** These lines keep `ẋ_d` the true
derivative of `x_d` while a slider moves:

```python
vhand = {"left":  vxyz(0, 0, fd["lz"] - self.dzdot/2),       # moving bar: hand target velocity
         "right": vxyz(0, 0, fd["rz"] + self.dzdot/2)}
u = self.curve(t, self.yunit[:, None])[0][0] if self.ydot else 0.0
"vd": vxyz(fd['x'], fd['y'] + self.ydot * u, fd['z'])        # y = A u(t)  →  ẏ = A u̇ + Ȧ u
```

The spline only knows how the waypoints change *in time*, not that the
slider is moving them. So the slider's own rate is added by hand. The
bottom and top sliders don't get this; the feedback covers it, with a
small lag only while dragging (§20.3).

**Likely follow-ups:**
* *"Why does each scenario list its own sliders?"* `sc.sliders` is
  `(key, label, lo, hi, start)` tuples. The window builds whatever the
  case lists, so the muscle-up gets three and the typewriter one, with
  no special cases in the node.
* *"How do launch arguments become slider starts?"* The launch file
  passes `bottom`, `top`, `offset`, `sideways` as strings (`''` = not
  given). `parse()` turns the given ones into floats, and `make()` keeps
  only the options the case's function takes (it checks the function's
  parameters with `inspect.signature`). So `offset:=` on the typewriter
  is simply ignored.

### 27.5 Forward kinematics and the hand Jacobian (`KinematicChain.py`, `G1.hand`)

**The chain (HW5, unchanged).** At startup, `KinematicChain(node,
"pelvis", "<side>_hand_palm_link", WAIST + ARM[side])` reads the URDF from
`/robot_description` and lists the steps from pelvis to palm. Each step
is a fixed transform `Tshift`, plus an axis `nlocal` if it's a joint. It
also checks that the joints it found are exactly the 10 we expect.
`fkin(q)` walks the steps:

```python
T = Teye()
for step in self.chain:
    T = T @ step.Tshift                                   # fixed offset from the URDF
    if revolute: T = T @ T_from_Rp(Rotn(step.nlocal, q[step.dof]), pzero())   # turn by the joint angle
    if joint:    p.append(p_from_T(T)); n.append(R_from_T(T) @ step.nlocal)   # joint position, axis (pelvis frame)
Jv[:, i] = cross(n[i], ptip - p[i]);  Jw[:, i] = n[i]     # revolute column
return (ptip, Rtip, Jv, Jw)                               # palm pose + 3x10, 3x10, in the pelvis frame
```

**Our additions, `G1.hand(s)`.** This turns a chain result into a world
grip point and a 6×23 Jacobian. It runs once per arm, separately:

```python
(p, R, Jv, Jw) = self.chains[s].fkin(self.qc[self.idx[s]])   # this arm's 10 angles only
r  = R @ GRIP[s]                                  # palm origin → grip point (pelvis frame)
p  = self.pc + self.Rc @ (p + r)                  # grip point in world
Jv = self.Rc @ (Jv - crossmat(r) @ Jw)            # shift to the grip point, then rotate into world
Jw = self.Rc @ Jw
Jh = np.zeros((6, N))
Jh[0:3, 0:3] = Reye()                             # pelvis moving at v moves the hand at v
Jh[0:3, 3:6] = -crossmat(p - self.pc)             # pelvis turning at ω moves the hand at ω × (p − p_c)
Jh[3:6, 3:6] = Reye()                             # ... and turns the hand at ω
Jh[:, [U[n] for n in CHAIN[s]]] = np.vstack((Jv, Jw))   # this chain's 10 columns
return (p, self.Rc @ R, Jh)
```

Line by line:

* `self.idx[s]` picks this arm's 10 angles (3 waist + 7 arm) out of the
  29 in `q_c`. **This is where the arms are computed separately.**
* `Jv − crossmat(r) @ Jw`: a point `r` away from the palm origin moves
  at `v + ω × r = v − r × ω`. `crossmat(r)` is the matrix `[r]×`.
* `Rc @ …`: the chain works in the pelvis frame. The pelvis is rotated by
  `R_c` in the world, so both columns rotate.
* The pelvis columns: differentiate `p = p_c + R_c(…)` with the pelvis
  moving. `−crossmat(p − p_c) @ ω` is `ω × (p − p_c)`.
* `Jh[:, U[...]]` places the 10 columns. The waist's 3 columns are in
  **both** hands' Jacobians, because the waist moves both. The other
  arm's 7 columns stay zero.
* `fkin()` calls this for both sides into `self.hands`, once per tick
  after integrating. So the Jacobian used in a step is at the current
  `q_c`.

### 27.6 The errors, stored for the next tick (`G1.error`)

```python
egrip = [np.concatenate((ep(tg["hand"][s], p),                          # grip point: target − actual (3)
                         PERP @ cross(R @ GRIPAXIS[s], ny())))          # palm axis vs bar (2)
         for (s, (p, R, _)) in self.hands.items()]
self.err = {"grip": np.concatenate(egrip),                              # 10
            "torso": np.concatenate((ep(tg["pd"], self.pc), eR(tg["Rd"], self.Rc)))}   # 6
```

* `ep` is `p_d − p`; `eR` is the class's rotation error.
* The palm axis error is `a × ŷ`. It's zero when the axis lies along the
  bar, and it has no y component, so `PERP` (rows x and z) keeps both
  meaningful numbers (§4.3).
* As in the lecture's IK, the error is computed **after** the step and
  used in the **next** step: `ẋ_r = ẋ_d + λ e(t_{k−1})`.

### 27.7 Building the rows (`G1.step`, first half)

```python
Jgrip  = vstack([Jh[0:3]; PERP @ Jh[3:6]] per hand)                 # 10 x 23
xrgrip = [vhand_s, 0, 0 per hand] + lam * err["grip"]               # bar velocity fed forward

et = [v * min(1, emax / |v|) for v in (position error, rotation error)]   # torso cap, each part ≤ 0.10
Jtor  = np.eye(6, N)                                                # pelvis v, ω ARE unknowns 0–5
xrtor = [vd, wd] + lam * et

Jwst  = np.eye(N)[[U[n] for n in WAIST]]                            # 3 rows picking the waist columns
xrwst = lam * (0 - q_waist)                                         # drive the waist to 0

qgdot = [0]*6 + lams * kgoal * (qgoal - qc)[IUP]                    # joint goal, 23 long
```

* **The torso Jacobian is just an identity block**, because the torso
  task is the pelvis pose and the pelvis velocity is the first 6 entries
  of the unknown. Same idea for the waist: rows of the identity.
* **The cap** scales the error vector down to length 0.10 when it's
  longer. It keeps the direction and only limits how hard the feedback
  pulls. Position and rotation are capped separately (m vs rad).
* **The joint-goal gains** are built from the joint names in `__init__`:

```python
self.kgoal = np.array([KROLL if "shoulder_roll" in n else KYAW if "shoulder_yaw" in n else
                       KELBOW if "elbow" in n else 0.0 if "shoulder" in n else 1.0 for n in UPPER])
```

  That gives roll 3, yaw 1, elbow 0.1, shoulder pitch 0 (the only
  "shoulder" left), and 1 for the waist and wrists. `joint_goal()` in
  `robot.py` gives the goal angles: wrist roll ±1.2, wrist pitch −0.45,
  elbow 0 (bent 90°), shoulder roll the scenario's `sl`/`sr` (tuck 0.20),
  everything else 0.

### 27.8 The solve (`G1.solve`, `dinv`)

```python
def dinv(J, gamma):
    return J.T @ np.linalg.inv(J @ J.T + gamma**2 * np.eye(len(J)))   # J^T (J J^T + γ² I)^-1

def solve(self, Jp, xrp, Jt, xrt, qgdot):
    Jtinv = dinv(Jt, self.gammat)                                     # γ_t = 0.05
    qsdot = Jtinv @ xrt + (np.eye(N) - Jtinv @ Jt) @ qgdot            # everything, goal in what's left
    fast = max(np.abs(qsdot[6:]).max(), norm(qsdot[0:3]), norm(qsdot[3:6]))
    if fast > self.vmax:
        qsdot = qsdot * self.vmax / fast                              # speed cap: scale, keep direction
    Jpinv = dinv(Jp, self.gamma)                                      # γ_p = 0.02
    return Jpinv @ xrp + (np.eye(N) - Jpinv @ Jp) @ qsdot             # grip first, qsdot in its null space
```

* `dinv` inverts `J Jᵀ` (19×19 or 10×10), never `Jᵀ J` (23×23). With
  more columns than rows that's the right side, and `γ² I` keeps it
  invertible even at a singularity.
* Two lines, each the lecture's primary/secondary formula. The first's
  answer becomes the second's "secondary" (§8.2).
* The speed cap scales the whole `q̇_s` by one number, so its direction
  (and so what it's trying to do) doesn't change. It is applied before
  the primary line, so it never slows the grip.

### 27.9 Joint limits as extra primary rows (`G1.step`, the loop)

```python
lock = {}
for _ in range(8):
    Jlim = rows of the identity for each joint in lock                # 1 x 23 per locked joint
    Jp,  xrp = [Jgrip; Jlim],  [xrgrip; lock rates]
    Jt,  xrt = [Jp; Jtor; Jwst], [xrp; xrtor; xrwst]
    qcdot = self.solve(Jp, xrp, Jt, xrt, qgdot)
    for (n, rate) in lock.items(): qcdot[U[n]] = rate                 # locked joints exactly at their rate
    qn = qc[IUP] + dt * qcdot[6:]                                     # where each joint would land
    new = {n: (limit - qc[i]) / dt  for each unlocked joint with qn outside [QLO, QHI]}
    if not new: break
    lock.update(new)
```

* Solve; predict where each joint lands after this tick. For any joint
  that would pass a limit, add a primary row that says "this joint moves
  at exactly the speed that lands it **on** the limit", then solve again.
  Usually the first solve is fine and the loop runs once.
* The rows go in the **primary**, with the grip, so nothing below can
  push a joint past a limit. They also go in task t, because task t
  contains the primary rows.
* `qcdot[U[n]] = rate` sets it exactly afterwards, because the damped
  inverse only gets *close* to a row's target.
* 8 rounds is a safety limit (each round adds at least one joint). The
  elbow at the 1.30 lock goes through this same mechanism, and
  `out["locked"]` reports it to the node for the terminal message.

### 27.10 Integrating and publishing (`G1.step` end, `TrajectoryNode.update`)

```python
qdot = np.concatenate((qcdot[0:6], np.zeros(len(JOINTS))))    # 35 long, legs 0
qdot[[6 + i for i in IUP]] = qcdot[6:]                         # put the 17 back in their places
self.pc = self.pc + self.dt * v
self.Rc = Rotn(w / |w|, |w| * self.dt) @ self.Rc               # exact rotation about ω
self.qc = self.qc + self.dt * qdot[6:]
self.fkin(); self.error(tg)                                    # for the next tick
```

Then the node publishes:
* the `world → pelvis` TF from `Rc`, `pc` (the floating base is ours to
  broadcast);
* `/joint_states`: the 29 `qc` plus the 14 finger constants. From those,
  `robot_state_publisher` produces every link's TF below the pelvis;
* `/pose` and `/twist`: the *desired* pelvis motion (for the plots);
* the bar markers, cylinders rotated by `Rotx(π/2)` so they lie along y.

`Rotn` keeps `R_c` an exact rotation; adding `dt [ω]× R` each tick would
slowly stop being one (§12).

### 27.11 Getting onto the bar at startup (`G1.__init__`)

```python
self.pc, self.Rc = target["pd"], target["Rd"]                 # pelvis exactly at the t = 0 target
self.qc = target["qgoal"]                                     # joints at their goal ...
shoulder pitch = -2.8, shoulder roll = ±0.2, elbow = 0.5      # ... except arms raised overhead
still = dict(target, vd=0, wd=0, vhand=0)                     # a target that doesn't move
self.fkin(); self.error(still)
for _ in range(300):
    self.step(still, lam=1/dt)                                # Newton–Raphson
```

With `λ = 1/dt` the step asks to remove the **whole** error in one tick
(`dt · λ e = e`). That is a Newton–Raphson step built from the same
`step()`, so the start obeys the same priorities and limits. The
arms-up guess decides which solution it lands on (which way the elbows
point, which way the palm axis faces), and that one is kept for the whole
motion (§13).

### 27.12 The terminal messages (`first_limit`, `node.py`)

**The exact condition for "out of reach".** The terminal prints
`<side> arm straight (elbow at the lockout): out of reach` on a tick when
**that arm's elbow joint is in the `lock` list `step()` returns**, and the
message hasn't already been printed for that arm in the current loop.

An elbow gets into `lock` in the joint-limit loop (§27.9) when the
solved velocity would carry it **past its limit within this tick**:

```python
# ik.py, step(): predicted angle after this tick, for every upper-body joint
qn = self.qc[IUP] + self.dt * qcdot[6:]
# joint n is locked if qn is outside [QLO, QHI] (1e-9 tolerance)
#   elbow: QHI = ELBOW_LOCK = 1.30 (we replaced the URDF's 2.09), QLO = −1.05 (URDF)
return {"qdot": qdot, "locked": sorted(lock)}

# node.py, first_limit(): called every tick with out["locked"]
if f"{s}_elbow_joint" in locked and s not in straight:
    straight[s] = t
    msgs.append(f"{s} arm straight (elbow at the lockout): out of reach")
```

In words: **the IK wanted to straighten the elbow beyond 1.30 rad this
tick.** That only happens when the hand-to-shoulder distance the targets
ask for is more than a locked-straight arm gives, which is why we call it
"out of reach".

Details worth knowing if pressed:

* **It's a stand-in, not a distance check.** Nothing in the code compares
  the target against the arm's length. "Elbow pushed against the 1.30
  lock" is our signal for "the arm is as straight as we allow and still
  needs more". It's the right signal for the hang and support, since
  that's how those run out of reach.
* **It fires on the push, not on the angle.** An elbow resting at 1.30
  isn't locked if the solve wants to bend it back; it's only in `lock` on
  ticks when the solve would carry it past.
* **Only once per arm per loop.** `straight` (and `seen`) are cleared when
  the loop time wraps to 0 (`tloop < dt` in `update()`). So you get at
  most one line per arm per 13 s loop, with the loop time when it first
  happened.
* **The other message**, `<side> arm: <joint> at its limit`, prints for
  the first joint of that arm to enter `lock` each loop, whichever it is
  (also printed when it's the elbow).
* **The typewriter doesn't say "out of reach".** It runs out on the wrist
  roll limit, so the terminal shows e.g. "left arm:
  left_wrist_roll_joint at its limit" instead (§21.3).
* **Quirk:** the check is "elbow in `lock`", so the elbow reaching its
  *other* limit, the URDF's −1.05 (bent much more than 90°), would print
  the same message. Our motions never bend the elbow that far, so in
  practice it only means the 1.30 lock.

The message appearing (or not) is how we found the edge of reach (§15.2).

### 27.13 Implementation questions they might ask

* **"Where exactly is the priority in the code?"** In `solve()`. The last
  line is the grip with `q̇_s` projected into its null space, so `q̇_s`
  can only use motions that don't change the grip.
* **"Where do the two arms come together?"** `hand()` per arm puts each
  arm's 10 columns into 23-wide rows. `step()` stacks both hands into
  `Jgrip`, and one `solve()` call handles both.
* **"How does the IK know where the hands go?"** `target()` returns
  `tg["hand"]` (points on the bar, ±0.22 m) and `tg["vhand"]`. `error()`
  compares them with the FK grip points.
* **"How did you implement the sliders without touching the IK?"** They
  only write numbers into the waypoint table `P` (`heights`, `offset`,
  `shift`) and two feedforward rates. `G1` never reads a slider.
* **"What happens if a slider jumps?"** The node's copy moves 3 mm per
  tick at most (`np.clip` in `update()`), so the target is continuous.
* **"Where are the joint limits?"** `LIMITS` in `robot.py`, copied from
  the URDF, elbow upper limit replaced by `ELBOW_LOCK`. They're enforced
  in the `lock` loop in `step()`.
* **"Why is the leg data published if they never move?"** RViz needs a
  value for every joint to draw the robot, so they're sent as 0.
* **"What runs at 100 Hz and how is time kept?"** A ROS timer at
  `dt = 0.01`. `t` is advanced by exactly `dt` each callback (not read from
  the clock) so the trajectory doesn't jitter.
* **"How would you add a new case?"** Write a function in `scenarios.py`
  that returns a `Scenario` with its waypoints (and sliders, if any), and
  add it to `SCENARIOS`. Nothing in `ik.py` or `node.py` changes.
