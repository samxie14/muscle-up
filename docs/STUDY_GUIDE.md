# G1 Muscle-up: Study Guide

The two sections they'll quiz hardest come first: **A. Key questions they
will certainly ask** and **B. The sliders** (both also right under the
script in [`PRESENTATION.md`](PRESENTATION.md)). Everything after that is
the detail behind them, section by section.

## A. Key questions they will certainly ask

These are the four things the presentation instructions say to be ready
for (DOFs/tasks/Jacobians, FK and Jacobians, the IK and its priorities,
tuning), plus the few that follow from them. Say the **bold sentence**
first, then back it with a number. This is the same list as right under
the script in [`PRESENTATION.md`](PRESENTATION.md); § numbers point to the
sections further down this guide.

### Q1. Which DOFs, and how many?

**35 on the robot, 23 in the IK.** 6 for the floating pelvis (v, ω) plus 29
joints: 12 legs, 3 waist, 7 per arm. The 14 finger joints are published at
fixed angles that wrap the bar. The IK solves
`q̇_c = [v (3), ω (3), waist (3), left arm (7), right arm (7)]`, N = 23.
The legs don't move either hand or the pelvis frame, so their columns are
zero in every task Jacobian; we leave them out and publish them at 0.
The pelvis has to be in: the hands are what's fixed, so the body only moves
because the pelvis moves (§4).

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
the bar in the transition (§8).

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
the first 6 unknowns. `J_grip` is never singular (σ_min ≈ 0.20, even with
straight arms) because the pelvis columns can always move the hands; the
straight-arm singularity lives in `J_t` (§6, §14).

### Q4. How do you calculate forward kinematics?

**Our HW5 `KinematicChain`, one chain per hand: pelvis → waist (3) → arm
(7) → palm.** At startup it walks the URDF from the palm back to the pelvis
and stores each joint's fixed shift and axis. `fkin(q)` multiplies
`T = T · Tshift · Rot(n, q_i)` down the chain, recording each joint's
position `p_i` and axis `n_i`, and returns the palm `(p, R)` in the pelvis
frame. The world grip point is then `p = p_c + R_c (p_palm + R · GRIP)`,
where `(p_c, R_c)` is the pelvis pose we integrate ourselves (§5).

### Q5. How do you calculate the Jacobian?

**The chain gives columns `n_i × (p_tip − p_i)` and `n_i`; we make two
changes.** (1) The bar doesn't pass through the palm origin, so shift to
the grip point: `Jv_grip = Jv − [r]× Jw`, with `r = R · GRIP` (a point on
a rotating body moves at `v + ω × r`). (2) The pelvis floats: differentiate
`p = p_c + R_c (…)` with the pelvis moving at (v, ω) to get the `I₃` and
`−[p − p_c]×` pelvis columns, and rotate the chain columns into world with
`R_c`. The chain's 10 columns go to the waist and that arm; the other arm's
are zero (MKC: chains from a common root) (§6).

### Q6. Which IK, and what equations?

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
guess (§10, §14, §15).

### Q7. How do you prioritize or weight the tasks?

**Strict priority, not weights: grip (and joint limits) first, torso and
waist second, joint goal last.**

* **Why the grip first:** a hand off the bar means the robot falls; a torso
  a few cm off its path is just a slightly different muscle-up.
* **When everything is reachable** the second line changes nothing: task t
  already contains the grip rows, so `q̇_s` already meets them and
  `q̇_c ≈ q̇_s`.
* **When the torso target is out of reach**, damped least squares would
  split the error between torso and hands. The second line puts the hands
  back, so the torso takes all of it. Measured at a −0.95 hang: hands
  0.4 mm, torso 170 mm short. Without the second line: hands 54 mm off.
* **Why the grip rows are in task t too:** so the secondary picks a torso
  motion the hands can follow. Without them the torso missed by up to
  76 cm in the normal motion.
* **Our first version used equal weights** (one solve): the hands slid
  126 mm along the bar at a −1.00 hang. That's why we went to priorities.
* **Weights exist only inside the joint goal:** `K` = 3 shoulder roll
  (elbows tucked), 1 shoulder yaw, wrists and waist, 0.1 elbow (bend back,
  but don't fight the press), 0 shoulder pitch (left to the tasks) (§10,
  §11).

### Q8. Are the tasks always achievable? How do you handle conflicts?

**No, and on purpose: the sliders make the torso target unreachable.** The
grip always wins and the torso stops at the edge of reach, then recovers
when the target comes back (next loop identical to normal, to 1e-11 rad).
The only thing we can't handle is a target that makes the **grip** itself
impossible: hand spacing past about 0.90 m. So that slider stops at 0.85
(§17).

### Q9. What singularities, and how do you handle them?

**A straight arm: no joint can move the hand farther from the shoulder.**
The smallest σ of `J_t` is 0.022 at the default hang and 0.0059 at −0.95.
Seven pieces handle it. From class: the damped inverse, primary/secondary,
the bent-elbow goal (Set 7 3(c)). Ours, because class never had a target
that *stays* out of reach: the elbow lock at 1.30 rad (straight is 1.45,
the URDF allows 2.09 = bent backwards), the torso error cap, the speed cap,
and the slider rate limit. Each one, taken out, breaks something we
measured (§17.3).

### Q10. How did you tune the parameters?

**Start from the class values, then sweep each one offline and pick it
from measured numbers.** A test script runs our own IK, scenarios and
update loop without ROS and records, every tick, the grip error, torso
error, fastest joint and velocity reversals (our count of chatter).

| Parameter | Value | How we picked it |
|---|---|---|
| λ | 20 /s | hw5/hw6 solutions; 50 ms time constant |
| λ_s | 5 /s | Set 7 |
| γ_t | 0.05 | Set 7 3(b). Smaller chatters (no damping: 1135 reversals per loop at −0.95); 0.1 already lags the normal torso 42 mm, 0.2 lags 95 mm |
| γ_p | 0.02 | the grip Jacobian is never singular, so small damping keeps the grip nearly exact |
| e_max | 0.10 | swept 0.02–0.20 with every slider at its extreme: the largest value with no oscillation (0.15 → 2924 reversals) |
| v_max | 2.5 | just above the normal motion's 2.30 rad/s peak, so it never acts normally (1.5 → 48 mm lag) |
| elbow lock | 1.30 rad | 99.7 % of full reach *(hand calc)*; at 1.45 the elbow can get stuck |
| K elbow | 0.1 | enough to bend the arm back after straight, not enough to fight the press |
| BOTTOM, TOP | −0.78, +0.19 | measured edges of reach: arms as straight as they get with nothing locked |
| slider rate | 0.3 m/s | the normal motion's own peak pelvis speed |

### Q11. How do you generate the trajectory and timing?

**Only the pelvis is planned: four waypoints (HANG, PULL, DIP, SUPPORT),
cubic splines, a 13 s loop.** Interior waypoints get the average of their
neighbors' slopes so the body flows through PULL and DIP; holds and the
ends get zero velocity. Pelvis x is chosen to keep the center of mass
within about 2.4 cm of the bar's vertical plane (§16).

### Q12. What's from class and what's yours?

**From class:** `ẋ_d + λe`, the damped inverse, primary/secondary, joint
goal and bent-elbow goal, extra task rows, chains from a common root, HW5
`KinematicChain`, cubic splines, Newton–Raphson. **Ours:** the floating
pelvis as 6 unknowns, the 5-row grip with free roll, nesting the
primary/secondary formula twice, joint limits as primary rows, the elbow
lock, the two caps, the sliders with their rate limit and feedforward
(§21, `REFERENCE_CHECK.md`).

---

## B. The sliders: how they work and why they're valid

Expect a lot of questions here. The short answer: **the sliders only move
the target; the IK never knows they exist.** They are a user input to the
trajectory generator, rate-limited so the target stays smooth, with its
velocity fed forward so `ẋ_d` is still the true derivative of `x_d`.

### What each slider does

| Slider (case) | Range | Start | What it rewrites | Edge case it aims at |
|---|---|---|---|---|
| bottom (muscle-up) | −1.20 to −0.50 | −0.78 | pelvis z at the 3 HANG waypoints | straight arms at the hang |
| top (muscle-up) | −0.05 to +0.60 | +0.19 | pelvis z at the 2 SUPPORT waypoints | arms locked out in support |
| bar offset dz (muscle-up) | ±0.40 | 0 | every waypoint: left grip z = −dz/2, right grip z = +dz/2 | one arm runs out before the other |
| hand spacing w (muscle-up) | 0.25 to 0.85 | 0.44 | every waypoint: each grip at w/2 from center | arms tilt out, reach shrinks |
| side to side A (typewriter) | 0 to 0.40 | 0 | pelvis y = A × (0, 0, 0, 0, +1, −1, +1, −1, 0, 0, 0) per waypoint | wrist roll limit |

### How they work, every 10 ms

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
   (`heights`, `offset`, `spacing`, `shift`) and stores the rates.
4. `Scenario.target(t)` splines the updated waypoints into `x_d`, `ẋ_d`,
   and adds the slider rates to `ẋ_d`.
5. `G1.step()` runs exactly as it would for a fixed trajectory.

### Why it's valid to use them

1. **The IK only ever sees `(x_d, ẋ_d)`.** Every task is still
   `ẋ_r = ẋ_d + λe`. Whether the target comes from a fixed spline or a
   spline whose waypoints are being moved makes no difference to the math.
   The instructions ask about "user or random inputs": this is ours.
2. **The target stays continuous, with bounded speed.** Without the rate
   limit, one mouse move can jump a slider 0.5 m: a step in `x_d`. For the
   offset and spacing that's a step in the **grip** target, which is
   primary and uncapped. Measured with every slider jumped at once: hands
   58 cm off the bar, 223 rad/s. With the limit, a target never moves
   faster than 0.3 m/s, which is the normal muscle-up's own peak pelvis
   speed. So a drag never asks for anything faster than the motion we
   already verified.
3. **`ẋ_d` stays the true derivative of `x_d`** (feedforward):
   * spacing: grip y = ±w/2, so `ẋ_d` gets `±ẇ/2`;
   * offset: grip z = ∓dz/2, so `ẋ_d` gets `∓ḋz/2`;
   * typewriter: `y = A u(t)`, so `ẏ = Ȧ u + A u̇`; the spline gives
     `A u̇`, we add `Ȧ u`;
   * bottom and top: not fed forward (the slider moves one waypoint and its
     effect on z(t) depends on the spline). The feedback absorbs it: at most
     about `0.3 / λ = 15 mm` of lag, and only while you drag *(hand calc)*.

   Without feedforward a bar moving at 0.3 m/s would trail by 15 mm.
4. **They're how we test the edge cases on demand.** Each slider aims at
   one limit (last column of the table). Instead of a separate hard-coded
   "too low" case, one slider sweeps from in reach, through the
   singularity, to 42 cm past it and back, live, so you also see the
   recovery.
5. **The ranges are measured, not arbitrary.** The starts are the measured
   edges of reach. Each end is either measured (where chatter starts, or
   where the grip becomes impossible) or set well past reach to show that
   the size of the impossible request doesn't matter: a −0.95 and a −3.0
   hang behave the same (§19.4).
6. **No hidden state.** After *reset to start*, every full loop is
   identical to the normal muscle-up (to 1e-11 rad).
7. **Thread safety.** Tk writes and the node reads a dict of floats; each
   value is replaced in one assignment, so no lock is needed. If Tk can't
   open, the node logs a warning and runs at the start values.

### Slider questions they might ask

* **"Isn't moving the target cheating?"** **No: the IK's job is to follow
  whatever target it gets, and the sliders let us give it targets it
  *can't* reach.** The point is that the hands never leave the bar anyway.
* **"What if I drag mid-motion?"** The waypoints change now. The spline at
  the current time moves by at most 3 mm per tick, and the feedforward and
  feedback track it. Only the segments that touch the moved waypoints
  change.
* **"What if I yank it?"** It still moves at 0.3 m/s: bottom −0.78 to
  −1.20 takes 1.4 s *(hand calc)*.
* **"Why 0.3 m/s?"** The normal muscle-up's peak pelvis speed (in the
  press, t ≈ 5.5 s).
* **"Why a clip, not a filter?"** The IK only needs a continuous target
  with bounded speed and a matching `ẋ_d`. A clip gives exactly that with
  a known worst-case speed; a filter would also work.
* **"Does the bar really move?"** For offset and spacing the grip targets
  move, and the bars are drawn from them. To the IK it's a moving bar,
  tracked with its velocity fed forward.
* **"How do you know it's out of reach?"** The terminal prints "arm
  straight (elbow at the lockout): out of reach" once per loop, and in RViz
  the arms are straight and the torso stops short.
* **"Why does hand spacing stop at 0.85?"** Past about 0.90 m the hands
  can't both reach the bar for any pelvis pose, so the primary itself is
  impossible and nothing lower can take the error (§17.6).

---

## About this guide

How every piece of the final code works, with every formula and number
explained, so either of us can walk through any part of it when quizzed.
It describes **only the current code** in `muscleup/`.

Notation follows the lecture notes: Inverse Kinematics (**IK**),
Generalized Inverse (**GI**), Multiple Kinematic Chains (**MKC**),
Trajectories (**Traj**), and Set 7. What is from class and what is ours is
marked throughout. The complete side-by-side check is
[`REFERENCE_CHECK.md`](REFERENCE_CHECK.md).

**Where every number comes from.** Three kinds:

1. **Set in the code**: gains, limits, waypoints, slider ranges.
2. **Measured offline**: every other number unless marked. A test script
   (written by Claude; not in the repo or the package) runs the package's
   own `G1`, scenarios and the node's update loop, including the slider
   rate limit, with stand-ins for ROS. It records every 10 ms tick: the
   grip error, the torso error, joint speeds, the biggest one-step jump,
   **velocity reversals** (a joint whose velocity changes sign between two
   ticks while both are faster than 0.05 rad/s, i.e. chatter), which joints
   sit on a limit, and whether one loop repeats the previous one. Unless
   stated, a number is the worst value over the second 13 s loop.
3. **Hand calc**, marked *(hand calc)*: worked out from other numbers with
   a formula, e.g. `λ · emax = 20 × 0.10 = 2 m/s`.

**Contents**

* [A. Key questions they will certainly ask](#a-key-questions-they-will-certainly-ask)
* [B. The sliders: how they work and why they're valid](#b-the-sliders-how-they-work-and-why-theyre-valid)

1. [The project in one minute](#1-the-project-in-one-minute)
2. [The code at a glance](#2-the-code-at-a-glance)
3. [Frames and directions](#3-frames-and-directions)
4. [Degrees of freedom](#4-degrees-of-freedom)
5. [Forward kinematics: `KinematicChain`](#5-forward-kinematics-kinematicchain)
6. [The hand Jacobian: grip point and floating base](#6-the-hand-jacobian-grip-point-and-floating-base)
7. [Tasks and the reference velocity](#7-tasks-and-the-reference-velocity)
8. [The grip: 5 constraints per hand](#8-the-grip-5-constraints-per-hand)
9. [The damped inverse](#9-the-damped-inverse)
10. [Primary and secondary: why the hands win](#10-primary-and-secondary-why-the-hands-win)
11. [The joint goal and the 7th DOF](#11-the-joint-goal-and-the-7th-dof)
12. [Joint limits and the elbow lock](#12-joint-limits-and-the-elbow-lock)
13. [The two caps](#13-the-two-caps)
14. [One IK step, line by line](#14-one-ik-step-line-by-line)
15. [The start: Newton–Raphson](#15-the-start-newtonraphson)
16. [The trajectory: waypoints and splines](#16-the-trajectory-waypoints-and-splines)
17. [Singularities: out of reach and back](#17-singularities-out-of-reach-and-back)
18. [The two demos: what they show, measured](#18-the-two-demos-what-they-show-measured)
19. [The ROS side: node, slider window, RViz](#19-the-ros-side-node-slider-window-rviz)
20. [How we measured, and how it relates to class](#20-how-we-measured-and-how-it-relates-to-class)
21. [From class vs ours](#21-from-class-vs-ours)
22. ["Walk us through X": spoken answers](#22-walk-us-through-x-spoken-answers)
23. [More quiz questions and answers](#23-more-quiz-questions-and-answers)
24. [Symbols, gains, and where they live](#24-symbols-gains-and-where-they-live)

---

## 1. The project in one minute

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
  can reach, split the bar into two uneven bars, and widen the grip. When a
  target is out of reach, **the hands stay on and the torso gives way**,
  smoothly, and it recovers when the target comes back.

Two demos: the **muscle-up with sliders** and the **typewriter** (a pull-up
that swings side to side along the bar).

---

## 2. The code at a glance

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

## 3. Frames and directions

| Frame / thing | Where | Notes |
|---|---|---|
| `world` | floor, below the bar | **x** forward (the way the robot faces), **y** to the robot's left (along the bar), **z** up |
| bar | `PBAR = (0, 0, 1.6)`, along world y, radius 1.6 cm | with a bar offset: two short bars, right at +dz/2, left at −dz/2 |
| hand spots | `PBAR ± 0.22 ŷ` (left +, right −) | 0.44 m apart by default; the spacing slider changes this |
| `pelvis` | floating, `g1.pc`, `g1.Rc` | root of both kinematic chains |
| `*_hand_palm_link` | tip of each chain | left palm's −z, right palm's +z lie along +ŷ when gripping |
| grip point | palm frame + `GRIP = (0.062, ∓0.038, 0)` | where the bar's **center line** passes through the hand |

All waypoint positions are **relative to the bar** (the bars' midpoint):
pelvis z = −0.78 means 0.78 m below the bar, at world z = 0.82.

| Axis | Points | In the motion | Rotation about it | Sliders on it |
|---|---|---|---|---|
| x | forward | the body swings behind the bar (x ≈ −0.1) to get the chest over | roll (not used, held 0) | — |
| y | robot's left, along the bar | hands at ±0.22; typewriter swings to +A (left) then −A | **pitch**: + leans forward | typewriter amplitude, hand spacing |
| z | up | pelvis −0.78 in the hang, +0.19 in support | yaw (not used, held 0) | bottom, top, bar offset |

Side view (`muscleup_side.rviz`) looks along y: you see x and z. Front view
(`muscleup.rviz`) looks along x: you see the sideways (y) motion.

---

## 4. Degrees of freedom

### 4.1 The count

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

### 4.2 What we specify and what's left

| Rows | Count |
|---|---|
| grip, 5 per hand (primary) | 10 |
| torso: pelvis position + orientation | 6 |
| waist held straight | 3 |
| **task t total** | **19** |
| left for the joint goal | 23 − 19 = **4**, i.e. 2 per arm |

The 2 spare DOFs per arm: the **elbow swivel** (elbow circling the
shoulder–wrist line, the "7th DOF") and **roll about the bar**. The joint
goal (§11) picks them.

### 4.3 Which DOFs actually matter ("that's a lot to solve for")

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
  when the grip needs it (0.05 rad with the bars 0.20 apart).
* **Arms: needed.** 7 joints for 5 grip constraints: 2 spare per arm.

---

## 5. Forward kinematics: `KinematicChain`

`KinematicChain.py` is the HW5 code, line for line the same as the hw5
solution (`KinematicChainSol.py`). One chain per hand: `pelvis → waist (3) → arm (7) → palm`.
The waist is shared by both chains.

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

---

## 6. The hand Jacobian: grip point and floating base

`G1.hand(s)` in `ik.py` turns the chain's palm data into the grip point's
world position and a 6×23 world Jacobian.

**Step 1: palm → grip point.** The bar doesn't pass through the palm
origin, it passes through `GRIP[s]` (palm frame). In the pelvis frame the
offset is `r = R · GRIP[s]`. A point fixed in a rotating body moves at
`v + ω × r`:

```
p_grip = p_palm + r
v_grip = Jv q̇ + (Jw q̇) × r = (Jv − [r]× Jw) q̇          (a × b = −b × a = −[b]× a)
```

so `Jv_grip = Jv − crossmat(r) @ Jw`; `Jw` is unchanged (the hand rotates as
one body).

**Step 2: pelvis frame → world, with the pelvis moving.** The world grip
point is `p = p_c + R_c (p_palm + r)`. Differentiate with the pelvis
moving at (v, ω):

```
ṗ = v + ω × (p − p_c) + R_c Jv_grip q̇
ω_hand = ω + R_c Jw q̇
```

As a matrix (`a × b = −[b]× a`):

```
             pelvis v    pelvis ω             this chain's 10 joints     other arm (7)
J_hand = [     I       −[p − p_c]×            R_c Jv_grip                   0      ]   v rows
         [     0           I                  R_c Jw                        0      ]   ω rows
```

The chain's 10 columns go to `U[name]` for the waist and that arm; the other
arm's columns are zero. This is MKC §3 Step 1 (expand each chain to the
full joint list with zero columns). The pelvis columns are the rigid-body
velocity formula of MKC Step 2, with the pelvis as the moving frame. Making
the pelvis itself an unknown is **ours** (the notes only combine chains
relative to each other).

**Why the grip Jacobian is never singular.** The pelvis columns alone can
translate and rotate both hands any way. Singular values of `J_grip` (10×23)
run from 3.0 down to 0.20 at the hang, and are still 3.0 to 0.196 with the
arms straight.

---

## 7. Tasks and the reference velocity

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

**Error functions** (`TransformHelpers`, IK §4/§7):

* `ep(p_d, p) = p_d − p`.
* `eR(R_d, R) = ½ Σᵢ R[:, i] × R_d[:, i]`: the rotation vector (axis ×
  sin angle) that turns R onto R_d.
* The grip's orientation error is `PERP @ (a × ŷ)` (§8).

**Why the torso Jacobian is just `[I₆ 0]`:** the pelvis's own velocity *is*
the first 6 entries of `q̇_c`.

**Feedforward vs feedback.** `ẋ_d` is the spline's velocity (and the
sliders' rates, §16.5). `λe` corrects drift. If the rows are met,
`ė = ẋ_d − J q̇ = −λe`, so `e(t) = e(0) exp(−λt)`. With **λ = 20 /s**
(as in the hw5/hw6 solutions; IK §3.2 suggests 0.1/dt = 10) the time
constant is 50 ms.

**The stored error.** `step()` integrates, then calls `fkin()` (forward
kinematics at the new `q_c`) and `error(target)`, storing
`self.err = {'grip', 'torso'}` for the next tick, exactly as IK §5 steps
5–8.

---

## 8. The grip: 5 constraints per hand

### 8.1 What they are

| # | Constraint | Error | Jacobian row |
|---|---|---|---|
| 1–3 | grip point on its spot on the bar (x, y, z) | `ep(p_hand_target, p)` | `Jh[0:3]` (v_x, v_y, v_z) |
| 4 | palm axis doesn't tilt about world x | `(a × ŷ)_x` | `Jh[3]` (ω_x) |
| 5 | palm axis doesn't tilt about world z | `(a × ŷ)_z` | `Jh[5]` (ω_z) |
| free | **roll about the bar (world y)** | — | `Jh[4]` (ω_y) **dropped** |

### 8.2 The code

```python
GRIPAXIS = {"left": -nz(), "right": nz()}   # robot.py: palm axis that lies along the bar
PERP = np.vstack((nx(), nz()))              # [[1,0,0],[0,0,1]]: keep world x and z rows

# ik.py step(): the rows
Jgrip = np.vstack([np.vstack((Jh[0:3], PERP @ Jh[3:6])) for (_, _, Jh) in self.hands.values()])

# ik.py error(): the error, stored for the next tick
egrip = [np.concatenate((ep(tg["hand"][s], p), PERP @ cross(R @ GRIPAXIS[s], ny())))
         for (s, (p, R, _)) in self.hands.items()]
```

### 8.3 Why `a × ŷ` is the right error

* `a = R · GRIPAXIS[s]` is the palm axis in world; we want `a = ŷ`.
* `a × ŷ` points along the axis you'd rotate about to turn `a` onto `ŷ`,
  with length sin(angle). That's the same kind of quantity as `eR`
  (axis × sin angle), with "current × desired" in the same order, so it
  pairs with ω in `J q̇ = λe`.
* Rotating at ω changes `a` at `ω × a`. Only ω perpendicular to `a ≈ ŷ`
  (ω_x, ω_z) changes it; spinning about ŷ doesn't. That's the roll freedom.
* `a × ŷ` is perpendicular to ŷ, so its y component is always 0.

### 8.4 What `PERP` does, twice

1. `PERP @ cross(...)` keeps the 2 meaningful error components.
2. `PERP @ Jh[3:6]` keeps the ω_x, ω_z rows. Without the ω_y row, roll about
   the bar is in the **null space**, free for the IK to use.

All rows are in **world** coordinates, and the bar is the world y axis, so
"drop ω_y" means exactly "allow rotation about the bar", whatever the
hand's orientation.

### 8.5 Why leave roll free, and what decides it

* A real hand rolls around a bar, and in a muscle-up the wrists **must**
  turn over the top of the bar in the transition. Fixing all 6 would mean
  scripting a hand-roll trajectory that matches what the arms do.
* No task asks for a roll. It comes out of the solve: the torso task
  swings the forearm from below the bar to above it, and the hand rolls
  with it; the damped inverse picks the smallest joint motion; the joint
  goal pulls the wrists toward their muscle-up values; the limit rows stop
  them at their stops.

### 8.6 Subtleties

* **Mirrored `GRIPAXIS`:** the palm frames are mirror images, so −z (left)
  and +z (right) both end up along +ŷ.
* **Two solutions:** `a × ŷ = 0` also at `a = −ŷ` (hand flipped). The start
  pose (§15) puts us on the right one, and the flipped one is unstable under
  feedback.
* **Velocity-level, not exact:** the grip point drifts at most 0.2 mm in
  the muscle-up; feedback pulls it back.

### 8.7 The fingers: fixed, never solved

The 14 Dex3 finger angles (`FINGERS`, `robot.py`) are constants published
with every `/joint_states`, so the fingers draw. They wrap a 1.6 cm bar: the
last segments of index, middle and thumb all sit about 30 mm from the bar
axis *(checked against the URDF)*. Because the grip point is **on the bar's
axis** and the only free motion is rotation **about that axis**, rigid
fingers stay wrapped at any roll: a cylinder rotated about its own axis
doesn't change.

---

## 9. The damped inverse

GI §1.5 (`J_Dinv`), written `J†` here and `dinv()` in `ik.py`:

```python
def dinv(J, gamma):
    return J.T @ np.linalg.inv(J @ J.T + gamma**2 * np.eye(len(J)))
```

**What it minimizes** (GI §2.5): `‖J q̇ − ẋ‖² + γ²‖q̇‖²`. With γ = 0 it's the
pseudo-inverse: the smallest `q̇` that meets (or best fits) the task.

**In SVD terms** (GI §1.6), each gain 1/σ becomes

```
σ / (σ² + γ²)   ≈ 1/σ      when σ ≫ γ    (healthy direction: almost exact)
                = 1/(2γ)   at σ = γ      (largest possible gain)
                ≈ σ/γ² → 0 as σ → 0      (singular direction: the solver gives up)
```

| Inverse | γ | Max gain 1/(2γ) *(hand calc)* | Why |
|---|---|---|---|
| `J_p†` (grip + limit rows) | γ_p = 0.02 (ours) | 25 | `J_grip` is never singular (σ_min ≈ 0.20, §6), so small γ keeps the grip nearly exact |
| `J_t†` (task t) | γ_t = 0.05 (Set 7 3(b)) | 10 | the straight-arm singularity lives in `J_t` (§17) |

**The trade-off** (GI §4(c)): damping costs accuracy always, and buys
bounded speeds near singularities. Set 7 3(b) showed γ = 0.01 oscillating
and γ = 1.0 lagging; 0.05 was the middle. In our normal muscle-up the
smallest σ of `J_t` at the hang is 0.022, already below γ_t, which is why
the torso lags up to 17 mm there (§18.1).

---

## 10. Primary and secondary: why the hands win

### 10.1 The lecture's formula

GI §3: a primary task `(J_p, ẋ_p)` and any secondary joint velocity:

```
q̇ = J_p† ẋ_p + (I − J_p† J_p) q̇_secondary
```

* `J_p† ẋ_p`: the smallest joint velocity that does the primary task.
* `I − J_p† J_p`: the **null-space projector**. It keeps only the part of
  `q̇_secondary` that leaves the primary alone (`J_p (I − J_p† J_p) ≈ 0`).

### 10.2 Our two lines (`G1.solve()`)

```
q̇_s = J_t† ẋ_rt + (I − J_t† J_t) q̇_goal          secondary: all 19+ rows, joint goal in what's left
q̇_s ← q̇_s · min(1, vmax / fastest(q̇_s))          speed cap (§13)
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

### 10.3 Why it works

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
  The grip is met every tick and the shortfall lands on the torso.
  Measured with the pelvis commanded to −0.95 (17 cm below straight-arm
  reach): hands 0.4 mm, torso 170 mm short. **Without the correction**
  (one solve, all rows equal): hands **54 mm** off the bar, up to 78 mm at
  −3.0.

### 10.4 Why the grip rows are also in task t

With only the torso and waist in task t (GI §3.1's "explicit secondary
motion"), the secondary moves the pelvis without regard for the hands and
the correction undoes most of it: the torso misses by up to **76 cm** in the
normal muscle-up. With the grip stacked in, the secondary finds a pelvis
motion the hands can follow.

### 10.5 Why the waist rows

The plain damped inverse uses the waist as freely as any arm joint.
Without the rows the waist pitch rides to its **0.52 limit** in the normal
muscle-up. The rows `q̇_waist = λ(0 − q_waist)` are Set 7 2(b)'s extra task
row. They're in task t, not the primary, so the waist still bends a little
when the grip needs it.

### 10.6 Why the grip goes first

A hand off the bar is physically impossible (the robot falls); a pelvis a
few cm off its spline is just a slightly different muscle-up. Joint limits
go with the grip for the same reason: a joint can't pass its stop. There is
no force or contact model: "hands on the bar" means the grip error is small.

### 10.7 How we got here: the hands used to slip

The grip wasn't always primary. Our records of the earlier versions are in
`archive/` (the update 1 and update 2 READMEs).

1. **Update 1: one equal-weight solve.** All task rows (both grips and the
   pelvis) went into a single damped least-squares solve. Least squares
   minimizes the *total* squared error, so when the pelvis target couldn't
   be reached the error was split evenly between the pelvis and the hands:
   the hands **slid off their spots on the bar**. In the typewriter at a
   0.30 m shift both hands were 53 mm off and the pelvis 54 mm short; with
   the hang set too low the hands came about 10 cm off.
2. **Update 2: grip first.** We made the grip priority 1, the pelvis
   priority 2 and posture priority 3, so the pelvis works only in what the
   grip leaves free. Measured with the pelvis commanded too low:

   | Pelvis target z | Equal weights (update 1): hands off the bar | Grip first: hands off the bar |
   |---|---|---|
   | −0.85 | 23 mm | 0.3 mm |
   | −1.00 | 126 mm | 0.3 mm |
   | −1.50 | 238 mm | 0.4 mm |

   That version used a weighted pseudo-inverse and three priority levels,
   which weren't taught in class.
3. **Final: the lecture's primary + secondary.** The same idea, written
   with GI §3 as taught: the grip (plus joint limits) is the primary task,
   and everything else, including the torso, lives in its null space
   (§10.2). The result is the same: hands 0.4 mm at −0.95, and 54 mm
   without the primary step (§17.3).

---

## 11. The joint goal and the 7th DOF

### 11.1 The goal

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

### 11.2 The 7th DOF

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
  the straight-arm singularity (§17).
* With a damped inverse the null space is only approximately a null space,
  so a little of the goal leaks into the tasks, and the feedback pulls it
  back.

---

## 12. Joint limits and the elbow lock

### 12.1 Limits as primary rows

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
* Measured overshoot: **0.0000 rad** in every run.
* The legs are in no task and stay at 0, so they need no limit handling.

### 12.2 The elbow lock: 1.30 instead of 2.09

`ELBOW_LOCK = 1.30` in `robot.py` replaces the URDF's upper elbow limit.
The elbow is 0 when bent 90° and **1.45 when straight**; the URDF allows
2.09, which bends the arm backwards. Exactly at 1.45 the elbow no longer
changes the reach (its column of `J_t` loses its effect), so an arm stopped
there can get stuck. 1.30 is **99.7 % of the reach** *(hand calc, from the
arm's link lengths)*. Ours, not from class.

Measured with the pelvis held too low for two loops, then the sliders reset:

| | Elbow while too low | Next loops |
|---|---|---|
| lock + bend goal (ours) | stops at 1.30 | **identical to the normal muscle-up** |
| no lock, bend goal on | reaches 1.39 (almost straight) | still recovers |
| lock, no bend goal | stops at 1.30 | **stays locked at 1.30**: 2.3 rad off the normal motion |
| neither | runs to **2.09** (bent backwards) | stays there |

So the **bend goal** is what brings the arm back; the lock keeps the arm
from going straight or backwards on the way (a safety margin).

---

## 13. The two caps

The lecture's `ẋ_r = ẋ_d + λe` assumes the target can be reached. When it
can't:

1. **`λe` grows without bound.** At a −1.5 bottom the error is 72 cm, so
   `λe` asks for 14 m/s *(hand calc)*.
2. **Near the singularity a step can be big.** The secondary can still ask
   for several rad/s; in one 10 ms step that's far enough that the
   linearization no longer holds, and the correction can't fully undo what
   the step did to the hands.

**Neither cap is from class; we added both.** The homework never had a
target that stays out of reach. Both sit above anything the normal
muscle-up needs, so **neither acts during the normal motion**.

### 13.1 Torso error cap, `emax = 0.10` (m and rad)

```python
et = [v * min(1, emax / |v|)  for v in (e_torso[0:3], e_torso[3:6])]   # position and rotation separately
```

The torso feedback is at most `λ · emax = 2 m/s` (and 2 rad/s) *(hand
calc)*, however far the target is. The true error is still what's reported.

**Why 0.10** (swept, every slider at its extreme for 26 s, §17.5):

| `emax` | velocity reversals | normal muscle-up torso |
|---|---|---|
| 0.02 | 16 | 17.4 mm |
| 0.05 | 19 | 17.4 mm |
| **0.10** | **17** | **17.4 mm** |
| 0.15 | 2924 | 17.4 mm |
| 0.20 | 1963 | 17.4 mm |
| none | 36, and the waist folds to its 0.52 limit, a shoulder and wrists to theirs | 17.4 mm |

0.10 is the largest value that doesn't oscillate. The normal error peaks at
17 mm, far below 0.10, so the cap never touches it. 2 m/s of feedback is
about 7× the fastest spline speed (0.30 m/s), so the torso still catches up
fast when the target comes back *(hand calc)*.

### 13.2 Speed cap, `vmax = 2.5` (rad/s for joints; m/s and rad/s for the pelvis)

```python
fast = max(max |joint rates in qsdot|, |v|, |ω|)
if fast > vmax:
    qsdot = qsdot * vmax / fast         # scale the whole vector, keep its direction
```

* Applied to `q̇_s`, **before** the primary correction, so the grip can
  still get what it needs. That's why a few runs show up to about 3 rad/s:
  the extra is the grip being held.
* **Scale, don't clip:** scaling keeps the direction, so the rows are met
  in the same proportions, just slower. Clipping single joints would change
  the direction and break the rows.

**Why 2.5:**

| `vmax` | normal muscle-up torso | normal peak joint speed |
|---|---|---|
| 1.0 | 208 mm | 1.03 |
| 1.5 | 48 mm | 1.54 |
| 2.0 | 17.4 mm | 2.02 |
| **2.5** | **17.4 mm** | **2.30** (cap never reached) |

The normal muscle-up's own peak is 2.30 rad/s; 2.5 sits just above it.

**What it buys** (measured with it removed): bottom at −1.5, 8.4 rad/s and
hands 2.3 mm (with it: 2.5 rad/s, 0.4 mm); bottom at −3.0, 12 rad/s and
4.1 mm; every slider at its extreme, 7.7 rad/s and 2.5 mm.

### 13.3 The two together

They back each other up: at a −3.0 bottom, removing either one alone still
behaves (hands ≤ 4.1 mm), removing **both** fails completely: hands
**1.27 m** off the bar, 232 rad/s, 1758 reversals, the waist at its limit.

### 13.4 Why not just more damping?

Damping acts on every motion, all the time:

| γ_t | normal muscle-up torso lag |
|---|---|
| 0.05 (ours) + caps | 17 mm |
| 0.1 | 42 mm |
| 0.2 | 95 mm |

The caps only act when something is out of reach, so we keep Set 7's 0.05.

---

## 14. One IK step, line by line

`G1.step(tg)` in `ik.py`, slightly simplified:

```python
lam = lam or self.lam                                 # 20, or 1/dt during Newton–Raphson

# primary: grip rows, Jacobian from fkin() and error stored last tick
Jgrip = [Jh[0:3]; PERP @ Jh[3:6]]  per hand           # 10 x 23
xrgrip = [vhand; 0; 0] per hand + lam * err["grip"]   # IK 3.2

# torso: pelvis position and orientation, error capped
et = cap(err["torso"], emax)                          # §13.1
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
    qcdot = solve(Jp, xrp, Jt, xrt, qgdot)            # §10.2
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

---

## 15. The start: Newton–Raphson

In `G1.__init__`:

1. Put the pelvis exactly on the first target (`p_c = p_d`, `R_c = R_d`).
2. Joints at `q_goal`, then the arms straight up: shoulder pitch −2.8,
   shoulder roll ±0.2, elbow 0.5.
3. Run `step()` 300 times with **λ = 1/dt** and zero desired velocity.

With λ = 1/dt and `ẋ_d = 0`, one step moves `dt · q̇ = dt · J†(e/dt) = J†e`:
IK §1's Newton–Raphson update `q_i = q_{i−1} + c J⁻¹ e` with c = 1, but
damped, and with the caps, joint goal and limit rows still active, for a
fixed 300 iterations instead of "until ‖e‖ < 1e-6". Measured: the grips end
within **7.5 µm** (the damping keeps it from reaching 1e-6), the torso
**3.4 mm** from its target (the pelvis is an unknown too, so it moves a
little; the feedback removes that in the first ticks).

**Why the guess matters** (IK §1): Newton–Raphson converges to the solution
nearest the guess, and that branch (which way the elbows point, which way
the palm axis faces) is carried through the whole motion. Arms up with a
slight outward roll puts both on the right branch.

---

## 16. The trajectory: waypoints and splines

### 16.1 What gets planned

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
| `ly`, `lz`, `ry`, `rz` | left/right grip offset: out along the bar, up | bar offset and spacing sliders |

`Scenario.target(t)` turns the splined fields into the IK's target:

| Output | Value |
|---|---|
| `pd`, `vd` | `PBAR + (x, y, z)`, `(ẋ, ẏ + Ȧ u(t), ż)` (Ȧ u(t): typewriter slider feedforward) |
| `Rd`, `wd` | `Roty(pitch)`, `ŷ · pitch_dot` (IK §6.2: one Euler rotation) |
| `hand` | grip targets `PBAR + (0, ±(0.22 + ly/ry), lz/rz)` |
| `vhand` | their rates, plus the bar-offset and spacing slider feedforward |
| `qgoal` | `joint_goal(sl, sr)` |
| `bars` | where to draw the bar(s) |

The roll and yaw of the pelvis aren't fields: they're held at 0, but they
**are** still rows of the torso task (all 6 pelvis components are
prescribed).

### 16.2 The waypoints

| Waypoint | x | z | pitch | Body |
|---|---|---|---|---|
| `HANG` | −0.03 | −0.73 (−0.78 in both cases) | 0 | hanging; the cases override z to −0.78, arms nearly straight |
| `PULL` | −0.11 | −0.45 | −0.20 | top of the pull, leaning back so the chest can clear the bar |
| `DIP` | −0.10 | −0.15 | 0 | chest passing the bar, upright |
| `SUPPORT` | −0.09 | +0.12 (+0.19 in the muscle-up) | +0.30 | straight-arm support, leaning forward |

x is chosen so the **center of mass stays under/over the bar** (within
about 2.4 cm of the bar's vertical plane). The hands can roll on the bar,
so they can't hold a body whose center of mass is in front of or behind
it. The legs hang straight.

### 16.3 Splines and waypoint velocities

Each field, between two waypoints, is a cubic (Traj §2.3,
`spline(t, T, p0, pf, v0, vf)`):

```
p(τ) = c0 + c1 τ + c2 τ² + c3 τ³
c0 = p0,  c1 = v0,  c2 = 3(pf − p0)/T² − vf/T − 2v0/T,  c3 = −2(pf − p0)/T³ + vf/T² + v0/T²
```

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
repeats the previous one exactly (measured: 3e-12 rad).

### 16.4 The muscle-up, segment by segment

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

**Worked example, z on the pull** (HANG at 1.5 s → PULL at 3.5 s): `p0 = −0.78`,
`pf = −0.45`, `v0 = 0` (leaving a hold), `vf = +0.18`, `T = 2`:

```
c2 = 3(0.33)/4 − 0.18/2 − 0  = 0.2475 − 0.09  = +0.1575
c3 = −2(0.33)/8 + 0.18/4 + 0 = −0.0825 + 0.045 = −0.0375
z(τ) = −0.78 + 0.1575 τ² − 0.0375 τ³        check: z(2) = −0.78 + 0.63 − 0.30 = −0.45 ✓
```

**What the pelvis does** (from `Scenario.curve`):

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

### 16.5 How the sliders reach the waypoints

The sliders never touch the IK. They rewrite waypoint values
(`Scenario.knob()`), and the spline does the rest:

| Slider | Method | Changes | Feedforward added in `target()` |
|---|---|---|---|
| bottom, top | `heights(b, t)` | pelvis z at the hang waypoints `[0, 1, 8]` and support waypoints `[4, 5]` | none: the feedback absorbs it (≤ about 15 mm lag while dragging) |
| bar offset dz | `offset(dz, ḋz)` | `lz = −dz/2`, `rz = +dz/2` on every waypoint | hand z rates `∓ḋz/2` |
| hand spacing w | `spacing(w, ẇ)` | `ly = ry = w/2 − 0.22` on every waypoint | hand y rates `±ẇ/2` |
| typewriter amplitude A | `shift(A, Ȧ)` | pelvis `y = A · yunit` on every waypoint | pelvis `Ȧ u(t)` in y |

The slider rate is real target motion, so it goes into `ẋ_d` of
`ẋ_r = ẋ_d + λe`: a bar moving at 0.3 m/s is tracked instead of trailed by
`0.3/λ = 15 mm` *(hand calc)*.

**The typewriter's pattern.** `yunit = [0, 0, 0, 0, +1, −1, +1, −1, 0, 0, 0]`,
one number per waypoint. The spline is linear in the waypoint values, so
`y(t) = A · u(t)` with `u(t)` the spline through `yunit`. While A changes,
`ẏ = Ȧ u(t) + A u̇(t)`; the spline gives `A u̇`, and `target()` adds `Ȧ u`.

### 16.6 The typewriter's waypoints

* **Typewriter** (13 s): straight-arm hang (`STRAIGHT`, z −0.78) 0–1.5,
  pull to PULL by 3.5, hold to 4.0, sides at 5.0 (+A), 6.5 (−A), 8.0 (+A),
  9.5 (−A), center at 10.5, hold to 11.0, lower to the hang by 13.0. The
  first and last side aren't full stops (their neighbors differ), so the
  spline passes them about 1 % beyond A before turning.

---

## 17. Singularities: out of reach and back

### 17.1 The singularity, physically

An arm is singular when it's **straight**: no joint motion can move the
hand farther from the shoulder. For the G1 the elbow is 0 bent 90° and
1.45 straight. The muscle-up's hang and support use nearly straight arms
on purpose, and the sliders ask for more than straight arms can give.

### 17.2 In our equations

It shows up in `J_t`: with straight arms "hands on the bar" and "pelvis
lower" can't both be met, and two rows become nearly dependent. The four
smallest singular values of `J_t` (19×23):

| Pose | Smallest σ of `J_t` |
|---|---|
| default hang (bottom −0.78, elbows 0.95) | 0.201, 0.113, 0.035, **0.022** |
| too low (bottom −0.95, elbows at the 1.30 lock) | 0.209, 0.117, **0.0093, 0.0059** |

Damped gain in the weakest direction at −0.95:
`0.0059/(0.0059² + 0.05²) ≈ 2.3`; undamped it would be `1/0.0059 ≈ 170`
*(hand calc, from the measured σ)*. `J_grip` stays healthy (σ_min ≈ 0.20)
in both, because of the pelvis columns: that's why γ_p can be small.

### 17.3 How we handle it: seven pieces

What we want: hands stay on, torso stops at the edge of reach, no
oscillation, and the arm bends again when the target returns.

| # | Piece | From class? | Without it (measured) |
|---|---|---|---|
| 1 | **damped inverse**, γ_t = 0.05, γ_p = 0.02 (§9) | yes: GI §1.5, Set 7 3(b) | joints chatter: **1135 reversals per loop** at a −0.95 bottom, 2308 at a +0.35 top, 10 594 with every slider at its extreme |
| 2 | **elbow-bend joint goal**, null space (§11) | yes: Set 7 3(c) | after being straight, the elbow **stays at the lock** and the motion never returns to normal |
| 3 | **primary correction** (§10) | yes: GI §3 | hands **54 mm** off the bar at −0.95, 52 mm at +0.35, **145 mm** with every slider at its extreme |
| 4 | **elbow lock 1.30** as a primary limit row (§12) | ours, built from Set 7 2(b) | elbow reaches 1.39 and still recovers (with 2 on); with 2 also off it ends **bent backwards at 2.09** |
| 5 | **torso error cap** `emax = 0.10` (§13.1) | ours | every slider at its extreme: 0.15 → 2924 reversals; no cap → waist folds to its limit |
| 6 | **speed cap** `vmax = 2.5` (§13.2) | ours | −3.0 bottom: 12 rad/s, hands 4.1 mm; every slider at its extreme: 7.7 rad/s |
| 7 | **slider rate limit** 0.3 m/s (§19.3) | ours | every slider jumped to its extreme at once: hands **58 cm** off, **223 rad/s** |

5 + 6 together: at a −3.0 bottom without both, hands 1.27 m off, 232 rad/s.

**One-sentence version:** three pieces are from class (damping, the
bent-elbow secondary task, primary/secondary); the class never had a target
that stays out of reach, so we added four limits (elbow lock, error cap,
speed cap, slider rate limit), each fixing a failure we measured.

### 17.4 Too low and too high, measured

One loop with the height held past reach (start option, so the whole loop
is out of reach at the hang or at the top):

| Command | Hands | Torso short | Joints | What locks |
|---|---|---|---|---|
| bottom −0.85 | 0.4 mm | 70 mm (z) | 2.5 rad/s, 0 reversals | both elbows at 1.30, together |
| **bottom −0.95** | **0.4 mm** | **170 mm** (z; x 11 mm) | 2.55 rad/s, 0.026 rad/step, 0 reversals | both elbows |
| bottom −1.5 | 0.4 mm | 720 mm | 2.53 rad/s, 2 reversals | both elbows |
| bottom −3.0 | 0.4 mm | 2.2 m | 2.52 rad/s, 4 reversals | both elbows |
| top +0.25 | 0.3 mm | 74 mm | 2.5 rad/s, 0 reversals | both elbows |
| **top +0.35** | **0.5 mm** | **157 mm** | 2.5 rad/s, 0 reversals; waist 0.008 rad | both elbows |
| top +0.60 | 1.0 mm | 407 mm | 2.5 rad/s, 0 reversals | both elbows |

* The pelvis stops at about **−0.78** at the bottom and **+0.19 to +0.20**
  at the top. That's where the elbows reach the lock.
* **The size of the impossible request doesn't matter**: −0.95 and −3.0
  behave the same (the error cap).
* **The waist stays straight** at the top (0.008 rad): its rows stop the
  body folding at the waist to gain a few cm.
* **Both arms lock together** because the case is symmetric. With the bars
  0.20 apart, the arm on the higher bar locks first, at the hang, and the
  arm on the lower bar locks in support (§18.2).

**Recovery.** Held two loops at −0.95 / +0.35, then reset: the torso is
back within 10 mm **0.06 s** (bottom) and **0.04 s** (top) after the
command is back in reach, and every full loop after the reset is identical
to the normal muscle-up (to 1e-11 rad).

### 17.5 Every slider at its limit at once

Bottom −1.20, top +0.60, bar offset +0.40, spacing 0.85, held 26 s (two
loops), then *reset to start*. This asks for every singularity at once:
both arms straight at the hang, locked out at the top, the higher-bar arm
short at the bottom and the lower-bar arm at the top, and a wide grip that
shrinks the reach everywhere.

| | All seven pieces |
|---|---|
| hands, worst | **1.4 mm** |
| fastest joint | 2.94 rad/s |
| velocity reversals, 55 s | 17 |
| joints at a limit | only the elbows (1.30 lock) |
| torso, worst | 0.80 m from the target (that far out of reach) |
| after reset | every full loop identical to the normal muscle-up |

Each tick: rate limit (targets move at ≤ 0.3 m/s, rates fed forward) → error
cap → damped secondary gives up the unreachable direction → speed cap →
primary correction holds the hands → elbows stop at 1.30 → the bend goal
brings them back once the target returns.

![plot all sliders](images/plot_all_sliders.png)
*Every slider jumped to its extreme at t ≈ 3.4 s: the elbows take turns at
the 1.30 lock; the actual pelvis tops out at 1.50 m (command 2.20) and
bottoms at 1.18 m (command 0.40); joints under 2.2 rad/s, no chatter, the
same each loop.*

### 17.6 What no slider can do

* **Hand spacing past about 0.90 m:** the arms can't reach both grip spots
  at all, whatever the pelvis does. That makes the **grip** infeasible,
  and the grip is the primary, the one task we never let give way. Nothing
  lower can absorb it, so the IK fails (hands centimeters off, joints
  thrashing). It's the one limit this structure can't handle, so the
  slider stops at 0.85.
* **Bar offset past ±0.40, amplitude past 0.40:** still handled, but the
  torso is already 20–24 cm short and reversals start to grow; nothing new
  to see.

### 17.7 Plots from development runs (one piece removed)

These were recorded in RViz with one piece temporarily removed (a
temporary edit on the VM, then restored), on a run that commanded the
pelvis below straight-arm reach. They show what the tables above describe.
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
*No slider rate limit, every slider jumped to its extreme: an 80 rad/s
elbow spike in one tick and a 25 cm pelvis jump, then the shoulders drive
to their limit.*

---

## 18. The two demos: what they show, measured

### 18.1 Demo 1: the muscle-up (defaults: bottom −0.78, top +0.19)

| Metric | Value |
|---|---|
| worst grip-point error | 0.2 mm |
| worst torso error | 17.4 mm, in z (x 11 mm), lowering into the hang (t = 12.9 s) |
| fastest joint | 2.30 rad/s (elbow, leaving support) |
| biggest one-step jump | 0.023 rad |
| velocity reversals | 0 |
| joint limits | none reached; 0.0000 overshoot |
| elbows at the hang / support holds | 0.95 / 1.05 rad (straight 1.45, lock 1.30) |
| waist | ≤ 0.003 rad |
| loop n vs loop n−1 | 3e-12 rad |

**Why 17 mm of torso error when everything is reachable:** we're near
straight arms on purpose. At the hang the smallest σ of `J_t` (0.022) is
below γ_t = 0.05, so damping trades a little tracking for smooth joints.
Only there, only mostly in z, and the torso catches up as the arms bend.

![shot muscleup](images/shot_muscleup.png)
*In support (t ≈ 7 s), slider window at the defaults. (Taken with an older
version of the window that also showed a text readout under the sliders.)*

![plot muscleup](images/plot_muscleup.png)
*Default muscle-up, recorded in RViz: left arm dashed over the right (they
match exactly); fastest joint is the elbow, −2.3 rad/s at t ≈ 10.5 s
leaving support; no chatter; commanded and actual pelvis z overlap except
about 1 cm in the hang.*

### 18.2 Demo 1 sliders: bar offset and hand spacing

**Bar offset** (dz = right bar − left bar; each bar moves dz/2): one loop
after the slider has settled.

| dz | hands | torso short | elbows locked (of 13 s) | max speed | reversals |
|---|---|---|---|---|---|
| 0 | 0.2 mm | 17 mm | 0 s | 2.30 | 0 |
| ±0.10 | 0.4 mm | 50 mm | 4.7 s | 2.56 | 3 |
| ±0.20 | 0.4 mm | 97 mm | 6.5 s | 2.57 | 0 |
| ±0.30 | 0.4 mm | 145 mm | 7.6 s | 2.62 | 1 |
| ±0.40 | 0.5 mm | 196 mm | 8.5 s | 2.63 | 2 |

* **Which arm runs out first:** the arm on the **higher bar** at the hang
  (its grip is farther from its shoulder), the arm on the **lower bar** in
  support. At +0.20 the right elbow locks at the start of the hang and the
  left about 6 s later, pressing into support.
* **The torso gives way toward the high bar** by itself (up to 49 mm
  sideways at ±0.20); the waist bends 0.05 rad at most.
* Each hand has its own 5 grip rows and target, so nothing in the IK
  changes; the bars are drawn from the targets (two short bars when
  uneven).
* Why the slider stops at ±0.40: at 0.60 the joints start to oscillate (21
  reversals) and the robot is out of reach 9 s of 13.

**Hand spacing** (distance between the grip points, default 0.44):

| w | hands | torso short | reversals | pelvis stops at (bottom / top) |
|---|---|---|---|---|
| 0.25 | 0.3 mm | 17 mm | 4 | −0.79 / +0.20 |
| 0.35 | 0.1 mm | 15 mm | 0 | −0.79 / +0.20 |
| **0.44** | **0.2 mm** | **17 mm** | **0** | **−0.78 / +0.19** |
| 0.60 | 0.3 mm | 39 mm | 0 | −0.75 / +0.16 |
| 0.70 | 0.4 mm | 73 mm | 0 | −0.71 / +0.13 |
| 0.85 | 1.5 mm | 189 mm | 0 | −0.61 / +0.03 |

A wider grip tilts the arms outward, so they reach less far up and down.
Narrower barely helps (the shoulders are about that far apart). Below 0.25
the joints start to wobble; past about 0.90 the grip itself is
infeasible (§17.6).

### 18.3 Demo 2: the typewriter

Straight-arm hang → pull-up → side to side twice along the bar (left,
right, left, right) → middle → lower, 13 s. One slider: amplitude A (0 to
0.40 m). Only the torso target moves; the hands stay put.

| A | hands | torso short sideways | at a limit | reversals |
|---|---|---|---|---|
| 0 | 0.1 mm | 0 mm | none | 0 |
| 0.10 | 0.1 mm | 13 mm | none | 0 |
| 0.15 | 0.2 mm | 21 mm | none | 0 |
| 0.20 | 0.4 mm | 38 mm | near wrist roll | 7 |
| 0.30 | 0.7 mm | 119 mm | near wrist roll | 16 |
| 0.40 | 0.7 mm | 243 mm | near wrist roll | 20 |

* **What limits first: the near wrist roll**, at about 0.20. Swinging
  toward the left hand, the left forearm must twist to keep the palm axis
  along the bar, and the left wrist roll hits ±1.97. Its limit row (primary)
  holds it; the body can't follow further.
* **What gives way: the torso, sideways.** Hands stay on, elbows stay bent,
  nothing passes a limit; on each swing back the torso catches up.
* **Why it trails a little even in reach** (13–21 mm): the torso is below
  the grip, damped, and chasing a moving target.
* **Why at the top of the pull-up:** bent elbows leave room to move; at the
  straight-arm hang, 5 cm sideways already locked an elbow.
* **The reversals** from 0.20 come from the wrist limit rows switching on
  and off at each side; the hands stay on and every loop repeats.

![shot typewriter](images/shot_typewriter.png)
*Typewriter at 0.20, front view: torso swung right. (Taken with an older
version of the window that also showed a text readout under the slider.)*

![plot typewriter 020](images/plot_typewriter_020.png)
*Amplitude 0.20: the wrist rolls sit flat at their ±1.97 limit at the end of
each swing; joints under 2.3 rad/s.*

![plot typewriter 040](images/plot_typewriter_040.png)
*Amplitude 0.40: the same wrist-roll limit, held longer; joints up to about
3 rad/s.*

---

## 19. The ROS side: node, slider window, RViz

### 19.1 The node (`node.py`, `TrajectoryNode`)

**Startup:**

1. Read parameters: `case` (`muscleup`, `typewriter`) and the
   slider start values (`bottom`, `top`, `offset`, `spacing`, `sideways`;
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

### 19.2 The slider window (`Sliders` class)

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
  builds one Tk `Scale` per entry. The muscle-up lists four, the typewriter
  one.
* **Threads:** Tk has its own main loop, ROS has `spin`, so Tk runs in a
  daemon thread. They share only `win.values`, a dict of floats written by
  Tk and read by the node. Each value is replaced in one assignment, so no
  lock is needed.
* **The IK never knows about the sliders**; it just gets the next target.
* A blue triangle under each slider marks its start value; *reset to
  start* puts every slider back (the target then returns at 0.3 m/s). If Tk
  can't open, the node logs a warning and runs without the window.

### 19.3 Why the rate limit, and why 0.3 m/s

A slider can jump 0.5 m in one mouse move: a step in `x_d`. For the
heights the error cap would bound it, but for the bar offset and spacing
it's a step in the **grip** target, which is primary and uncapped. All
sliders jumped at once without the limit: hands 58 cm off, 223 rad/s. 0.3
m/s is the muscle-up's own peak pelvis speed (§16.4), so a drag never asks
for faster target motion than the normal motion, which the IK tracks
easily. Yanking bottom from −0.78 to −1.2 takes 1.4 s *(hand calc:
0.42/0.3)*.

### 19.4 Where the slider ranges and defaults come from

Each number below is either **measured** (we swept it offline with the
test script and picked the value from what we saw) or **set** (our choice,
with the reason). The sweeps are the tables in §17.4 and §18.2–18.3.

**How we found the edge of reach.** We started the muscle-up with the
`bottom` (or `top`) option at a series of heights and recorded, over one
loop: where the pelvis actually stopped, whether the elbows reached their
1.30 lock, the hand error and the joint speeds. Commanding −0.80 the pelvis
gets to −0.778 with the elbows nearly locked; anything lower stops at
about −0.78 with both elbows at the lock. At the top the elbows lock above
about +0.21 and the pelvis stops at +0.19 to +0.20.

| Number | Value | Measured or set | Why |
|---|---|---|---|
| `BOTTOM`, default hang | −0.78 | measured | the lowest hang still in reach: arms nearly straight (elbows 0.95), nothing locked |
| `TOP`, default support | +0.19 | measured | the highest support still in reach, the same way |
| bottom slider, low end | −1.20 | set | 42 cm past reach, far enough to show it doesn't matter how far: every bottom from −0.85 to −3.0 behaves the same (the error cap, §13.1) |
| bottom slider, high end | −0.50 | set | a bent-arm hang that stays below PULL (−0.45), so the pull still goes up. Measured: in reach, nothing locked |
| top slider, low end | −0.05 | set | a bent-arm support that stays above DIP (−0.15), so the press still goes up. Measured: in reach, nothing locked |
| top slider, high end | +0.60 | set | 41 cm past reach, for the same reason as −1.20 |
| `OFFSET_MAX` | ±0.40 | measured | at ±0.60 the joints start to oscillate (21 reversals per loop) and the robot is out of reach 9 s of 13 |
| `SPACING_MIN` | 0.25 | measured | narrower and the joints start to wobble (4 reversals at 0.25); narrower barely changes the reach anyway |
| `SPACING_MAX` | 0.85 | measured | past about 0.90 the hands can't both reach the bar at all, so the grip itself is infeasible (§17.6); 0.85 leaves a margin |
| `WIDTH`, default grip | 0.22 per side (0.44 apart) | set | a normal muscle-up grip, wider than the shoulders (0.20 m apart in the URDF) |
| `SIDEWAYS_MAX` | 0.40 | measured | the wrist rolls hit their limits from about 0.20; at 0.40 the torso is already 24 cm short and reversals are growing, nothing new to see past it |
| `RATE` | 0.3 m/s | set | the muscle-up's own peak pelvis speed (§19.3) |
| `ELBOW_LOCK` | 1.30 rad | set, checked | 99.7 % of the reach *(hand calc)*; recovery measured in §12.2 |
| `emax`, `vmax` | 0.10, 2.5 | measured | swept, §13.1 and §13.2 |

**What tells you it's out of reach** while a demo runs: the terminal
prints "left/right arm straight (elbow at the lockout): out of reach" once
per loop, and in RViz the arms are straight and the torso stops short of
the motion it was doing before. There's no indicator in the window.

### 19.5 RViz configuration and launch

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
* **The launch file** (`final.launch.py`) also declares `case` and the five
  slider options (default empty), reads the URDF for
  `robot_state_publisher`, and shuts everything down when RViz closes.

---

## 20. How we measured, and how it relates to class

The class judged runs by **recording `/joint_states` with a ROS bag and
plotting** joint positions and velocities (ROS Runtime Tips §4;
`ros2 run utils plotdata`), and in Set 7 by plotting the condition number
and looking for velocity **spikes** (pseudo-inverse), **oscillation**
(γ = 0.01), **lag** (γ = 1.0) and an **elbow flip**. Our metrics are numeric
versions of the same things, plus the two our task adds:

| Our metric | Stands for | Class equivalent |
|---|---|---|
| fastest joint, biggest one-step jump | no spikes | Set 7 3(a) spikes |
| velocity reversals | no chatter | Set 7 3(b) oscillation with small γ |
| torso error | lag, or stopping short | Set 7 3(b) lag with large γ; the task error `e` |
| grip error | the hands stay on | our primary task's `e` |
| elbow angles, limit overshoot | how close to straight or to a stop | Set 7 3(c); our limit rows |
| loop n vs loop n−1 | no drift, no flip | Set 7 3(b)'s elbow flip |

They come from the offline test script (not in the repo), not from the
node. To show class-style evidence on the VM: `ros2 bag record
/joint_states /pose /twist` while a case runs, then `ros2 run utils
plotdata`, or `archive/plots/plotbag.py` (the plots in this guide).

**What isn't modeled:** forces and torques (could 25 N·m shoulders lift
the G1?), dynamics and swinging, collisions with the bar, finger contact.

---

## 21. From class vs ours

The short version; every item with its source is in
[`REFERENCE_CHECK.md`](REFERENCE_CHECK.md).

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

## 22. "Walk us through X": spoken answers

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
`J_t`'s smallest σ drops to 0.006. Damping turns 1/σ into σ/(σ² + γ²), so
the solver gives up that direction instead of asking for infinite speed;
the error cap keeps the request bounded however far the target is; the
primary correction holds the hands (0.4 mm); the elbows stop at the 1.30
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
**Damping keeps speeds finite near singularities; the grip and the rest
need different amounts.** It adds γ²I before inverting, capping the gain at
1/(2γ). The grip Jacobian is never singular (the pelvis columns can always
move the hands), so γ_p = 0.02 keeps it nearly exact. Task t is where the
straight-arm singularity is, so γ_t = 0.05, as in Set 7.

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

## 23. More quiz questions and answers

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
17. *Why grip rows in task t too?* Without them the torso missed by up to
    76 cm in the normal motion.
18. *Why waist rows?* Without them the waist pitch rides to its 0.52 limit.

**Singularities, damping, caps**

19. *What's the singularity?* A straight arm; `J_t`'s σ goes to 0.006.
20. *Too low, what happens?* Hands 0.4 mm, pelvis stops at −0.78, elbows at
    1.30, 2.5 rad/s, no chatter.
21. *Damping in SVD terms?* 1/σ → σ/(σ² + γ²): max 1/(2γ), → 0 as σ → 0.
22. *Without damping?* 1135 velocity reversals per loop at −0.95 (Set 7
    3(b)'s oscillation).
23. *Without the primary correction?* Hands 54 mm off at −0.95.
24. *Why the error cap? Why 0.10?* `λe` grows without bound; 0.10 is the
    largest that doesn't oscillate (0.15: 2924 reversals with every slider
    at its extreme).
25. *Why the speed cap? Why 2.5?* Big steps break the linearization and the
    hands slip; 2.5 is just above the normal 2.30 peak.
26. *Why not more damping instead?* γ_t = 0.1 already makes the normal
    motion lag 42 mm; the caps only act out of reach.
27. *What does damping cost here?* 17 mm torso lag at the near-straight
    hang.

**Joint goal, limits, recovery**

28. *How do you control the elbows (7th DOF)?* A shoulder-roll goal in the
    null space; the projection turns it into the swivel.
29. *Why gain 0.1 on the elbow goal?* Enough to bend the arm back; more
    fights the torso at the top press.
30. *Why stop the elbow at 1.30, not 1.45?* At 1.45 the elbow doesn't change
    the reach and can get stuck; 2.09 bends it backwards. 1.30 is 99.7 % of
    the reach.
31. *How do you know it recovers?* Torso back within 10 mm in 0.06 s
    (bottom), 0.04 s (top); every later loop is identical to normal.
32. *What brings the arm back?* The bend goal; without it the elbow stays
    at the lock forever.
33. *Why limits in the primary?* A joint can't pass its stop; the torso has
    to work around it. Overshoot 0.0000.

**Mechanics and ROS**

34. *λ?* 20 /s, time constant 50 ms (hw5/hw6 solutions; the notes suggest 10).
35. *Feedforward vs feedback?* `ẋ_d` (spline + slider rates) vs `λe`.
36. *Why `Rotn` for the pelvis?* Exact for constant ω; R stays orthonormal.
37. *Who publishes the link transforms?* We publish `world → pelvis`;
    `robot_state_publisher` does everything below from `/joint_states`.
38. *Why your own RViz config?* The class configs have no display for the
    bars and no cameras for this robot; Runtime Tips §2.3 says to save your
    own.
39. *Is it balanced?* The pelvis x waypoints keep the center of mass within
    2.4 cm of the bar's vertical plane; the hands can roll, so they couldn't
    hold an off-center body.
40. *What's missing?* Dynamics, torques, collisions, finger contact.

---

## 24. Symbols, gains, and where they live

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
| `SPACING_MIN`, `SPACING_MAX` | 0.25, 0.85 m | hand spacing slider range | `scenarios.py` |
| `SIDEWAYS_MAX` | 0.40 m | typewriter amplitude range | `scenarios.py` |
| `STRAIGHT` | pelvis z −0.78 | straight-arm hang of the typewriter | `scenarios.py` |
| `RATE` | 0.3 m/s | slider rate limit | `node.py` |
