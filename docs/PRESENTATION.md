# Presentation

A 5-minute script in **two halves**: **Part 1, Karen** (about 1¾ min) and
**Part 2, Sam** (about 3¼ min, mostly demo). The script stays high level:
what the robot does, the DOFs and tasks, the order of priorities, and the
edge cases on screen. **The details (forward kinematics, Jacobians, the IK
equations, tuning) are in the questions**, under the half they belong to,
because they will certainly ask. Questions marked **⭐ Certain** are the
ones to rehearse; each has a **"Say this"** answer ready to speak.
§ numbers point into [`STUDY_GUIDE.md`](STUDY_GUIDE.md), which is organized
the way the instructions list the questions: (a) DOFs, tasks, Jacobians,
(b) Jacobians and FK, (c) the IK, (d) tuning.

The instructions' items and where each is covered: demos of the nominal
motion and edge cases (script); (a) DOFs and tasks (script), Jacobian sizes
(⭐ Q3); (b) FK and Jacobians (⭐ Q4, Q5); (c) the priority order (script),
the IK in detail (⭐ Q7, Q8); (d) tuning (⭐ Q11, Q14).

For "how did you actually implement that?" (the sliders, the hand
placement, the Jacobian, the solve), the real code is explained line by
line in study guide §27.

**Where the numbers come from.** Gains, limits and slider ranges are set in
the code; we tuned them by guess and check in RViz. Everything else is what
we saw in RViz or in plots of a recorded `ros2 bag`. *(hand calc)* marks
numbers worked out from others.

---

## Before you start

* Build and source (`commands.md` §1–2). Two Ubuntu terminals, both sourced.
* Put the slider window and the terminal **next to** RViz.
* **Record screen captures of both demos ahead of time** as backups in case
  ROS misbehaves (the instructions recommend it). Plots are in
  `docs/images/`.
* Start demo 1 before Karen begins; Sam switches to demo 2.

| Demo | Command |
|---|---|
| 1. Muscle-up with sliders | `ros2 launch muscleup final.launch.py` |
| 2. Typewriter | `ros2 launch muscleup final.launch.py case:=typewriter view:=muscleup.rviz` |
| backup, already out of reach | `bottom:=-0.95`, `top:=0.35`, `offset:=0.2`, `case:=typewriter sideways:=0.2` |

| # | Part | Who | Covers | ~min |
|---|---|---|---|---|
| 1 | What it is (demo 1 playing) | Karen | intro, objective | 0:45 |
| 2 | DOFs and tasks | Karen | (a) | 1:00 |
| 3 | Order of priorities | Sam | (c), headline only | 0:25 |
| 4 | Edge cases with the sliders | Sam | demos, features | 1:45 |
| 5 | Typewriter | Sam | demo, features | 0:40 |
| 6 | Wrap-up | Sam | | 0:25 |

---

# 🟦 PART 1 — KAREN

### 1. What it is


**Show:** demo 1 running, side view. Let it play.

> This is the Unitree G1 doing a muscle-up: hang, pull up, get the chest
> over the bar, press up to support, and lower, on a 13-second loop. The
> only thing we plan is the pelvis: its position and forward lean through
> four waypoints, hang, pull, dip and support, joined by cubic splines. We
> never plan joint angles. A whole-body velocity IK keeps both hands on
> the bar and every joint inside its limits while the body follows that
> path.

### 2. DOFs and tasks

**Show:** keep it running. Point at the wrists turning over the bar in the
transition.

> The G1 has 35 DOFs: 29 joints plus 6 for the pelvis, which floats. The
> hands are what's fixed, so the body moves *because* the pelvis moves, and
> the pelvis velocity is an unknown in the IK. The legs don't move the
> hands, so we leave them out. That's 23 unknowns: pelvis 6, waist 3, and 7
> per arm.
>
> We have three tasks. The grip: per hand, the grip point on the bar, 3
> rows, and the palm axis along the bar, 2 rows. We leave the roll about
> the bar free, because the wrists have to turn over the bar, like here.
> That's 10 rows. The torso is the pelvis pose, 6 rows, and the waist is
> held straight, 3 rows. That's 19 of 23; a joint goal uses the 4 left to
> keep the elbows tucked and bent. Sam will show what happens when those
> tasks can't all be met.

## Questions on Part 1 (Karen answers)

Say the **bold sentence** first, then back it up. **⭐ Certain** = rehearse
it; Q3–Q5 are the forward kinematics and Jacobians cut from the script.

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

### Q3. ⭐ Certain: Jacobians: size and structure?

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

**Say this** if they ask "walk us through the FK and Jacobians" (Q3–Q5 in
one answer, about 45 s):

> Forward kinematics is our HW5 kinematic chain, one per hand, from the
> pelvis through the waist and arm to the palm: 10 joints, giving the palm
> pose and a 3-by-10 Jacobian. We compute the two arms separately, then
> solve them together. We change two things. We shift to the grip point on
> the bar, Jv minus r-cross Jw, and since the pelvis floats, we rotate into
> world and add the six pelvis columns. That's a 6-by-23 Jacobian per
> hand. The grip keeps 10 rows of those, and stacking the torso and waist
> gives the 19-by-23 task Jacobian. That's where the straight-arm
> singularity shows up.

### Q4. ⭐ Certain: How do you calculate forward kinematics?

**Our HW5 `KinematicChain`, one chain per hand: pelvis → waist (3) → arm
(7) → palm. The two arms are calculated separately, then solved together
in one IK.** At startup it walks the URDF from the palm back to the pelvis
and stores each joint's fixed shift and axis. `fkin(q)` multiplies
`T = T · Tshift · Rot(n, q_i)` down the chain, recording each joint's
position `p_i` and axis `n_i`, and returns the palm `(p, R)` in the pelvis
frame. The world grip point is then `p = p_c + R_c (p_palm + R · GRIP)`,
where `(p_c, R_c)` is the pelvis pose we integrate ourselves (§5).

### Q5. ⭐ Certain: How do you calculate the Jacobian?

**The chain gives columns `n_i × (p_tip − p_i)` and `n_i`; we make two
changes.** (1) The bar doesn't pass through the palm origin, so shift to
the grip point: `Jv_grip = Jv − [r]× Jw`, with `r = R · GRIP` (a point on
a rotating body moves at `v + ω × r`). (2) The pelvis floats: differentiate
`p = p_c + R_c (…)` with the pelvis moving at (v, ω) to get the `I₃` and
`−[p − p_c]×` pelvis columns, and rotate the chain columns into world with
`R_c`. The chain's 10 columns go to the waist and that arm; the other arm's
are zero (MKC: chains from a common root) (§6).

### Q6. How do you generate the trajectory and timing?

**Only the pelvis is planned: four waypoints (HANG, PULL, DIP, SUPPORT),
cubic splines, a 13 s loop.** "Waypoints" and "segments" are the
Trajectories notes' terms (Traj §1.4). Interior waypoints get the average of
their neighbors' slopes so the body flows through PULL and DIP; holds and
the ends get zero velocity. Pelvis x is chosen to keep the center of mass
roughly over the bar (§19).

---

> [!IMPORTANT]
> # ✂️ HANDOFF: KAREN → SAM
> Karen: "…Sam will show what happens when those tasks can't all be met."
> Sam takes over at the laptop.

---

# 🟧 PART 2 — SAM

### 3. Order of priorities

> The tasks don't all get equal say. First, always, both hands stay on the
> bar, and no joint passes its limit. Second, the torso follows its path
> and the waist stays straight. Last, with whatever freedom is left, the
> elbows stay tucked and bent. So when the torso is asked for something
> the arms can't reach, the torso is what gives way, never the grip. Let
> me show you.

### 4. Edge cases with the sliders

**Show:** the slider window.

1. Drag **bottom** to about −0.95. Wait for "arm straight … out of reach"
   in the terminal. *Reset to start*.
2. Drag **top** to about +0.35, through one support. *Reset to start*.
3. **Bar offset** to +0.20 (front view helps). *Reset to start*.

> The default hang and support are the edges of reach. I'll drag the hang
> lower. The arms go straight: that's our singularity, the hand can't get
> any farther from the shoulder. The terminal says out of reach. The hands
> stay on the bar, the pelvis just stops, and nothing chatters, because the
> damped inverse gives up that direction instead of blowing up. When I
> reset, the bent-elbow goal bends the arms and the next loop is the normal
> one. Same at the top.
>
> The bar offset splits the bar into two uneven bars. Nothing in the IK
> changes, since each hand already has its own target. The arm on the
> higher bar runs out first, and the torso shifts toward it on its own.

### 5. Typewriter

**Show:** Ctrl+C, then
`ros2 launch muscleup final.launch.py case:=typewriter view:=muscleup.rviz`.
Drag the amplitude to 0.10, then 0.30; back to 0.

> Second demo, the typewriter: pull up, then swing side to side. Past about
> 20 centimeters the wrist roll hits its limit, its limit row holds it, and
> the torso stops short sideways. The hands stay on.

### 6. Wrap-up

> So: the only thing we plan is the pelvis, the grip always comes first,
> the roll about the bar is left free so the wrists can turn over, and
> targets the arms can't reach are handled smoothly, with the hands staying
> on. We're happy to take questions, including how we got the Jacobians
> and how we tuned it.


## Questions on Part 2 (Sam answers)

Say the **bold sentence** first, then back it up. **⭐ Certain** = rehearse
it; Q7–Q8 are the IK details and Q11 and Q14 the tuning cut from the script.

### Q7. ⭐ Certain: Which IK, and what equations?

**Velocity IK at 100 Hz: the lecture's `ẋ_r = ẋ_d + λe`, damped inverses,
and the primary/secondary formula used twice.**

**Say this** if they ask "walk us through the IK" (about 45 s):

> The IK is the lecture's velocity IK at 100 hertz: x-dot-r equals x-dot-d
> plus lambda e, with damped inverses. The grip comes first, strictly. We
> use the primary-secondary formula twice: first we solve all 19 rows with
> the joint goal in their null space, then we solve the grip again as the
> primary, with that first answer in its null space. When everything is
> reachable, the second step changes nothing. When the torso target can't
> be reached, it puts the hands back on the bar, so the torso takes all the
> error. Joint limits go in the primary too.

The equations:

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

### Q8. ⭐ Certain: How do you prioritize or weight the tasks?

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

### Q9. Are the tasks always achievable? How do you handle conflicts?

**No, and on purpose: the sliders make the torso target unreachable.** The
grip always wins and the torso stops at the edge of reach, then recovers
when the target comes back (the next loop is the normal one).
The slider ranges never make the **grip** itself impossible, so the
primary can always be met (§14).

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

### Q11. ⭐ Certain: How did you tune the parameters?

**Start from the class values, then guess and check in RViz.** Change a
value, run it with the sliders at their extremes, and watch for three
things: the hands leaving the bar, the torso oscillating or lagging, and
joints chattering (§15).

**Say this** (about 25 s):

> We started from the class values, lambda 20 and gamma 0.05, then did
> guess and check in RViz with the sliders at their extremes, watching for
> the hands leaving the bar, the torso oscillating, or joints chattering.
> That's how we picked the torso error cap and the speed cap, which only
> act out of reach, and the elbow gain.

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

### Q14. ⭐ Certain: Could you have tuned it better than guess and check?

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
     it 20 % per tick, a 50 ms time constant *(hand calc)*.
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

### Q13. What's from class and what's yours?

**From class:** `ẋ_d + λe`, the damped inverse, primary/secondary, joint
goal and bent-elbow goal, extra task rows, chains from a common root, HW5
`KinematicChain`, cubic splines, Newton–Raphson. **Ours:** the floating
pelvis as 6 unknowns, the 5-row grip with free roll, nesting the
primary/secondary formula twice, joint limits as primary rows, the elbow
lock, the two caps, the sliders with their rate limit and feedforward
(§23).

### Sliders: how they work and why they're valid

Expect a lot of questions here. The short answer: **the sliders only move
the target; the IK never knows they exist.** They are a user input to the
trajectory generator, rate-limited so the target stays smooth, with its
velocity fed forward so `ẋ_d` is still the true derivative of `x_d`.

#### What each slider does

| Slider (case) | Range | Start | What it rewrites | Edge case it aims at |
|---|---|---|---|---|
| bottom (muscle-up) | −1.20 to −0.50 | −0.78 | pelvis z at the 3 HANG waypoints | straight arms at the hang |
| top (muscle-up) | −0.05 to +0.60 | +0.19 | pelvis z at the 2 SUPPORT waypoints | arms locked out in support |
| bar offset dz (muscle-up) | ±0.40 | 0 | every waypoint: left grip z = −dz/2, right grip z = +dz/2 | one arm runs out before the other |
| side to side A (typewriter) | 0 to 0.40 | 0 | pelvis y = A × (0, 0, 0, 0, +1, −1, +1, −1, 0, 0, 0) per waypoint | wrist roll limit |

#### How they work, every 10 ms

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

#### Why it's valid to use them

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
     about `0.3 / λ = 15 mm` of lag, and only while you drag *(hand calc)*.

   Without feedforward a bar moving at 0.3 m/s would trail by 15 mm.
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

#### Slider questions they might ask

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
* **"Does the bar really move?"** For the bar offset the grip targets
  move, and the bars are drawn from them. To the IK it's a moving bar,
  tracked with its velocity fed forward.
* **"How do you know it's out of reach?"** The terminal prints "arm
  straight (elbow at the lockout): out of reach" once per loop, and in RViz
  the arms are straight and the torso stops short. The exact condition: on
  some tick the IK would push that elbow past our 1.30 lock, so the
  joint-limit rows have to hold it there (study guide §27.12).

---

## Numbers to have ready

| Set in the code | |
|---|---|
| tick / rate | dt = 0.01 s, 100 Hz |
| gains | λ = 20, λ_s = 5, K = 3 shoulder roll, 1 yaw/wrists/waist, 0.1 elbow, 0 shoulder pitch |
| damping | γ_t = 0.05, γ_p = 0.02 |
| caps | e_max = 0.10 (so λ·e_max = 2 m/s), v_max = 2.5 |
| elbow | 0 = bent 90°, straight 1.45, URDF max 2.09, our lock 1.30 |
| default hang / support | pelvis −0.78 / +0.19 m from the bar (edges of reach) |
| grip | hands ±0.22 m along the bar; bar radius 1.6 cm at z = 1.6 m |
| wrist roll limit | ±1.97 rad (stops the typewriter from about A = 0.20) |

| Hand calcs | |
|---|---|
| damped gain peak | 1/(2γ_t) = 10 instead of 1/σ → ∞ |
| feedback lag while dragging heights | 0.3 / λ = 15 mm |
| uncapped feedback at a −1.5 hang | λ × 0.72 m ≈ 14 m/s |
| a yanked slider, −0.78 → −1.20 | 0.42 / 0.3 ≈ 1.4 s |

| What we saw without each piece | |
|---|---|
| damping | joints chatter every tick at straight arms |
| primary correction | hands slide off the bar out of reach |
| bend goal | elbow stays at the lock; never returns to normal |
| elbow lock + bend goal | elbow goes past straight, bent backwards, stays |
| caps | joints spin very fast far out of reach |
| slider rate limit | a slider jump throws the hands off the bar |

**Not modeled:** forces and torques, dynamics and swinging, collisions with
the bar, finger contact. **Next steps if asked:** a static torque check per
pose (`Jᵀ F`), and quintic splines for continuous acceleration.
