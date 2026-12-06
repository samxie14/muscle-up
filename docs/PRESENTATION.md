# Presentation

The demo in order: what to show, what to say, and what we're likely to be
asked, with answers. Each part is high level on purpose, so the instructor
and TAs can pick a thread and quiz deeper; the deeper answers are in
[`STUDY_GUIDE.md`](STUDY_GUIDE.md) (section numbers given as §). Lead each
answer with the **bold sentence**, then back it with a number.

**Where the numbers come from.** Gains, limits and slider ranges are **set
in the code**. Every other number was **measured offline** by a test script
(written by Claude, not in the repo) that runs the package's own IK,
scenarios and node loop without ROS. *(hand calc)* marks numbers worked out
from others. The class judged runs from joint plots (spikes, oscillation,
lag); ours are numeric versions of the same things (§20).

**The story in five lines** (say this if asked "what did you do?"):

1. The G1 does a muscle-up on a bar; we plan **only the pelvis path**, and
   a whole-body velocity IK keeps both hands on the bar.
2. The IK is the lecture's: `ẋ_d + λe`, damped inverses, primary +
   secondary. **The grip is primary**, the torso and a straight waist come
   second, a joint goal fills the rest.
3. The pelvis is **floating**: 6 extra unknowns, 23 in all.
4. **Sliders push it past reach** (straight arms, uneven bars, wide grip).
   The hands always stay on; the torso gives way and comes back.
5. Two more demos: **typewriter** (sideways in the pull-up) and **chicken
   dance** (the arm's 7th DOF).

---

## Before you start

* Build and source once (`commands.md` §1–2). Two Ubuntu terminals, both
  sourced.
* Commands to have ready:

| Part | Command |
|---|---|
| 1–5 | `ros2 launch muscleup final.launch.py` |
| 5 (front view helps) | `ros2 launch muscleup final.launch.py view:=muscleup.rviz` |
| 6 | `ros2 launch muscleup final.launch.py case:=typewriter view:=muscleup.rviz` |
| 7 | `ros2 launch muscleup final.launch.py case:=chicken view:=muscleup.rviz` |

* **Backups** if a slider misbehaves: start the slider already out of
  reach, e.g. `bottom:=-0.95`, `top:=0.35`, `offset:=0.2`,
  `case:=typewriter sideways:=0.2` (`commands.md` §4).
* Put the slider window **next to** RViz. Its readout is the only place
  the commanded vs actual position is shown: **green** in reach, **red**
  out of reach (an elbow at its lock, or the height past the reach limits,
  or in the typewriter the torso more than 3 cm off sideways). The blue
  triangle under each slider marks its start value.
* Have the plots in `docs/images/` open in case the VM misbehaves.

**Order and timing** (about 12–15 min plus questions):

| # | Part | Shows | ~min |
|---|---|---|---|
| 1 | Normal muscle-up | the task and the motion | 2 |
| 2 | Model and solver | DOFs, grip, primary/secondary | 3 |
| 3 | Too low, then back | the straight-arm singularity | 2 |
| 4 | Too high, then back | the same at the top | 1 |
| 5 | Bar offset and hand spacing | one arm runs out first | 2 |
| 5a | Every slider at its extreme | (optional) all pieces at once | 1 |
| 6 | Typewriter | sideways; a wrist limit is what stops it | 2 |
| 7 | Chicken dance | the 7th DOF in the null space | 1 |
| 8 | What's ours, what's missing | wrap-up | 1 |

---

## 1. A normal muscle-up

**Show:** `ros2 launch muscleup final.launch.py` (side view). Let one full
13 s loop play.

**Say:**

* **The task:** the Unitree G1 hangs from a bar and does a muscle-up:
  hang, pull, transition over the bar, press to support, lower.
* **What we command:** only the pelvis: position and forward lean, through
  four keyframes (HANG → PULL → DIP → SUPPORT and back), joined by cubic
  splines. No joint angles are scripted.
* **What the IK must keep:** both hands on the bar, every joint in its
  limits. The torso follows its path as long as that's possible.
* **Point at, while it plays:**
  * **Hang** (pelvis 0.78 m below the bar): arms nearly straight, as
    straight as they get while still in reach.
  * **Pull:** leaning back (−0.20 rad) so the chest clears the bar.
  * **Transition:** upright while the chest passes the bar; **the wrists
    turn over the top of the bar**. That works because the grip leaves the
    roll about the bar free.
  * **Support** (0.19 m above the bar): leaning forward (+0.30 rad), arms
    nearly straight again.
  * **Lower:** the same in reverse; every loop repeats exactly.

**Know** (§18.1):

| Default muscle-up | |
|---|---|
| hands on the bar | worst 0.2 mm |
| torso | worst 17 mm, in z, lowering into the hang |
| elbows at hang / support | 0.95 / 1.05 rad (straight 1.45, our lock 1.30) |
| joints | max 2.30 rad/s, no oscillation, no limits reached |
| waist | ≤ 0.003 rad (held straight) |

**Likely questions:**

* **"Why is the torso 17 mm off if it's all reachable?"** **We're near
  straight arms on purpose, and near that singularity damping trades a
  little tracking for smooth joints.** At the hang the smallest singular
  value of `J_t` is 0.022, below γ_t = 0.05. Only there, only in z (§18.1).
* **"Would it balance?"** **Kinematics only, no forces, but the pelvis x
  waypoints keep the center of mass within about 2.4 cm of the bar's
  vertical plane.** The hands can roll on the bar, so they couldn't hold an
  off-center body (§16.2).
* **"How is it smooth?"** **A cubic spline per field; interior keyframes
  get the average of their neighbors' slopes, so the body flows through
  PULL and DIP; it only stops where a pose is held.** Position and velocity
  are continuous (§16.3).

---

## 2. The model and the solver

**Show:** keep it running. Optional: switch to the front view.

**Say:**

* **DOFs:** 35 = 6 floating pelvis + 29 joints. **The IK solves 23**:
  pelvis 6, waist 3, arms 7 + 7. Legs are in no task, so they're out and
  hang straight; the fingers are fixed angles that wrap the bar (§4).
* **The pelvis floats:** nothing holds it, so its velocity is part of the
  unknowns, and we broadcast `world → pelvis` ourselves. The body moves
  *because* the pelvis moves while the hands stay put (§6).
* **Each hand: 5 constraints.** Grip point on the bar (3) and palm axis
  along the bar (2). **Roll about the bar is free**, which the wrists need
  in the transition (§8).
* **Tasks** (all with the lecture's `ẋ_r = ẋ_d + λe`, λ = 20):

| Priority | Rows |
|---|---|
| primary | grip, 10 rows; plus a row for any joint about to pass a limit |
| task t | the primary rows + torso (6) + waist straight (3) = 19 |
| null space | joint goal: elbows tucked, wrists, elbow bent |

* **The solve: the lecture's GI §3 formula, used twice:**
  ```
  q̇_s = J_t† ẋ_rt + (I − J_t† J_t) q̇_goal        everything, joint goal in what's left
  q̇_c = J_p† (ẋ_rp − J_p q̇_s) + q̇_s              then correct the grip
  ```
  with damped inverses (GI §1.5). When everything is reachable the
  correction is ≈ 0. When it isn't, **the hands win and the torso gives**.

**Likely questions:**

* **"Do you need all those DOFs?"** **Not the legs: their columns are zero
  in every task, so they're out of the solve.** The pelvis is how the body
  moves; the waist is kept but held straight by task rows (§4.3).
* **"Why is the grip primary?"** **A hand off the bar is impossible; a
  torso a few cm off its path is just a slightly different muscle-up.**
  Joint limits rank with it because a joint can't pass its stop (§10.6).
* **"Why put the grip rows in task t too?"** **So the secondary finds a
  torso motion the hands can follow.** Without them the torso missed by up
  to 76 cm in the normal motion (§10.4).
* **"Why the waist rows?"** **Without them the waist pitch rides to its
  0.52 limit**; with them it stays within 0.003 rad (§10.5).
* **"How does it start?"** **Newton–Raphson onto the bar from an arms-up
  guess**: the IK step with λ = 1/dt is `Δq = J†e`, 300 times (§15).
* **"How is the orientation error defined for the grip?"** `a × ŷ` with
  `a` the palm axis: rotation axis × sin(angle), like `eR`; keep its x and
  z parts and the matching ω rows (§8.3).

---

## 3. Too low, then back (the straight-arm singularity)

**Show** (slider window, side view):

1. Drag **bottom** slowly from −0.78 down past −0.80 to about −0.95. Readout
   turns red at the hang: "out of reach: torso … cm above target".
2. Let it play a loop: arms straight, pelvis stops at about −0.78, hands
   stay on.
3. Drag back to −0.78 (or *reset to start*). It returns to green and the
   next loop is the normal one.

**Say:**

* **The singularity is a straight arm**: no joint can move the hand farther
  from the shoulder. In `J_t` that shows as a singular value dropping to
  0.006.
* **What we want:** hands stay on, torso stops at the edge of reach, no
  oscillation, arms bend again when the target returns.
* **How:** seven pieces (§17.3). Three are from class:
  * **damped inverse** (GI §1.5, Set 7): gain σ/(σ² + γ²), so the solver
    gives up the impossible direction instead of asking for infinite speed;
  * **primary/secondary** (GI §3): holds the hands;
  * **elbow-bent joint goal** (Set 7 3(c)): bends the arm back.

  The class never had a target that *stays* out of reach, so we added four
  limits: the **elbow lock** at 1.30 rad, the **torso error cap**
  (`emax = 0.10`), the **speed cap** (`vmax = 2.5`), and the **slider rate
  limit** (0.3 m/s).

**Know** (−0.95, §17.4):

| | |
|---|---|
| hands | 0.4 mm |
| torso | 170 mm short (stops at about −0.78) |
| joints | 2.55 rad/s, no oscillation; both elbows at 1.30 |
| recovery | torso within 10 mm 0.06 s after back in reach; next loops identical to normal |
| even at −3.0 | the same: hands 0.4 mm, 2.5 rad/s (the error cap) |

**Likely questions: "what if you removed X?"** (all measured, §17.3)

| Removed | What happens |
|---|---|
| damping | joints chatter: 1135 velocity reversals per loop |
| primary correction | hands 54 mm off the bar |
| bend goal | elbow stays locked; the motion never returns to normal |
| elbow lock + bend goal | elbow runs to 2.09, bent backwards, stays |
| both caps (at −3.0) | hands 1.27 m off, 232 rad/s |
| speed cap only (at −3.0) | 12 rad/s, hands 4.1 mm |

* **"Why not just more damping?"** **Damping acts all the time; the caps
  only act out of reach.** γ_t = 0.1 already makes the normal motion lag
  42 mm (§13.4).
* **"Why `emax = 0.10`, `vmax = 2.5`?"** 0.10 is the largest error cap that
  doesn't oscillate (0.15: thousands of reversals); 2.5 sits just above the
  normal motion's 2.30 rad/s peak, so neither touches the normal motion
  (§13).
* **"Why lock the elbow at 1.30, not 1.45?"** At 1.45 the elbow stops
  changing the reach and can get stuck; the URDF's 2.09 bends it backwards.
  1.30 is 99.7 % of the reach *(hand calc)* (§12.2).

---

## 4. Too high, then back

**Show:** drag **top** from +0.19 to about +0.35, hold through a support
phase, drag back (or *reset to start*).

**Say:** **the same singularity at the top: arms locked out in support.**
Same handling, nothing new in the code.

**Know** (+0.35): hands 0.5 mm, torso 157 mm short (stops at about +0.19),
waist 0.008 rad (its rows stop the body folding to gain a few cm), both
elbows at the lock, back within 10 mm 0.04 s after the target returns.

---

## 5. Uneven bars and hand spacing

**Show** (front view helps):

1. **Bar offset** to +0.20: the bar splits into two short bars, the right
   one 20 cm higher. Let a loop play. Back to 0.
2. **Hand spacing** to 0.70, then 0.85: the hang rises and the support
   drops; the readout goes red earlier. Back to 0.44.

**Say:**

* **Nothing in the IK changes**: each hand already has its own grip rows
  and target; the sliders just move the targets.
* **Which arm runs out first:** at the hang, the arm on the **higher** bar
  (its grip is farther from its shoulder); in support, the arm on the
  **lower** bar. At +0.20 the right elbow locks at the hang, the left one
  pressing into support.
* **The torso gives way toward the high bar by itself** (49 mm sideways),
  the waist bends only 0.05 rad, hands stay at 0.4 mm.
* **A wider grip tilts the arms outward**, so they reach less up and down:
  at 0.85 the pelvis stops at −0.61 / +0.03 instead of −0.78 / +0.19.

**Likely questions:**

* **"How does the readout know it's out of reach?"** **It asks the physical
  question: is an elbow on its lock, or is the command past the measured
  reach limits?** Not "is the torso error large", because the normal motion
  lags 17 mm (§19.4).
* **"What can't the IK handle?"** **Spacing past about 0.90 m: the hands
  can't both reach the bar at all.** That makes the primary itself
  infeasible, and nothing lower can absorb it, so the slider stops at 0.85
  (§17.6).
* **"Why rate-limit the sliders?"** **A slider can jump 0.5 m in one mouse
  move, and for offset and spacing that's a step in the grip target.**
  Without the limit, all sliders jumped at once: hands 58 cm off,
  223 rad/s. 0.3 m/s is the muscle-up's own peak pelvis speed, and the rate
  is fed forward into `ẋ_d` (§19.3).

---

## 5a. Every slider at its extreme (optional, if asked "what if you push everything?")

**Show:** bottom −1.20, top +0.60, offset +0.40, spacing 0.85; let two
loops play; *reset to start*.

**Know** (§17.5): hands 1.4 mm worst, joints 2.94 rad/s, 17 reversals in
55 s, only the elbows reach a limit, and every loop after the reset is the
normal one. Without damping: 10 594 reversals; without the primary
correction: hands 145 mm off.

---

## 6. The typewriter (demo 2)

**Show:** `ros2 launch muscleup final.launch.py case:=typewriter view:=muscleup.rviz`

1. At 0 it's a plain pull-up.
2. Drag **amplitude** to 0.10, then 0.15: the body swings 10–15 cm toward
   each hand at the top; green.
3. Drag to 0.20, then 0.40: red at each side.
4. Back to 0.

**Say:**

* **Only the torso target moves**; the hands stay put. The pattern is
  one number per keyframe (left, right, left, right) times the amplitude.
* **What stops it is a wrist, not an elbow:** swinging toward the left
  hand, the left forearm twists to keep the palm along the bar, and the
  wrist roll reaches its limit (±1.97) from about 0.20. Its limit row is
  primary, so it holds; the torso stops short sideways.
* **Why at the top of the pull-up:** bent elbows leave room to move; at a
  straight-arm hang, 5 cm sideways already locks an elbow.

**Know** (§18.3):

| A | torso short sideways | at a limit | readout |
|---|---|---|---|
| 0.15 | 21 mm | none | green |
| 0.20 | 38 mm | wrist rolls | red at the sides |
| 0.40 | 243 mm | wrist rolls | red at the sides |

Hands ≤ 0.7 mm throughout; every loop repeats.

* **"Why is it red at 38 mm but the muscle-up is green at 17 mm?"** The
  typewriter's elbows never lock, so it also turns red when the torso
  misses sideways by more than 3 cm; in reach it trails at most 21 mm.
* **"Why do reversals appear at 0.20?"** The wrist limit rows switch on and
  off at each side; the hands stay on and the loop repeats.

---

## 7. The chicken dance (demo 3)

**Show:** `ros2 launch muscleup final.launch.py case:=chicken view:=muscleup.rviz`

**Say:**

* **The arm's 7th DOF:** with the shoulder and the hand fixed, a 7-joint
  arm can still swing its elbow around the shoulder–wrist line.
* **How we drive it:** only the shoulder-roll **goal** changes (0.20 ↔ 1.2
  rad, three times). It goes through the null-space projector
  `I − J_t† J_t`, which keeps only the part that doesn't move the hands or
  torso: the elbow swivel. That's Set 7 3(c)'s secondary task, on the
  shoulder.
* **Why at the top of the pull-up:** the swivel circle shrinks to nothing
  as the arm straightens.

**Know** (§18.4): shoulder roll reaches 0.25 ↔ 0.80 (only what the null
space allows); hands 0.06 mm; torso 5.7 mm (the damped projector leaks a
little; the feedback pulls it back); joints ≤ 1.0 rad/s.

* **"Why doesn't it reach 1.2?"** **It's a goal, not a task**: it only gets
  what the null space allows.
* **"Is the same mechanism in the muscle-up?"** **Yes**: the shoulder-roll
  goal at 0.20 is what keeps the elbows tucked the whole time (§11).

---

## 8. Wrap-up: what's from class, what's ours, what's missing

**From class:** velocity IK with `ẋ_d + λe` and the stored error; damped
inverse; primary + secondary; joint goal and the bent-elbow goal; extra
task rows; chains from a common root; the HW5 `KinematicChain`; cubic
splines; Newton–Raphson start.

**Ours:** the floating pelvis as 6 unknowns; the 5-row grip with free roll;
nesting GI §3 twice; joint limits as primary rows; the elbow lock; the two
caps; the slider window, rate limit and feedforward; the knot velocities.
The full list with sources is [`REFERENCE_CHECK.md`](REFERENCE_CHECK.md).

**Not modeled:** forces and torques (could the G1's shoulders lift it?),
dynamics and swinging, collisions with the bar, finger contact.

**If asked what we'd do next:** add a torque check per pose (static
gravity torques `Jᵀ F`), and a quintic spline for continuous acceleration.

**If asked "what changed since update 2?"** Balanced waypoints, tucked
elbows, joint limits as primary rows with the elbow lock, and the
lecture's primary/secondary with damping in place of a weighted
pseudo-inverse; then the caps and sliders for the out-of-reach tests
(§23 Q41).
