# Presentation

The demo in order: what to show, what to say, and what the instructor is
likely to ask, with answers. Lead with the **bold sentence** of each
answer, then back it with the number.

**Where the numbers come from.** Values like γ, λ, `emax` or the slider
ranges are **set in the code**. Every other number was **measured offline**
by a test script (written by Claude, not part of the package or the repo)
that runs the package's own IK, scenarios and node loop without ROS, one or
more loops per case. A few are worked out by hand from other numbers; those
are marked *(hand calc)*. The class didn't ask for these exact metrics:
Set 7 judged runs from joint position/velocity plots (spikes, oscillation,
lag), and ours are numeric versions of the same things (study guide §18.1). More detail on any point is in
[`STUDY_GUIDE.md`](STUDY_GUIDE.md): the IK and the caps in Part I
(§10–§12, §17), the cases in Part II, the slider window in §34. Symbols
follow the lecture notes: `q_c`, `ẋ_r = ẋ_d + λe`, `J_p`/`J_t`, `q̇_s`,
`q_goal`, and `J†` for the damped inverse (`J_Dinv` in the notes).

## Before you start

* Build and source once (`commands.md` sections 1–2).
* Open two Ubuntu terminals, both sourced. Have these ready to paste:

The three demos:

| Part | Demo | Command |
|---|---|---|
| 1, 3, 4, 5 | 1. muscle-up with sliders | `ros2 launch muscleup final.launch.py` (part 5: add `view:=muscleup.rviz`) |
| 6 | 2. typewriter | `ros2 launch muscleup final.launch.py case:=typewriter view:=muscleup.rviz` |
| 7 | 3. chicken dance | `ros2 launch muscleup final.launch.py case:=chicken view:=muscleup.rviz` |

Backups, in case a slider misbehaves:

| Part | Command |
|---|---|
| 3 | `ros2 launch muscleup final.launch.py case:=extend_low` |
| 4 | `ros2 launch muscleup final.launch.py case:=extend_high` |
| 5 | `ros2 launch muscleup final.launch.py case:=asym view:=muscleup.rviz` |

* Put the slider window next to RViz, not on top of it. Its readout
  (commanded vs actual z, and y in the typewriter, and how far short) is
  the only place the requested vs achieved position is shown. Green: in reach. Red: out of
  reach (an elbow is at the lockout; in the muscle-up, the target is past
  where the arms go straight; in the typewriter, the torso misses sideways
  by more than 3 cm). The blue
  triangle under each slider marks the start value.
* Have the clips ready in case RViz or the VM misbehaves.

---

## 1. A complete, normal muscle-up

**Show:** `ros2 launch muscleup final.launch.py` (side view). Let one
full loop play (13 s).

**Say:**

* **The task in one sentence:** the Unitree G1 hangs from a bar and does a
  muscle-up: hang, pull, transition over the bar, press to support, lower.
* **What we command:** the pelvis (torso) path. Keyframes HANG → PULL →
  DIP → SUPPORT, joined by cubic splines, give the pelvis position and
  orientation over time. We also set the leg posture and where the
  elbows should sit.
* **What the solver must keep:** both hands gripping the bar (grip point
  on the bar, palm axis along the bar) and every joint inside its limits.
  The torso follows the commanded path as long as that is possible.
* **What to point at while it plays:**
  * **Hang:** the arms are nearly straight. The default is as straight as
    they get while still in range: pelvis 0.78 m below the bar.
  * **Pull:** the body leans back (pitch −0.20) so the chest can clear the
    bar.
  * **Transition:** upright while the chest passes the bar. The wrists
    turn over the top of the bar. That works because roll about the bar is
    left free.
  * **Support:** the body leans forward (pitch +0.30), pelvis 0.19 m above
    the bar, again with the arms as straight as they get in range.
  * **Lower:** the same path in reverse, and the next loop repeats exactly.

**Know:**

| Measured (default muscle-up) | |
|---|---|
| hands on the bar | worst 0.2 mm |
| torso | worst 17 mm off (only in z, while lowering into the hang) |
| elbows at the hang / support holds | 0.96 / 1.05 rad (straight is 1.45, the IK stops at 1.30) |
| joints | max 2.30 rad/s, max 0.023 rad in one 10 ms step, no oscillation |
| joint limits | none reached |

**Likely questions:**

* **"Why is the torso 17 mm off if everything is reachable?"**
  **We're close to straight arms on purpose, and near that singularity the
  damping trades a little tracking for smooth joint motion.** At the hang
  the smallest singular value of `J_t` (0.049) is right at γ_t = 0.05.
  It's only there, only in z, and the torso catches up as the arms bend.

* **"Is this physically realistic? Would it balance?"**
  **It's kinematics only, with no forces or torques, but we placed the
  pelvis waypoints so the center of mass stays over or under the bar.** The
  hands can roll on the bar, so they can't hold a body whose center of mass
  is in front of or behind it. Update 2's waypoints put it 19 cm behind
  (about 67 N·m *(hand calc)* against wrists rated for 5 N·m). The retuned x values keep
  it within about 2.4 cm of the bar's vertical plane.

* **"How did you choose the waypoints?"**
  **Lean back to pull, upright while the chest passes the bar, lean forward
  in support: that's how a person does it.** The x values were then
  adjusted for balance (above). The legs hang straight, because they're in
  no IK task and just follow their joint goal.

* **"How do you make the motion smooth?"**
  **Every field is a cubic spline through its keyframes.** Interior
  keyframes get the average velocity of the two segments next to them, so
  the body flows through PULL and DIP without stopping. It stops only where
  a pose is held. Position and velocity are continuous.

---

## 2. The robot model and solver setup

**Show:** keep the muscle-up running, or switch to the front view
(`view:=muscleup.rviz`). Point at the joints as you name them.

**Say:**

* **The model:** G1 with 29 joints: 12 legs, 3 waist, and **7 per arm**
  (shoulder pitch, roll, yaw; elbow; wrist roll, pitch, yaw). The fingers
  are fixed, wrapped around the bar. The pelvis floats: it has 6 DOFs of
  its own.
* **What the IK solves for:** 23 velocities: pelvis linear and angular
  velocity (6), waist (3), both arms (14): `q̇_c`, N = 23. The legs are
  not in the IK; they just follow their joint goal.
* **Forward kinematics:** our HW5 `KinematicChain`, one chain per hand,
  pelvis → waist → arm → palm. The hand Jacobian is 6×23 and includes the
  pelvis columns, because moving the pelvis moves the hands (Multiple
  Kinematic Chains).
* **The grip, 5 constraints per hand:** 3 for the grip point and 2 to keep
  the palm axis along the bar. **Roll about the bar is free**, the way a
  hand can rotate around a bar. That's what lets the wrists turn over in
  the transition.
* **The 7th DOF:** each arm has 7 joints. With the hand pose fixed, one
  motion is left: the elbow swinging around the shoulder–wrist line
  (elbows in vs "chicken wing" out). **We set it with a shoulder-roll
  joint goal (tucked, 0.20 rad) in the null space** (GI §3.3), so it never
  disturbs the hands or torso. A shoulder-yaw goal stops the upper arm
  from twisting.
* **Mirrored or separate?** **Both arms are solved together in one IK,
  each with its own chain and its own grip target.** They are not mirrored
  copies. The limits and joint goals are mirrored because the robot is
  symmetric, but nothing forces the arms to match. The asymmetric and
  uneven-bar cases depend on that.
* **Torso: all 6 pelvis components are prescribed** (position and
  orientation). We tested leaving some free; prescribing all 6 is what we
  kept (see the question in section 5).
* **The solver: the lecture's primary + secondary (GI §3), damped inverses
  only.**
  1. **Primary (`J_p`): grip + joint limits.** These never give.
  2. **Secondary (`q̇_s`):** solve *everything* at once (grip, torso, and 3
     rows holding the waist straight: task t), with the **joint goal**
     (elbows in, wrists, elbow bent) in its null space.
  3. **Primary correction:** add the smallest motion that puts the hands
     back where the grip wants them. When everything is reachable, it's
     zero. When the torso is out of reach, it's what keeps the hands on
     and makes the torso give.

  ```
  ẋ_r  = ẋ_d + λ e                                   (IK §3.2)
  q̇_s  = J_t† ẋ_rt + (I − J_t† J_t) q̇_goal            (GI §3, §3.3)
  q̇_c  = J_p† (ẋ_rp − J_p q̇_s) + q̇_s                  (GI §3)
  J†   = Jᵀ (J Jᵀ + γ² I)⁻¹                          (GI §1.5, damped)
  ```

**Know (DOF count):** 23 unknowns. The grip takes 10, the torso 6
and the waist 3, which leaves 4 for the joint goal: 2 per arm (elbow
swivel and roll about the bar).

**Likely questions:**

* **"Why the primary correction? Why not one solve?"**
  **One solve with all rows equal is least squares: it splits the error,
  so the hands come off the bar.** We tested it (one solve, no
  correction, like update 1): at straight arms the hands came 53 mm off
  the bar, and up to 91 mm for a target further away. With the correction, `J_p q̇_c ≈ ẋ_rp` whatever the
  secondary did, so the hands stay at 0.1 mm and only the torso gives.

* **"Why are the grip rows in task t too, not just in the primary?"**
  **So the secondary already moves the pelvis in a way the hands can
  follow.** With the torso alone in the secondary (GI §3.1 explicit
  secondary motion), the correction undid most of the pelvis motion and
  the torso missed by 30–90 cm even in the normal muscle-up.

* **"Why hold the waist with task rows?"**
  **Because the plain damped inverse treats the waist like any arm joint,
  and it folded to its 0.52 limit pressing to support.** A person keeps
  their trunk straight, so we add 3 rows `λ(0 − q_waist)`, like Set 7
  2(b)'s extra task row. They're below the grip, so the waist still bends
  when the grip needs it (0.05 rad at most, in `asym`).

* **"Why are joint limits in the top task, with the grip?"**
  **A joint can't physically pass its stop, so the torso has to work around
  it, not the other way.** Each step we solve, predict where the joints
  land, and for any joint that would cross a limit we add a row "this joint
  lands exactly on its limit" to the primary and solve again. It's the
  extra task row from Set 7 2(b). Clamping after the solve instead would pull the
  hands off the bar. Overshoot is 0.0000 rad in every case.

* **"Why damping, and why those values?"**
  **Near a singularity the plain pseudo-inverse asks for huge joint
  speeds; damping caps the gain at 1/(2γ) *(hand calc)*.** γ_t = 0.05 on task t, the
  value from Set 7 3(b): that's where the straight-arm singularity is.
  γ_p = 0.02 on the grip: its Jacobian is never singular (the pelvis
  columns can always move the hands), so it can be nearly exact. Without
  damping, the joints chatter at straight arms (2138 velocity reversals in
  one loop).

* **"Did you use a weighted inverse?"**
  **No. Only the lecture's damped inverse.** The one job a weight would do
  here, keeping the waist straight, is done by the waist task rows.

* **"Why is the pelvis a floating base instead of rooting the chain at a
  hand?"**
  **With two hands on the bar, rooting at one hand makes a closed loop;
  rooting both chains at the pelvis keeps them symmetric and makes the
  torso task trivial (`[I₆ 0]`).** The pelvis columns of the hand
  Jacobian are `[I, −(p_hand − p_pelvis)×]` for translation and `[0, I]`
  for rotation.

* **"How does it get onto the bar at the start?"**
  **Newton–Raphson (IK §1):** start with the arms up, then run 300 IK
  steps with λ = 1/dt and the pelvis held still. Each step is then
  `Δq = J† e`, the Newton–Raphson update, until the hands are on the bar.

* **"Gains?"**
  λ = 20 /s task feedback (as hw5/hw6), λ_s = 5 /s joint goal (as Set 7),
  γ_p = 0.02, γ_t = 0.05, dt = 10 ms (100 Hz). Two caps: the torso error
  fed back is at most 0.10 m or rad, and `q̇_s` is scaled so nothing moves
  faster than 2.5 (see the caps questions in section 3).

---

## 2a. Singularities: how we handle them

Say this before the slider demos: parts 3–5 are the singularities, live.

**Where:** an arm is singular when it's straight. The hang and support use
nearly straight arms on purpose, and the sliders ask for more than straight
arms can give.

**What we want at a singularity:** hands stay on, torso stops at the edge
of reach, no oscillation, and the arm bends again when the target comes
back.

**Seven pieces** (detail and numbers: study guide §17.0):

| Piece | From class? | Why (for ours) | Without it (measured) |
|---|---|---|---|
| **Damped inverse**, γ_t = 0.05 | **Yes**, GI §1.5 / Set 7 3(b) | — | 2138 velocity reversals per loop at straight arms |
| **Elbow-bend goal** in the null space | **Yes**, Set 7 3(c) | — | (with the lock also off) the elbow stays straight or bent backwards and never bends again |
| **Primary correction** (grip first) | **Yes**, GI §3 | — | hands 53 mm off the bar (145 mm with every slider at its limit) |
| **Elbow lock at 1.30** (a limit row in the primary) | Ours, from Set 7 2(b)'s extra row | the URDF allows 2.09 (bent backwards); at exactly straight (1.45) the elbow barely responds, so stop just short, at 99.7 % of the reach *(hand calc)* | with the bend goal on, the elbow reaches 1.42 and still recovers: it's a safety margin |
| **Torso error cap** `emax = 0.10` | Ours | for an unreachable target `λe` grows without bound; cap it at `λ·emax = 2 m/s` *(hand calc)* | pelvis held 0.40 m sideways: about 4100 reversals per loop |
| **Speed cap** `vmax = 2.5` | Ours | `q + dt·q̇` is a linearization: keep each step small | big slider drag: 8.9 rad/s, hands 1.8 mm |
| **Slider rate limit** 0.3 m/s | Ours | a slider can jump 0.5 m: a step in the grip target | all sliders jumped at once: hands 58 cm off, 223 rad/s |

**Say:** *"Three pieces are straight from class: the damped inverse, the
bent-elbow secondary task from Set 7, and the primary/secondary structure
that keeps the hands on. The class never had a target that stays out of
reach, so we added four safety limits: an elbow lock just short of
straight, a cap on the torso error, a cap on joint speed, and a rate limit
on the sliders. Each one fixes a failure we measured with it removed."*

---

## 3. Slider demo: too low, then recover

This is the case the instructor emphasized. Take your time here.

**Show:** the slider window from the muscle-up launch.

1. **Start bent:** drag *bottom* up to about −0.65 and let the robot reach
   the hang. The elbows are clearly bent.
2. **Lower through straight arms:** drag *bottom* slowly down past −0.80
   to about −1.0. The target follows the slider at 0.3 m/s, so it never
   jumps.
3. **Pause** there through a hang.
4. **Bring it back:** drag to −0.78 (or press *reset to start*).

If the timing is awkward (the hang comes once per 13 s loop), use the
scripted version: `case:=extend_low` does bent hang → full extension →
commanded 17 cm past reach → hold → back → a normal pull-up.

**How the sliders work** (say it once, here; detail in study guide §34.1):

* **Each case lists its sliders** as `(key, label, lo, hi, start)`; the
  window (`Sliders` in `node.py`, Tk in its own thread) makes one slider
  per entry. Moving a slider only writes one number.
* **Every 10 ms the node moves its copy toward the slider at most
  0.3 m/s** and passes it, with its rate, to the scenario
  (`sc.knob`), which **rewrites the keyframes**: *bottom* / *top* set the
  pelvis z of the hang and support keyframes, *bar offset* moves the
  left grip down and the right grip up by half the offset each, *Hand
  spacing* moves both grips out along the bar, and the typewriter's
  amplitude scales the sideways swing. The slider's speed is fed forward
  into `ẋ_d`, so a moving bar is tracked, not trailed.
* **The IK never knows about the sliders.** It just gets the next target.
  Out of reach is handled exactly as in every other case (section 2a).
* **The readout** is computed by the node every tick: red if an elbow is
  on its 1.30 lock or the height is past the reach limits (which move with
  the offset and spacing); in the typewriter, also if the torso is more
  than 3 cm off sideways.

**Say / point at:**

* **Requested vs achieved:** the window shows commanded z going down while
  actual z stops at about −0.78 to −0.80, and the red "out of reach: torso
  X cm above target".
* **Why the normal muscle-up stays green:** near the bottom the torso lags
  up to 1.7 cm (damping near straight arms), but no elbow reaches the
  lockout, so it is still in reach. The readout goes red only when the arm is
  actually straight, not on a small tracking error.
* **The grips hold:** the hands stay on the bar the whole time.
* **What gives way:** only the torso height. It stops where the arms are
  straight.
* **The terminal** prints "left arm straight (elbow at the lockout): out
  of reach" and the same for the right. Both go together because the case
  is symmetric.
* **Recovery:** as soon as the target is back in reach, the readout turns
  green, the torso catches up, and the motion carries on as normal.
* **How the slider works** (if asked): the window runs in its own thread
  and only writes two numbers. Every 10 ms the node moves the bottom/top
  heights toward them at most 0.3 m/s (the muscle-up's own peak speed, so
  the target never jumps) and rewrites the z of the hang and support
  keyframes. The IK just sees a new target. Red means an elbow is held at
  its lock, or the command is past −0.80 / +0.21 (measured where the arms
  lock); green otherwise. Study guide §34.

**Know (`extend_low`, target −0.95):**

| | |
|---|---|
| arms straight | when the command passes about −0.81 (t = 3.64); the pelvis stops at −0.78 |
| torso | 170 mm short, almost all in z (x 8 mm) |
| hands | 0.1 mm |
| joints | max 1.37 rad/s, max 0.014 rad in one step, 0 velocity reversals |
| limits | only the elbows, held at 1.30, no overshoot |
| recovery | back within 10 mm **0.14 s** after the target returns; the next loop repeats exactly |

Slider dragged well past both limits (−0.95 / +0.35) and back: hands
0.5 mm, 2.55 rad/s, nothing crossed, no oscillation. Even −1.2 / +0.6:
hands 0.9 mm.

**Likely questions:**

* **"What exactly happens at full extension?"**
  **The arms are singular: no joint motion can move the hands farther from
  the shoulders, so the body can't go lower.** In the math, `J_t` loses
  rank (smallest σ 0.006). The damped inverse turns 1/σ into σ/(σ² + γ²)
  → 0, so the secondary stops asking for more, the caps keep the request
  finite, and the primary correction holds the hands on the bar.

* **"Why does the elbow stop at 1.30 if straight is 1.45?"**
  **At exactly straight the elbow has no effect on the reach, so an elbow
  stopped there would never bend again** (with the lock and the bend goal
  both removed, it stays at 1.45 for the rest of the run). 1.30 is still
  99.7 % of the full reach *(hand calc)*. The URDF allows 2.09, which would bend the arm backwards.

* **"Why does it recover cleanly?"**
  **Three things:** the elbow limit short of the singularity, a bent-elbow
  joint goal (gain 0.1 × λ_s, like Set 7 3(c)'s elbow secondary task) that
  makes the arm bend again, and wrist goals at their muscle-up values so
  the forearm doesn't unwind while the arm is straight.

* **"Why not just clamp the commanded height?"**
  **We wanted the IK itself to handle an impossible request, which is the
  point of the test.** The torso error fed back is capped (0.10), so even
  a target 72 cm out of reach asks for a bounded speed. With
  `target:=-1.5` the behavior is the same: hands 0.3 mm, 2.5 rad/s, no
  oscillation.

* **"What are the caps, exactly? Where did they come from?"**
  **Two caps, both our own additions: the homework never asked for an
  unreachable target. Each fixes a failure we measured, and neither acts
  during the normal muscle-up.**
  * **Error cap, `emax = 0.10`.** Before building the torso reference,
    the torso position error and rotation error are each scaled down to
    length 0.10 if longer. So the feedback `λe` is at most 2 m/s *(hand
    calc: 20 × 0.10)*, however far the target is. *Why:* λe grows without bound for an impossible
    target, and the joints oscillate (about 4100 velocity reversals per
    loop with the pelvis held 0.40 m sideways, without it). *Why 0.10:* we
    swept it. 0.15 and up oscillate (about 4100 reversals); smaller values
    make the torso stop further short (250 mm at 0.02 vs 158 mm). 0.10 is the largest that doesn't oscillate. The
    normal muscle-up's error is 17 mm, so it never acts there.
  * **Speed cap, `vmax = 2.5`.** After the secondary solve, if any joint,
    the pelvis linear speed or the pelvis angular speed in `q̇_s` is over
    2.5, the *whole* `q̇_s` is scaled down so the fastest is 2.5. Scaling
    keeps its direction, so it's the same motion, slower. The grip
    correction is added after, so the hands are still held. *Why:* near
    straight arms one 10 ms step can be too big for the linearization,
    and the hands slip (dragging to −1.2: 8.9 rad/s and 1.8 mm without
    it, 2.5 rad/s and 0.9 mm with it). *Why 2.5:* the normal muscle-up's
    own peak is 2.30, so 2.5 never touches it. 1.5 would make the normal
    motion lag 48 mm; 1.0, 208 mm.
  * **Both off:** a −3.0 target throws the hands 1.3 m off the bar at
    239 rad/s (6159 reversals). With either one on, it behaves: they back
    each other up.

* **"Why not just more damping instead of a speed cap?"**
  **Damping acts on every motion, all the time; the cap only acts when
  something's out of reach.** γ_t = 0.1 would make the normal muscle-up
  lag 34 mm and still reach 7 rad/s on a big drag; 0.3 lags 145 mm. So we
  keep Set 7's 0.05 and add the cap.

* **"What would happen with no damping / no primary correction?"**
  **We tested both, then took the switches out of the final code.**
  Without damping (γ ≈ 0) the hands stayed on but the joints chattered at
  the straight-arm singularity (2138 velocity reversals in one loop of
  `extend_low`). Without the primary correction the
  hands came 53 mm off the bar.

---

## 4. Slider demo: too high, then recover

**Show:** drag *top* up past +0.21 to about +0.35, hold through a support
phase, drag back to +0.19 (or *reset to start*). Scripted backup:
`case:=extend_high` (support, then the pelvis is pushed to +0.40, held,
brought back).

**Say:**

* **What limits it:** the same thing as at the bottom, mirrored. In
  support the body is on top of straight, locked-out arms, so the
  shoulders can't get any higher above the hands. The elbows hit the
  1.30 lockout when the command passes about +0.21; the pelvis stops at
  +0.19.
* **The waist stays straight** (0.008 rad): its task rows stop the body
  folding at the waist to gain a few cm.
* **What gives way:** the torso height again. The hands stay on.
* **Recovery:** same as the bottom.

**Know (`extend_high`, target +0.40):**

| | |
|---|---|
| arms straight | at t = 7.44, both together |
| torso | 207 mm short at the worst (all in z) |
| hands | 0.2 mm |
| limits | elbows only, no overshoot |
| joints | max 2.5 rad/s, max 0.025 rad in one step, 1 small reversal |
| recovery | **0.56 s** after the command is back under +0.21; the lowering afterwards is the normal one |

**Likely questions:**

* **"Why is the top limit so close to the support height?"**
  **Support already needs fairly straight arms: lockout is only about 2 cm
  above our default (+0.19 vs +0.21).** That's why the default is the
  highest support that still tracks.

* **"Couldn't it get higher by bending at the waist?"**
  **A little, but we ask the waist to stay straight (3 task rows), and
  those rows win over an unreachable torso height.** They're below the
  grip, so the waist would still bend if the grip needed it.

* **"Before your fix, did this recover?"**
  **No: without the bent-elbow goal the arms stayed straight after the
  press, and the lowering ran about 10 cm off.**

---

## 5. Uneven bars and grip width (demo 1 sliders)

**Show:** the same muscle-up window. The front view shows this best: Ctrl+C
and relaunch with `ros2 launch muscleup final.launch.py view:=muscleup.rviz`.

1. **Bar offset:** drag it to +0.20 and let a loop play, then to +0.40.
   The readout goes red at the hang and at the top. Drag back to 0.
2. **Hand spacing:** drag it to 0.70, then 0.85, and watch the hang get
   shallower. Press *reset to start*.

**Say:**

* **Directions** (front view): y is along the bar, + the robot's left;
  z is up. *bar offset* + means the right bar is higher, − the left. Each
  bar moves half the offset, up to ±0.40, and the hands follow the bars at
  0.3 m/s.
* **Two grips, one torso:** each hand has its own target, and its 5 rows
  are separate rows of the primary. Nothing in the IK is special for this.
  The bars are drawn from the targets.
* **The robot keeps doing the muscle-up as far as its arms allow:** the arm
  on the higher bar runs out at the hang, the arm on the lower bar at the
  top. The readout goes red; the hands stay on (≤ 0.5 mm). Back to 0 and
  it recovers.
* **A wider grip tilts the arms out,** so they reach less far up and down:
  the pelvis stops higher in the hang, and the readout's limits move with
  the spacing.

**Know:**

| | |
|---|---|
| bar offset ±0.40 | torso up to 20 cm short; elbows locked about 8 s of the 13 s loop; hands ≤ 0.5 mm |
| hand spacing 0.70 / 0.85 | pelvis stops at −0.71 / −0.61 in the hang (−0.78 at 0.44); hands ≤ 1.5 mm |
| scripted | `offset:=0.2`, `spacing:=0.7` |

**Likely questions:**

* **"Why does the spacing slider stop at 0.85?"**
  **At about 0.90 m the arms can't reach both grip spots at all.** That
  breaks the grip, the one task we never let give, so nothing lower down
  can absorb it and the IK fails (hands 2–4 cm off, joints thrashing).
  Below 0.25 the joints start to wobble.

* **"What about asymmetric grips: which arm runs out first?"**
  **The arm whose grip is farther from its shoulder.** Backup:
  `case:=asym view:=muscleup.rviz` (feasible asymmetric grip, then the
  right grip raised toward +0.45, then the torso lowered toward −0.85). The
  right arm goes straight once its grip is about 0.20 m up. The hands stay
  on (≤ 0.5 mm) and the torso gives way: at worst 27 cm high and 10 cm
  toward the high hand. The **left arm absorbs it**: its elbow bends
  further (−0.30 → −0.60). The waist barely moves (≤ 0.05 rad). Hands
  first, then torso, and the torso gives way in exactly the direction the
  limiting arm needs.

* **"Did you try prescribing less of the torso?"**
  **Yes, then removed it: we prescribe all 6.** We tested four modes on a
  hard asymmetric reach (right grip 0.10 m up, pelvis held low and
  centered):

  | Mode | Prescribed | Torso error | Free components did |
  |---|---|---|---|
  | `full` | all 6 | 21 mm (missed) | — |
  | `pos` | x y z | 23 mm (missed) | yawed 29°, pitched 14°: no help |
  | `upright` | x z pitch yaw | **10 mm** | slid 57 mm toward the high bar, rolled 5° |
  | `height` | z | 11 mm | slid 89 mm, plus 18 mm in x, 16° pitch and 21° yaw nobody asked for |

  For one hard reach, freeing the sideways shift and roll (`upright`)
  halved the miss. But over a whole muscle-up on uneven bars, freeing the
  roll let the body roll about 100° sideways over the bar, and prescribing
  only the height let it wander. Prescribing all 6 keeps the body level,
  and the torso still gives way when it has to.

* **"Could the arms be mirrored here?"**
  **No, and they aren't:** each arm has its own target and they share only
  the torso. With uneven bars one elbow bends while the other is straight.

---

## 5a. Every slider at its limit at once

**Show** (if there's time, or if asked "what if you push everything?"): in
the muscle-up window drag *bottom* to −1.20, *top* to +0.60, *bar offset*
to +0.40 and *hand spacing* to 0.85, all together. Let two loops play. Then
press *reset to start*.

**Say:**

* **This asks for every singularity at once:** both arms straight at the
  hang, both locked out at the top, one arm out of reach at the bottom
  (higher bar) and the other at the top (lower bar), and a wide grip that
  shortens the reach everywhere.
* **Each tick the same chain handles it:** the targets move toward the
  sliders at 0.3 m/s → the torso error is capped → the damped solve gives
  up the unreachable torso direction → the speed cap scales the step →
  the primary correction holds the hands → the elbows stop at 1.30 → the
  bend goal brings them back once the target returns. The readout is red
  while an elbow is locked or the height is past the reach limits.
* **What you see:** the robot keeps doing a muscle-up as far as its arms
  allow, the hands stay on the bars, the terminal prints "arm straight
  (elbow at the lockout): out of reach", and after Reset it's the normal
  muscle-up again.

**Know** (test script, 26 s at the extremes):

| | |
|---|---|
| hands | ≤ 1.4 mm |
| joints | ≤ 2.96 rad/s, 16 velocity reversals in the whole run |
| at a limit | only the elbows, about 9 s each at 1.30 |
| torso | up to 0.8 m from the target (the target is that far out of reach) |
| after Reset | the last loop repeats the one before exactly |
| one piece removed | rate limit: hands 58 cm off, 223 rad/s · primary correction: 145 mm · both caps: 11.7 rad/s · damping: 10492 reversals |

**Likely question: "Is there anything the sliders can't do?"**
**Yes: a grip wider than about 0.90 m.** Then the arms can't reach both
grip spots at all, which breaks the grip itself, the primary task that
never gives, so nothing lower can absorb it. That's why the spacing slider
stops at 0.85.

---

## 6. The typewriter: side to side in the pull-up (demo 2)

**Show:** `ros2 launch muscleup final.launch.py case:=typewriter view:=muscleup.rviz`
(front view). Each 13 s loop: straight-arm hang → pull-up → side to side
twice (left, right, left, right) → middle → lower. Its own window has one
slider, *side to side*, starting at 0.

1. **Amplitude 0:** let one loop play. It's a plain pull-up and lower.
2. **Small:** drag to 0.10. Each swing now goes 10 cm toward each hand.
   Green.
3. **To the limit:** drag to 0.20, then 0.40. Red at each side from about
   0.20.
4. **Back:** drag to 0 or press *reset to start*.

**Say:**

* **Directions:** y is along the bar, + the robot's left, − its right
  (x is forward, the way the robot faces; z is up). The slider is the
  swing's size, 0 to 0.40 m.
* **Only the torso target changes.** The swing keyframes get pelvis
  `y = ±A`; the spline through them is `A` times a fixed pattern. When the
  slider moves, that rate is fed forward into `ẋ_d` too. The hands'
  targets don't change. Nothing in the IK is special for this case.
* **Why the pull-up position:** the elbows are bent, so there is room to
  move. At the straight-arm hang, 5 cm sideways was already enough to lock
  an elbow.
* **What limits first: the near wrist roll,** at about 0.20 m. Swinging
  toward the left hand, the left forearm has to twist to keep the hand's
  axis along the bar, and the left wrist roll reaches its limit. Its limit
  row is in the primary, so it holds; the body can't follow further.
* **What gives way: the torso, sideways, at each side.** The hands stay on
  (≤ 0.7 mm), the elbows stay bent, nothing passes a limit. On the way back
  to the middle the torso catches up.

**Know** (one loop at each amplitude):

| amplitude | hands | torso short sideways | at a limit | readout |
|---|---|---|---|---|
| 0.10 | 0.1 mm | 13 mm | none | green |
| 0.15 | 0.2 mm | 21 mm | none | green |
| 0.20 | 0.4 mm | 38 mm | near wrist roll | red at the sides |
| 0.30 | 0.7 mm | 119 mm | near wrist roll | red at the sides |
| 0.40 | 0.7 mm | 243 mm | near wrist roll | red at the sides |

**Likely questions:**

* **"Why is the torso 1–2 cm off even when it's in reach?"**
  **The torso is the lower-priority task, with damping γ_t = 0.05, and the
  swing is a moving target,** so it trails a little. It grows as the arms
  twist toward the wrist limit.

* **"When does the window turn red?"**
  **When the torso misses sideways by more than 3 cm, or an elbow locks.**
  The elbows never lock here, so without the sideways rule the window
  would stay green while the torso is 24 cm off. In reach it trails at
  most 21 mm (at 0.15), so 3 cm leaves a margin; from 0.20 it's over.

* **"Why stop the slider at 0.40?"**
  **By then the torso is already 24 cm short at each side; further shows
  nothing new.** From 0.20 there are a few velocity reversals per loop
  (7 at 0.20, 20 at 0.40) as the wrist limit rows switch on and off; the
  hands stay on and every loop repeats exactly.

---

## 7. The chicken dance: the 7th DOF (demo 3)

**Show:** `ros2 launch muscleup final.launch.py case:=chicken view:=muscleup.rviz`
(front view). Each 12.5 s loop: straight-arm hang → pull-up → flap both
elbows out and in three times → lower.

**Say:**

* **Each arm has 7 joints.** With the hand held on the bar and the
  shoulder held by the torso, the elbow can still swing around a circle
  (the swivel circle). That's the redundant 7th DOF.
* **We only change the joint goal.** The shoulder-roll goal in `q_goal`
  swings 0.20 ↔ 1.2 rad. `q̇_goal` goes into the secondary through
  `(I − J_t†J_t)`, so it moves only what the grip and the torso don't use.
* **While it flaps, nothing else moves:** the hands move 0.1 mm and the
  torso 6 mm. That's null-space motion.

**Know** (while flapping):

| | |
|---|---|
| shoulder-roll goal | 0.20 ↔ 1.2 rad |
| hands / torso | 0.1 mm / 6 mm |
| shoulder roll reached | 0.23–0.80 rad |

**Likely questions:**

* **"Why does the torso move at all (6 mm)?"**
  **The damped inverse isn't an exact projector.** With γ > 0,
  `I − J†J` lets a little of `q̇_goal` leak into the task directions; the
  torso feedback pulls it back.

* **"Why doesn't the shoulder roll reach 1.2?"**
  **It's a goal, not a task:** it only gets what the null space allows.
  The swing also shrinks as the arm straightens: the swivel circle's
  radius goes to zero at full extension, so the 7th DOF is gone there.
  That's why it flaps at the top of the pull-up, where the elbows are
  well bent.

---

## 8. Discussion

Keep a slider window open. For anything else, have these ready (the full
list is the archive in `commands.md`):

| If they ask for | Command (add `view:=muscleup.rviz` for the front view) |
|---|---|
| lower or higher | slider, or `bottom:=-1.2 top:=0.6` |
| bent arms at both ends | `bottom:=-0.73 top:=0.12` |
| uneven bars, whole muscle-up | *bar offset* slider, or `offset:=0.2` |
| wider or narrower grip | *hand spacing* slider, or `spacing:=0.7` |
| side to side, bigger swing from the start | `case:=typewriter sideways:=0.2` |
| the 7th DOF | `case:=chicken` |
| straight arms, scripted | `case:=extend_low target:=-1.5`, `case:=extend_high` |
| uneven bars, one-bar-each case | `case:=uneven dz:=0.35` |
| a different asymmetry | `case:=asym dz:=0.30 low:=-0.75` |

**Other questions to be ready for:**

* **"Why do you have your own RViz config? The homework used `utils`."**
  **The class's configs weren't set up for our bars or a hanging
  full-size robot, and the class says to save your own.** ROS Runtime
  Tips §2.3: set RViz up as you like, save the `.rviz` file into your
  package's `rviz` sub-folder, and `colcon build --symlink-install`. Ours
  adds a MarkerArray display for the bars and side/front cameras;
  `setup.py` installs the folder and the launch file loads it with the
  same `-d` argument the homework uses (study guide §16.1).

* **"How did you measure all these numbers?"**
  **Offline, with a test script that runs our own IK and scenarios without
  ROS and records every tick.** The class judged runs from joint position
  and velocity plots (Set 7: spikes, oscillation, lag); ours are the same
  checks as numbers: fastest joint, velocity reversals, torso error, plus
  the hand error and joint limits our task adds. On the VM the same thing
  can be shown with `ros2 bag record /joint_states` and
  `ros2 run utils plotdata`.

* **"What would you do next?"**
  **Dynamics:** check joint torques and keep the center of mass over the
  bar as a task instead of only in the waypoints. Add collision checks
  (body vs bar). Possibly a quintic spline for continuous acceleration.

* **"What doesn't your model capture?"**
  **Forces:** it's kinematic, so it doesn't know whether the grip or the
  motors could hold the body. The fingers are fixed. Nothing checks the
  body against the bar.

* **"What was the hardest bug?"**
  **Recovery after straight arms.** The elbow stopped exactly at the
  singularity never bent again. The forearm unwound and came back in a
  different configuration. And with no goal on the 7th DOF the elbows
  drifted into a chicken wing. The fixes were the 1.30 lock, the
  bent-elbow and wrist goals, and the shoulder-roll goal.

* **"How do you know it's not oscillating or jumping?"**
  **We measure it offline for every case:** biggest one-step joint jump,
  velocity reversals, limit overshoot, and whether the next loop repeats
  exactly.

* **"Why does the speed cap exist?"**
  **Near a singularity the secondary can ask for a big step; at 10 ms that
  leaves the linearization and the hands slip.** The cap is 2.5, just
  above the normal muscle-up's 2.30 peak, so it only acts out of reach.
  Full answer with the sweep in section 3.

* **"Is everything from class?"**
  **The IK formulas are all from the lecture notes:** `ẋ_d + λe`, the
  damped inverse, the primary + secondary formula, the joint goal,
  Newton–Raphson, extra task rows. **Our own additions** are the two caps,
  the joint-limit rows' re-solve loop, the 1.30 elbow lock, and the
  slider's 0.3 m/s rate limit, each justified by a measured failure.
