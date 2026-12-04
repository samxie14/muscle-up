# Presentation

The demo in order: what to show, what to say, and what the instructor is
likely to ask, with answers. Lead with the **bold sentence** of each
answer, then back it with the number.

Numbers were measured offline by running the same IK and scenarios
without ROS, one loop per case. More detail on any point is in
[`STUDY_GUIDE.md`](STUDY_GUIDE.md): the IK and the caps in Part I
(§10–§12, §17), the cases in Part II, the slider window in §34. Symbols
follow the lecture notes: `q_c`, `ẋ_r = ẋ_d + λe`, `J_p`/`J_t`, `q̇_s`,
`q_goal`, and `J†` for the damped inverse (`J_Dinv` in the notes).

## Before you start

* Build and source once (`commands.md` sections 1–2).
* Open two Ubuntu terminals, both sourced. Have these ready to paste:

| Part | Command |
|---|---|
| 1, 3, 4 | `ros2 launch muscleup final.launch.py` |
| 3 (scripted backup) | `ros2 launch muscleup final.launch.py case:=extend_low` |
| 4 (scripted backup) | `ros2 launch muscleup final.launch.py case:=extend_high` |
| 5 | `ros2 launch muscleup final.launch.py case:=asym view:=muscleup.rviz` |

* Put the slider window next to RViz, not on top of it. Its readout
  (commanded z, actual z, how far short) is the only place the requested
  vs achieved height is shown. Green: in reach. Red: out of reach (an
  elbow is at the lockout, or the target is past where the arms go
  straight). The blue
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
  (about 67 N·m against wrists rated for 5 N·m). The retuned x values keep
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
* **Torso: prescribed vs free.** By default all 6 pelvis components are
  prescribed (`mode=full`). For uneven bars we use `upright`: the sideways
  shift and roll are left free so the body can move toward the higher
  grip. Free components drift back toward their waypoints when nothing
  needs them.
* **The solver: the lecture's primary + secondary (GI §3), damped inverses
  only.**
  1. **Primary (`J_p`): grip + joint limits.** These never give.
  2. **Secondary (`q̇_s`):** solve *everything* at once (grip, torso, and 3
     rows holding the waist straight: task t), with the **joint goal**
     (elbows in, wrists, elbow bent, free torso components) in its null
     space.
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

**Know (DOF count):** 23 unknowns. The grip takes 10, the torso up to 6
and the waist 3, which leaves 4 for the joint goal: 2 per arm (elbow
swivel and roll about the bar).

**Likely questions:**

* **"Why the primary correction? Why not one solve?"**
  **One solve with all rows equal is least squares: it splits the error,
  so the hands come off the bar.** With `priority=false` (no correction) at
  straight arms the hands come 53 mm off the bar, and up to 91 mm for a
  target further away. With the correction, `J_p q̇_c ≈ ẋ_rp` whatever the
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
  speeds; damping caps the gain at 1/(2γ).** γ_t = 0.05 on task t, the
  value from Set 7 3(b): that's where the straight-arm singularity is.
  γ_p = 0.02 on the grip: its Jacobian is never singular (the pelvis
  columns can always move the hands), so it can be nearly exact. Without
  damping, the joints chatter at straight arms (401 velocity reversals).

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

## 3. Slider demo: too low, then recover

This is the case the instructor emphasized. Take your time here.

**Show:** the slider window from the muscle-up launch.

1. **Start bent:** drag *Bottom* up to about −0.65 and let the robot reach
   the hang. The elbows are clearly bent.
2. **Lower through straight arms:** drag *Bottom* slowly down past −0.80
   to about −1.0. The target follows the slider at 0.3 m/s, so it never
   jumps.
3. **Pause** there through a hang.
4. **Bring it back:** drag to −0.78 (or press Reset).

If the timing is awkward (the hang comes once per 13 s loop), use the
scripted version: `case:=extend_low` does bent hang → full extension →
commanded 17 cm past reach → hold → back → a normal pull-up.

**Say / point at:**

* **Requested vs achieved:** the window shows commanded z going down while
  actual z stops at about −0.78 to −0.80, and the red "OUT OF REACH: torso
  stops X cm above the target".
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
  stopped there would never bend again.** 1.30 is still 99.7 % of the full
  reach. The URDF allows 2.09, which would bend the arm backwards.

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
    length 0.10 if longer. So the feedback `λe` is at most 2 m/s, however
    far the target is. *Why:* λe grows without bound for an impossible
    target, and the joints oscillate (226 velocity reversals with the
    pelvis held 0.40 m sideways, our former `side` case, without it). *Why 0.10:* we swept it. 0.15 and up oscillate (225+
    reversals); smaller values make the torso stop further short (253 mm
    at 0.02 vs 158 mm). 0.10 is the largest that doesn't oscillate. The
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
  * **Both off:** a −1.5 target gives 66 rad/s, 304 reversals, and the
    hands 66 mm off the bar.

* **"Why not just more damping instead of a speed cap?"**
  **Damping acts on every motion, all the time; the cap only acts when
  something's out of reach.** γ_t = 0.1 would make the normal muscle-up
  lag 34 mm and still reach 7 rad/s on a big drag; 0.3 lags 145 mm. So we
  keep Set 7's 0.05 and add the cap.

* **"Would a different mode change which task gives way?"**
  **No: the grip is always above the torso.** What changes is how the
  torso fails (for example, with `height` mode the free components also
  drift).

* **"What would happen with no damping / no priority?"** Offer to show it
  (section 6): `damping:=false` chatters, and `priority:=false` pulls the
  hands 53 mm off the bar.

---

## 4. Slider demo: too high, then recover

**Show:** drag *Top* up past +0.21 to about +0.35, hold through a support
phase, drag back to +0.19 (or Reset). Scripted backup:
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

## 5. Asymmetric grips

**Show:** `ros2 launch muscleup final.launch.py case:=asym view:=muscleup.rviz`
(front view). Watch the terminal for which arm goes straight first.

The case, in order:

1. A **feasible** asymmetric grip: right hand 0.10 m higher and 0.05 m
   wider, bent-arm hang (pelvis −0.62). Everything is met.
2. **Raise the right grip** toward +0.45 m, hold, bring it back.
3. **Lower the torso** toward −0.85 instead, hold, bring it back.

**Say:**

* **Two grips, one torso:** each hand has its own target, and its 5 rows
  are separate rows of the primary. Nothing in the IK is special for this
  case.
  The bars are drawn from the targets.
* **The right arm limits first:** it goes straight once its grip is about
  0.20 m up.
* **What's preserved:** both grips (≤ 0.5 mm) and the joint limits. The
  torso orientation also mostly holds (roll 2.6°): those rows can still be
  met.
* **What adjusts:** the torso position. At worst it's 27 cm higher and
  10 cm closer to the high hand than commanded. The **left arm absorbs it**:
  its elbow bends further (−0.30 → −0.60) as the body is pulled up toward
  the right grip. The waist barely moves (≤ 0.05 rad).
* **Lowering the torso instead:** again the right arm goes straight first
  (command about −0.72), while the left elbow is still bent.
* **This is where the priority shows:** hands first, then torso, and the
  torso gives way in exactly the direction the limiting arm needs.

**Know:**

| | |
|---|---|
| right arm straight | at right grip ≈ +0.20 m (t = 2.37) |
| worst torso | 272 mm high, 105 mm toward the right hand, 60 mm in x, roll 2.6° |
| left elbow | −0.30 → −0.60 (more bent) |
| hands | ≤ 0.5 mm |
| recovery | within 0.2 s; the next loop repeats exactly |

**Likely questions:**

* **"Why the right arm?"**
  **The arm whose grip is farther from its shoulder uses up its reach
  first.** Both arms hang from the same torso, so raising the right grip
  and lowering the torso both lengthen the right arm's required reach.

* **"How much of the torso should you prescribe for asymmetric grips?"**
  **Height, lean and yaw; leave the sideways shift and roll free.** From
  `case:=reach dz:=0.10` in each mode:

  | Mode | Prescribed | Torso error | Free components did |
  |---|---|---|---|
  | `full` | all 6 | 21 mm (missed) | — |
  | `pos` | x y z | 23 mm (missed) | yawed 29°, pitched 14°: no help |
  | `upright` | x z pitch yaw | **10 mm** | slid 57 mm toward the high bar, rolled 5° |
  | `height` | z | 11 mm | slid 89 mm, plus 18 mm in x, 16° pitch and 21° yaw nobody asked for |

  Prescribing everything over-constrains. Prescribing only the height
  under-constrains: the body wanders.

* **"What about uneven bars?"**
  **Same idea:** `case:=uneven` (right bar 0.20 m higher, `upright` mode).
  Hands 0.2 mm and torso 12 mm. The pelvis slides up to 10 cm toward the
  high bar and rolls up to 16°.

* **"Can it do the whole muscle-up on uneven bars?"** **Show it live:**
  in the muscle-up launch, drag the *Bar offset* slider (+ right bar
  higher, − left bar higher, up to ±0.40). Each bar moves half the offset,
  and the hands follow the bars at 0.3 m/s. The robot keeps doing the
  muscle-up as far as its arms allow: the arm on the higher bar runs out at
  the hang, the arm on the lower bar at the top, the readout goes red, and
  the hands stay on (≤ 0.5 mm). At ±0.40 the torso falls up to 20 cm
  short and the elbows are locked for about 8 s of the 13 s loop. Back to
  0 and it recovers. Scripted: `offset:=0.2`.
  **Why `full` and not `upright` here:** freeing the roll for the whole
  muscle-up lets the body roll about 100° sideways over the bar; keeping
  the orientation prescribed keeps it level.

* **"What if the pelvis is off to one side?"** **Show it live** (front
  view, `view:=muscleup.rviz`): drag *Pelvis sideways*. y is along the
  bar: + is the robot's left, − its right (x is forward, the way the robot
  faces; z is up). Up to ±0.25 m. The arm on the far side runs out of
  reach first, and the near wrist roll hits its limit. At 0.05 m the far
  elbow already locks at the straight-arm hang; at 0.25 m the torso falls
  14 cm short sideways. The hands stay on (≤ 0.6 mm), and the readout
  shows commanded vs actual y too. **Why only ±0.25:** at 0.30 the joints
  start to oscillate (33 velocity reversals per loop, 142 at 0.40).

* **"What if the hands are wider or closer together?"** **Show it live:**
  drag *Hand spacing* (0.25 to 0.85 m, default 0.44). A wider grip tilts
  the arms out, so they reach less far up and down: at 0.70 the pelvis
  stops at −0.71 instead of −0.78, at 0.85 at −0.61, and the readout's
  limits move with it. The hands stay on (≤ 1.5 mm). **Why it stops at
  0.85:** at about 0.90 m the arms can't reach both grip spots at all.
  That breaks the grip, the one task we never let give, so nothing lower
  down can absorb it and the IK fails (hands 2–4 cm off, joints
  thrashing). Below 0.25 the joints start to wobble.

* **"Could the arms be mirrored here?"**
  **No, and they aren't:** the left elbow bends while the right arm is
  straight. Each arm has its own target and they share only the torso.

---

## 6. Discussion

Keep the slider window open. For anything else, have these ready:

| If they ask for | Command (add `view:=muscleup.rviz` for the front view) |
|---|---|
| lower or higher | slider, or `bottom:=-1.2 top:=0.6` |
| side to side | *Pelvis sideways* slider (front view), or `sideways:=0.2` |
| uneven bars, bigger gap | `case:=uneven dz:=0.35` |
| a different asymmetry | `case:=asym dz:=0.30 low:=-0.75` |
| only prescribe height | `case:=reach dz:=0.10 mode:=height` |
| no primary correction (all rows equal, like update 1) | `case:=extend_low priority:=false` |
| no damping | `case:=extend_low damping:=false` |
| the 7th DOF | `case:=chicken`, then `sync:=false`, then `pose:=straight` |
| bent arms at both ends | `bottom:=-0.73 top:=0.12` |
| uneven bars, whole muscle-up | *Bar offset* slider, or `offset:=0.2` |
| wider or narrower grip | *Hand spacing* slider, or `spacing:=0.7` |

**The chicken dance (7th DOF):** the shoulder-roll goal swings 0.20 ↔ 1.2
rad. The hands move 0.1 mm and the torso 6 mm: nothing else moves, which
is what null-space motion means. The swing shrinks as the arm
straightens. At `pose:=straight` the shoulder roll barely moves
(0.76–0.86 vs 0.23–0.80 at the top of the pull), because at full extension
the 7th DOF is gone.

**Other questions to be ready for:**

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
