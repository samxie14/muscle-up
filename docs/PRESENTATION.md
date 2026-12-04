# Presentation

The demo in order: what to show, what to say, and what the instructor is
likely to ask, with answers. Lead with the **bold sentence** of each
answer, then back it with the number.

Numbers were measured offline (the offline checker `run.py`, removed from the package for the final; it is in git history at commit 4ee509d). More detail on any point is in
[`STUDY_GUIDE.md`](STUDY_GUIDE.md) Part II.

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
  straight). Orange: back in reach, torso still catching up. The blue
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
| torso | worst 11 mm off (only in z, while lowering into the hang) |
| elbows at the hang / support holds | about 1.09 rad (straight is 1.45, the IK stops at 1.30) |
| joints | max 2.4 rad/s, max 0.024 rad in one 10 ms step, no oscillation |
| joint limits | none reached |

**Likely questions:**

* **"Why is the torso 11 mm off if everything is reachable?"**
  **We're close to straight arms on purpose, and near that singularity the
  damping trades a little tracking for smooth joint motion.** With the old
  bent-arm heights (bottom −0.73, top +0.12) the error is 4 mm.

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
  no IK task and just hold their posture.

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
  velocity (6), waist (3), both arms (14). The legs are not in the IK;
  they just follow their posture.
* **Forward kinematics:** our HW5 `KinematicChain`, one chain per hand,
  pelvis → waist → arm → palm. The hand Jacobian is 6×23 and includes the
  pelvis columns, because moving the pelvis moves the hands.
* **The grip, 5 constraints per hand:** 3 for the grip point and 2 to keep
  the palm axis along the bar. **Roll about the bar is free**, the way a
  hand can rotate around a bar. That's what lets the wrists turn over in
  the transition.
* **The 7th DOF:** each arm has 7 joints. With the hand pose fixed, one
  motion is left: the elbow swinging around the shoulder–wrist line
  (elbows in vs "chicken wing" out). **We set it with a shoulder-roll
  joint center (tucked, 0.20 rad) in the null space**, so it never
  disturbs the hands or torso. A shoulder-yaw center stops the upper arm
  from twisting.
* **Mirrored or separate?** **Both arms are solved together in one IK,
  each with its own chain and its own grip target.** They are not mirrored
  copies. The limits and posture centers are mirrored because the robot is
  symmetric, but nothing forces the arms to match. The asymmetric and
  uneven-bar cases depend on that.
* **Torso: prescribed vs free.** By default all 6 pelvis components are
  prescribed (`mode=full`). For uneven bars we use `upright`: the sideways
  shift and roll are left free so the body can move toward the higher
  grip. Free components drift back toward their waypoints when nothing
  needs them.
* **Priority:**
  1. **Grip + joint limits:** these never give.
  2. **Torso:** gives when the grip can't be met otherwise.
  3. **Posture** (elbows in, wrists, waist, the free torso components): in
     the null space of both, so it can't disturb either.

  ```
  qdot = J1# xr1 + N1 (J2 N1)# (xr2 − J2 J1# xr1) + N12 qsdot
  J#   = W (JW)ᵀ [(JW)(JW)ᵀ + γ² I]⁻¹
  ```

**Know (DOF count):** 23 unknowns. The grip takes 10 and the torso up to
6, which leaves 7 for the posture: 2 per arm (elbow swivel and roll about
the bar) plus the 3 waist joints.

**Likely questions:**

* **"Why priority instead of weights?"**
  **With weights, least squares splits the error, so the hands come off
  the bar.** With equal weights (`priority=false`) at straight arms the
  hands come 80 mm off the bar, joints hit 41 rad/s with 0.41 rad jumps,
  and there are 226 velocity reversals. With priority, the torso can only
  use motion that leaves the hands alone.

* **"Why are joint limits in the top task, with the grip?"**
  **A joint can't physically pass its stop, so the torso has to work around
  it, not the other way.** Each step we solve, predict where the joints
  land, and for any joint that would cross a limit we add a row "this joint
  lands exactly on its limit" to task 1 and solve again. It's the extra
  task row from HW7 P2b. Clamping after the solve instead would pull the
  hands off the bar. Overshoot is 0.0000 rad in every case.

* **"Why damping, and why those values?"**
  **Near a singularity the plain pseudo-inverse asks for huge joint
  speeds; damping caps that.** We use γ = 0.02 on the grip and 0.05 on
  the torso (the torso is what hits the straight-arm singularity). The
  null space of the grip is computed almost undamped, so lower tasks truly
  can't move the hands. Without damping, the joints chatter at straight
  arms (549 velocity reversals).

* **"What's W?"**
  **Joint weights in the pseudo-inverse: the waist has 0.15, so it's
  "expensive" and the arms do the work.** A real person doesn't bend at
  the waist to do a muscle-up.

* **"Why is the pelvis a floating base instead of rooting the chain at a
  hand?"**
  **With two hands on the bar, rooting at one hand makes a closed loop;
  rooting both chains at the pelvis keeps them symmetric and makes the
  torso task trivial (`[I₆ 0]`).** The pelvis columns of the hand
  Jacobian are `[I, −(p_hand − p_pelvis)×]` for translation and `[0, I]`
  for rotation.

* **"How does it get onto the bar at the start?"**
  **Newton–Raphson:** start with the arms up, then run 300 IK steps with
  λ = 1/dt and the pelvis held still, until the hands are on the bar.

* **"Gains?"**
  λ = 20 /s task feedback, λs = 5 /s posture, dt = 10 ms (100 Hz). The torso
  feedback error is capped at 0.10 m or rad, and the torso motion at
  2.5 rad/s.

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
  about 1 cm (damping near straight arms), but no elbow reaches the lockout,
  so it is still in reach. The readout goes red only when the arm is
  actually straight, not on a small tracking error.
* **The grips hold:** the hands stay on the bar the whole time.
* **What gives way:** only the torso height. It stops where the arms are
  straight.
* **The terminal** prints "left arm straight (elbow at the lockout): out
  of reach" and the same for the right. Both go together because the case
  is symmetric.
* **Recovery:** as soon as the target is back in reach, the readout turns
  orange while the torso catches up, then green, and the motion carries on
  as normal.

**Know (`extend_low`, target −0.95):**

| | |
|---|---|
| arms straight | when the command passes about −0.82; the pelvis stops at −0.78 |
| torso | 170 mm short, almost all in z (x 7 mm) |
| hands | 0.1 mm |
| joints | max 1.36 rad/s, max 0.014 rad in one step, 0 velocity reversals |
| limits | only the elbows, held at 1.30, no overshoot |
| recovery | back within 10 mm **0.14 s** after the target returns; the next loop repeats exactly |

Slider dragged well past both limits (−0.95 / +0.35): hands 0.6 mm,
nothing crossed, smooth.

**Likely questions:**

* **"What exactly happens at full extension?"**
  **The arms are singular: no joint motion can move the hands farther from
  the shoulders, so the body can't go lower.** In the math, `J2 N1` loses
  rank in z (σ → 0). The damped inverse turns 1/σ into σ/(σ² + γ²) → 0, so
  the IK stops asking for more. The speed cap keeps the request finite.

* **"Why does the elbow stop at 1.30 if straight is 1.45?"**
  **At exactly straight the elbow has no effect on the reach, so an elbow
  stopped there would never bend again.** 1.30 is still 99.7 % of the full
  reach. The URDF allows 2.09, which would bend the arm backwards.

* **"Why does it recover cleanly?"**
  **Three things:** the elbow limit short of the singularity, a bent-elbow
  joint center (weight 0.1, like HW7 P3c's elbow-up task) that makes the
  arm bend again, and wrist centers at their muscle-up values so the
  forearm doesn't unwind while the arm is straight.

* **"Why not just clamp the commanded height?"**
  **We wanted the IK itself to handle an impossible request, which is the
  point of the test.** The torso task's error is capped (0.10), so even a
  target 70 cm out of reach asks for a bounded speed. With `target=-1.5`
  the behavior is the same.

* **"Would a different mode change which task gives way?"**
  **No: the grip is always above the torso.** What changes is how the
  torso fails (for example, with `height` mode the free components also
  drift).

* **"What would happen with no damping / no priority?"** Offer to show it
  (section 6): `damping:=false` chatters, and `priority:=false` pulls the
  hands off the bar.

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
  1.30 lockout when the command passes about +0.23 (pelvis at +0.20).
* **It gets a little extra by leaning:** past lockout the waist pitch goes
  to its limit (0.52) and the pelvis creeps up to +0.26. Then it stops.
* **What gives way:** the torso height again. The hands stay on.
* **Recovery:** same as the bottom.

**Know (`extend_high`, target +0.40):**

| | |
|---|---|
| arms straight | at t = 7.37, both together |
| torso | 145 mm short at the worst (z 143 mm, x 25 mm, pitch 0.9°) |
| hands | 0.2 mm |
| limits | elbows and waist pitch, no overshoot |
| joints | max 2.8 rad/s, max 0.028 rad in one step, 2 small reversals |
| recovery | **0.11 s**; the lowering afterwards is the normal one |

**Likely questions:**

* **"Why is the top limit so close to the support height?"**
  **Support already needs fairly straight arms: lockout is only about 2 cm
  above our default (+0.19 vs +0.21).** That's why the default is the
  highest support that still tracks.

* **"Why did the waist move here but not elsewhere?"**
  **When the arms are locked out, the waist is the only joint left that
  can raise the pelvis.** Its low weight makes it a last resort, not
  forbidden.

* **"Before your fix, did this recover?"**
  **No: without the bent-elbow center the arms stayed straight after the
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
  are separate rows of task 1. Nothing in the IK is special for this case.
  The bars are drawn from the targets.
* **The right arm limits first:** it goes straight once its grip is about
  0.17 m up.
* **What's preserved:** both grips (≤ 0.4 mm) and the joint limits. The
  torso orientation also mostly holds (roll 0.3°): those rows can still be
  met.
* **What adjusts:** the torso position. At worst it's 28 cm higher and
  8 cm closer to the high hand than commanded. The **left arm absorbs it**:
  its elbow bends further (−0.25 → −0.80) as the body is pulled up toward
  the right grip. The waist barely moves (≤ 0.08 rad).
* **Lowering the torso instead:** again the right arm goes straight first
  (command about −0.69), while the left elbow is still bent.
* **This is where the priority shows:** hands first, then torso, and the
  torso gives way in exactly the direction the limiting arm needs.

**Know:**

| | |
|---|---|
| right arm straight | at right grip ≈ +0.17 m (t = 2.13) |
| worst torso | 279 mm high, 78 mm toward the right hand, roll 0.3° |
| left elbow | −0.25 → −0.80 (more bent) |
| hands | 0.2 mm left, 0.4 mm right |
| recovery | 0.08 s; the next loop repeats exactly |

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
  | `full` | all 6 | 19 mm (missed) | — |
  | `pos` | x y z | 20 mm (missed) | yawed 14°: no help |
  | `upright` | x z pitch yaw | **4 mm** | slid 69 mm toward the high bar, rolled 6° |
  | `height` | z | 5 mm | same slide, plus 21 mm in x, 7° pitch and 11° yaw nobody asked for |

  Prescribing everything over-constrains. Prescribing only the height
  under-constrains: the body wanders.

* **"What about uneven bars?"**
  **Same idea:** `case:=uneven` (right bar 0.20 m higher, `upright` mode).
  Hands 0.2 mm and torso 6 mm. The pelvis slides 53 mm toward the high bar
  and rolls 4.5°.

* **"Could the arms be mirrored here?"**
  **No, and they aren't:** the left elbow bends while the right arm is
  straight. Each arm has its own target and they share only the torso.

---

## 6. Discussion

Keep the slider window open. For anything else, have these ready:

| If they ask for | Command (add `view:=muscleup.rviz` for the front view) |
|---|---|
| lower or higher | slider, or `bottom:=-1.2 top:=0.6` |
| side to side | `case:=side` |
| front and back of the bar | `case:=swing` |
| twist | `case:=twist` |
| uneven bars, bigger gap | `case:=uneven dz:=0.35` |
| a different asymmetry | `case:=asym dz:=0.30 low:=-0.75` |
| only prescribe height | `case:=reach dz:=0.10 mode:=height` |
| update 1's equal weights | `case:=extend_low priority:=false` |
| no damping | `case:=extend_low damping:=false` |
| the 7th DOF | `case:=chicken`, then `sync:=false`, then `pose:=straight` |
| bent arms at both ends | `bottom:=-0.73 top:=0.12` |

**The chicken dance (7th DOF):** the shoulder-roll center swings 0.20 ↔ 1.2
rad. The hands move 0.0 mm and the torso 1 mm: nothing else moves, which
is what null-space motion means. The swing shrinks as the arm
straightens. At `pose:=straight` the shoulder roll barely moves
(0.78–0.85 vs 0.23–0.80 at the top of the pull), because at full extension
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
  different configuration. And with no center on the 7th DOF the elbows
  drifted into a chicken wing. The fixes were the 1.30 lock, the
  bent-elbow and wrist centers, and the shoulder-roll center.

* **"How do you know it's not oscillating or jumping?"**
  **We measure it offline for every case:** biggest one-step joint jump,
  velocity reversals, limit overshoot, and whether the next loop repeats
  exactly.

* **"Why does the speed cap exist?"**
  **Near a singularity the torso task can ask for a big step; at 10 ms that
  leaves the linearization and the hands slip.** The cap is 2.5 rad/s.
  Normal motion stays well under it.
