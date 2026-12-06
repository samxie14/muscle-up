# Reference check: our code vs the lecture notes and solutions

Every piece of `muscleup/` compared against the course material in
`archive/refs/`: the notes (Inverse Kinematics = **IK**, Generalized Inverse =
**GI**, Multiple Kinematic Chains = **MKC**, Trajectories = **Traj**, ROS
Runtime Tips), the hw3–hw6 solutions, and Set 7.

It has four parts:

1. **Same as class**: nothing to review.
2. **Same math, written differently**: equivalent, but you should be able to say why.
3. **Ours, not from class**: review these. Each one is something the
   instructor could ask "where did that come from?" about.
4. **Things noticed, not changed**: small issues to decide on.

---

## 1. Same as class

| What | Our code | Reference |
|---|---|---|
| Velocity IK loop: Jacobian and error from the last cycle, `ẋ_r = ẋ_d + λe(t_{k−1})`, integrate `q_c += dt·q̇_c`, then forward kinematics and the new error, stored | `G1.step()` in `ik.py` | IK §3.2 and §5 (the 8-step task-trajectory recipe); hw6p3/hw6p4 `update()` |
| Error functions `ep(p_d, p)`, `eR(R_d, R)` | `G1.error()` | IK §4, §7; `TransformHelpers` |
| Damped inverse `J†= Jᵀ(JJᵀ + γ²I)⁻¹` | `dinv()` in `ik.py` | GI §1.5, §2.5; Set 7 3(b) code is the same line |
| γ_t = 0.05 on the task with the singularity | `self.gammat` | Set 7 3(b) |
| Joint goal as the secondary task, `q̇_s = λ_s(q_goal − q)`, λ_s = 5 | `qgdot` in `step()` | GI §3.3; Set 7 2(c) (joint centering, λ_s = 5) |
| "Keep the elbow bent" secondary task | elbow goal 0 rad (`ELBOW_BENT`) | Set 7 3(c) (elbow secondary task) |
| An extra task row on a joint combination, reference `λ(0 − J_row q)` | waist rows `xrwst = λ(0 − q_waist)` | Set 7 2(b) (`J7` row, `λ(0 − J7 q)`) |
| One kinematic chain per branch from a common root, expanded to full-size Jacobians with zero columns | `CHAIN`, `hand()` placing columns with `U[...]` | MKC §3 Step 1 and §4 code |
| `KinematicChain` (parse the URDF tip→base, `fkin` walking the steps, `Jv = n × (p_tip − p_i)`, `Jw = n`) | `KinematicChain.py` | hw5 `KinematicChainSol.py` (see 2.1 for the only differences) |
| Cubic spline segments `spline(t, T, p0, pf, v0, vf)` | `Scenario.curve()` | Traj §2.3; `TrajectoryUtils` |
| Orientation path from single-axis rotations, `ω_d` from the rotation's axis | `Rd = Roty(pitch)`, `wd = ŷ·pitch_dot` | IK §6.2 |
| Node skeleton: 100 Hz timer, `t` starts at −dt, wait for a `/joint_states` subscriber, publish `/joint_states`, `/pose`, `/twist` with a `world` header, a TF broadcaster | `FinalNode` in `node.py` | hw5/hw6 solution nodes |
| Launch file: read the URDF, `robot_state_publisher`, `rviz2 -d <config>` with `on_exit=Shutdown()`, the node | `final.launch.py` | hw6 launch files |
| Saving our own `.rviz` into the package's `rviz/` folder and installing it with `setup.py` | `rviz/`, `setup.py` | ROS Runtime Tips §2.3 |

---

## 2. Same math, written differently

1. **`KinematicChain.py` vs `KinematicChainSol.py`.** Two cosmetic edits:
   `T = T @ Tshift @ T_from_Rp(...)` on one line instead of two, and
   `vzero()` instead of `np.zeros(3)`. Identical results.
2. **The primary + secondary formula.** GI §3 gives two equal forms:
   `q̇ = J_p†v_p + (I − J_p†J_p)q̇_s` and `q̇ = J_p†(v_p − J_p q̇_s) + q̇_s`.
   Set 7 used the first. Our **primary correction** uses the second, and our
   **secondary** uses the first. Expanding either gives the other.
3. **Joint goal gain per joint.** GI §3.3 has one λ_s. We multiply it per
   joint (`kgoal`: shoulder roll ×3, shoulder yaw ×1, elbow ×0.1, shoulder
   pitch ×0, wrists and waist ×1). That is the same as a different λ_s per
   joint. Set 7 3(c) did the same thing in its simplest form: a gain on one
   joint and 0 on the rest.
4. **The pelvis columns of the hand Jacobian**, `[I, −[p_hand − p_pelvis]×]`
   for v and `[0, I]` for ω. This is the rigid-body velocity formula
   MKC §3 Step 2 uses to combine chains (`v = v_o + ω × r`), applied with the
   pelvis as the moving frame.
5. **The grip-point offset**, `Jv_grip = Jv − [r]× Jw`. This is the same
   formula again, for a point fixed in the palm frame: `v_point = v_palm + ω × r`.
6. **Velocity published.** hw solutions publish `qcdot`. We publish the
   joint part of `qdot`, the same thing with the legs (always 0) included.

---

## 3. Ours, not from class (review these)

Ordered from most to least likely to be asked about.

| # | What | Where | Why we did it / how to defend it |
|---|---|---|---|
| 1 | **Floating base: the pelvis is 6 unknowns of the IK.** MKC only combines chains *relative to each other* (e.g. foot → hand). It never makes the root itself move. | `hand()`, `N = 23`, the pelvis TF | Nothing is bolted down: the hands are on the bar, so the body moves by moving the pelvis. Making the pelvis velocity part of `q̇_c` is the smallest change that lets both hands be tasks with the torso free to move. |
| 2 | **Two nested uses of GI §3.** The *secondary* is itself a full damped solve of task t (grip + torso + waist) with the joint goal in its null space. Then the *primary* correction puts the grip back. GI §3 shows one primary plus one secondary velocity. | `solve()` | Each line is GI §3 on its own. With only the torso in the secondary (GI §3.1's "explicit motion"), the correction undid most of the pelvis motion and the torso missed by up to 76 cm even in the normal muscle-up. Stacking the grip into task t makes the secondary find a pelvis motion the hands can follow. |
| 3 | **Two damping values**: γ_p = 0.02 on the primary, γ_t = 0.05 on task t. Class used a single γ. | `self.gamma`, `self.gammat` | `J_grip` is never singular: its smallest σ is about 0.20, because the pelvis columns can always move the hands. So the grip can be nearly exact. The straight-arm singularity lives in `J_t`, which gets Set 7's 0.05. |
| 4 | **Joint limits as primary rows, with a re-solve loop.** Solve, predict `q + dt·q̇`, add a row "land exactly on the limit" for each joint that would cross, solve again (≤ 8 times). Then the locked joints' rates are written in directly, because a damped solve meets the row only approximately. | `step()` | The row itself is Set 7 2(b)'s extra task row. Putting it in the primary, the loop, and the overwrite are ours. Measured overshoot 0.0000 rad in every run. |
| 5 | **Elbow lock at 1.30 rad** instead of the URDF's 2.09. | `ELBOW_LOCK` in `robot.py` | The arm is straight at 1.45, and past that the elbow bends backwards. Exactly at 1.45 the elbow no longer changes the reach, so it can get stuck. 1.30 is 99.7 % of the reach *(hand calc)*. |
| 6 | **Torso error cap** `emax = 0.10` m / rad. | `step()` | For an unreachable target, `λe` grows without bound. With every slider at its extreme, 0.15 and 0.20 oscillate (about 2000–2900 velocity reversals). 0.10 doesn't (17). With no cap at all the waist folds to its 0.52 limit. |
| 7 | **Speed cap** `vmax = 2.5`: the whole secondary velocity is scaled down if anything in it is faster. | `solve()` | `q + dt·q̇` is a linearization. Near straight arms big steps make the hands slip. Bottom at −3.0 without it: 12 rad/s, hands 4.1 mm. With it: 2.5 rad/s, 0.4 mm. The normal muscle-up's own peak is 2.30, so it never acts there. |
| 8 | **Grip orientation error `PERP @ (a × ŷ)`**: 2 rows instead of IK §4's 3-row `eR`. | `error()` | We only want the palm axis `a` along the bar, not a full orientation, because the hand must roll about the bar. `a × ŷ` is the same quantity as `eR` for small angles (axis × sin angle), with the always-zero y component dropped. |
| 9 | **Knot velocities**: average of the two neighbors (Catmull–Rom). 0 at the ends and at any knot that starts or ends a hold. | `Scenario.vel()` | Traj gives the spline but not a rule for the waypoint velocities. HW5 P1(b) set one by hand. Averaging is the standard way to pass through a waypoint without stopping. |
| 10 | **Newton–Raphson by reusing the IK step** with λ = 1/dt and zero desired velocity, a fixed 300 iterations. IK §1 uses `J⁻¹` and iterates until ‖e‖ < 1e-6. | `G1.__init__` | Ours is damped and also runs the caps, the joint goal and the limit rows, so each iteration is not a pure `J⁻¹e` step. Measured: the grips end within 7.5 µm (never below 1e-6 because of the damping), and the torso 3.4 mm from its target. The pelvis is an unknown too, so it moves a little. Good enough as a start. |
| 11 | **Pelvis orientation integration** `R_c ← Rotn(ω/‖ω‖, ‖ω‖dt) R_c`. The notes only integrate joint angles. | `step()` | Exact for a constant ω over the step, and keeps `R_c` orthonormal. `R + dt[ω]×R` would drift. |
| 12 | **λ = 20.** IK §3.2 says λ ≈ 0.1/dt = 10 at 100 Hz, and your Set 7 used 10. | `self.lam` | The hw5/hw6 *solutions* use 20 (`self.lam = 20`). Either is defensible: 20 gives a 50 ms time constant. |
| 13 | **Waist held with task rows**, not with a weighted inverse. | `step()` | Weighted inverses weren't taught. Update 2 used one; the final replaced it with Set 7 2(b)-style rows. |
| 14 | **Slider feedforward**: the slider's own rate is added to `ẋ_d` (hand velocities for bar offset and spacing, pelvis y for the typewriter). | `Scenario.target()` | It's just `ẋ_d` for a target that moves. Without it, a bar moving at 0.3 m/s would be trailed by `0.3/λ` = 15 mm *(hand calc)*. |
| 15 | **Slider window and its 0.3 m/s rate limit** (Tk in its own thread). | `Sliders`, `FinalNode.update()` | Not class material at all. A slider can jump 0.5 m in one mouse move. Without the limit, every slider jumped to its extreme throws the hands 58 cm off at 223 rad/s. |
| 16 | **The fingers are published at fixed angles** and never solved for. | `FINGERS` in `robot.py` | `robot_state_publisher` only draws links whose joints it gets. The grip point sits on the bar's axis, so fixed fingers stay wrapped at any roll. |
| 17 | **TF**: we broadcast `world → pelvis` (the actual floating base). hw solutions broadcast `world → desired`. `/pose` and `/twist` carry the **desired pelvis**. | `update()` | Without the pelvis TF nothing below it has a place in `world`. |
| 18 | **The node never ends by itself** (the `future` is never set; Ctrl+C or closing RViz stops it). | `main()` | The demo loops forever on purpose. hw solutions sometimes stopped after a set time to make plots nicer. |

---

## 4. Things noticed, not changed

Decide whether any of these is worth touching before the demo. None is a
bug that shows in RViz.

1. **The typewriter's first and last side keyframes aren't stops.** The
   average-velocity rule gives the first +A knot (t = 5.0) and the last −A
   knot (t = 9.5) a nonzero velocity, because their neighbors are 0 and ∓A.
   So the spline passes the side slightly before turning: peak 0.2022 m for
   A = 0.20, a 1.1 % overshoot. The middle two sides are true stops. Making
   them all stops would need a "turnaround" rule in `vel()`. Not worth it
   unless asked.
2. **Rate overwrite for locked joints happens after the primary
   correction** (§3 item 4). For that tick the grip rows are met with the
   solved rate, not the overwritten one. The difference is tiny (the lock
   row is in the damped primary with γ_p = 0.02): measured grip error stays
   ≤ 1.4 mm in the worst slider test.
3. **λ = 20 vs the notes' 10** (§3 item 12). Changing it would change every
   measured number, so it was left alone.

---

## 5. What this cleanup pass removed

The code changes were checked offline: six runs (default muscle-up, start
options, slider drags, typewriter with and without a drag, chicken) give
**bitwise identical** joint, pelvis and velocity histories before and after.

| Removed | Why it was dead |
|---|---|
| Cases `extend_low`, `extend_high`, `uneven`, `asym`, and their launch options `target`, `dz`, `low` | `commands.md` already filed them under "Archive: we don't expect to need them". The demo-1 sliders now cover each one: *bottom* past −0.80, *top* past +0.21, *bar offset*, and offset + spacing for asymmetric grips. |
| Keyframe fields `roll`, `yaw`, `hip`, `knee` | Every remaining keyframe had them at 0. The torso orientation is now just `Roty(pitch)`, and the torso task still holds all 6 pelvis components (roll and yaw at 0). |
| The legs' joint-goal tracking and their limits | The legs start at 0 with goal 0, so they never moved. They are now simply published at 0. |
| `**kw` on every case function | `make()` filtered it out anyway, so it never carried anything. |
| A duplicate knot at t = 10.0 in `chicken` | The zero-length segment was never evaluated. |
| `vel()` returning `len(FIELDS)` zeros for the 1-column typewriter pattern | It worked only through numpy broadcasting. It now returns as many zeros as the matrix has columns. |
| Plots `plot_extend_low.png`, `plot_extend_high.png` | Deleted: recorded on the removed cases. `plot_all_sliders.png` shows the same behavior with the sliders. |
