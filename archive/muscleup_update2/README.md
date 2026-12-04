# ME 133a Project, Update 2: G1 Muscle-up

The Unitree G1 hangs from a bar and does a full **muscle-up**: hang, pull,
transition (chest over the bar), press to straight-arm support, hold, and
lower back down. It repeats every 12 s.

New in update 2:

1. **The full muscle-up motion** (update 1 was a pull-up plus typewriter).
2. **Task priority.** The grip is priority 1, the pelvis is priority 2, and
   posture is priority 3. Update 1 put all 16 task rows into one
   equal-weight least-squares solve.
3. **Out-of-reach tests.** The pelvis is asked to go far too low, far too
   high, or far too far left or right. With the new priority the hands stay on the bar and the
   body stops at the edge of reach. Joint speeds stay at 7 rad/s or less.

| Time (s) | Phase      | Pelvis motion                      |
|----------|------------|------------------------------------|
| 0 – 1    | Hold       | `HANG`                             |
| 1 – 3    | Pull       | `HANG` → `PULL`                    |
| 3 – 4.5  | Transition | `PULL` → `DIP` (chest over the bar) |
| 4.5 – 6  | Press      | `DIP` → `SUPPORT`                  |
| 6 – 7.5  | Hold       | `SUPPORT`                          |
| 7.5 – 12 | Lower      | `SUPPORT` → `DIP` → `PULL` → `HANG` |

---

## 1. Running it

The ROS package is still named **`muscleup_update1`**. It now holds both
Python modules (`muscleup_update1` for the typewriter and `muscleup_update2`
for the muscle-up), so update 1 still runs unchanged. Build it the same way
as update 1, then:

```bash
ros2 launch muscleup_update1 muscleup.launch.py                          # the muscle-up
ros2 launch muscleup_update1 muscleup.launch.py motion:=low  target:=-1.0  # pelvis far too low
ros2 launch muscleup_update1 muscleup.launch.py motion:=high target:=0.40  # far too high
ros2 launch muscleup_update1 muscleup.launch.py motion:=side target:=0.40  # far too far left
ros2 launch muscleup_update1 muscleup.launch.py motion:=side target:=-0.40 # far too far right
ros2 launch muscleup_update1 muscleup.launch.py motion:=low target:=-1.0 priority:=false  # update 1's equal weights
ros2 launch muscleup_update1 muscleup.launch.py limits:=false            # no joint-limit push (see 5.6)
ros2 launch muscleup_update1 muscleup.launch.py motion:=low target:=-1.0 damping:=false  # no damping (see 5.6)
ros2 launch muscleup_update1 muscleup.launch.py view:=muscleup.rviz      # front view instead of side
ros2 launch muscleup_update1 typewriter.launch.py                        # update 1, unchanged
```

See `STUDY_GUIDE.md` for the full explanation of every piece.

**Offline check** (no RViz needed):
```bash
python3 report/check2.py                      # muscle-up
python3 report/check2.py low  -1.0            # pelvis target z = -1.0 m below the bar
python3 report/check2.py high  0.40           # pelvis target z = +0.40 m above the bar
python3 report/check2.py side  0.40           # pelvis target 0.40 m toward the left hand
python3 report/check2.py side -0.40           # ... toward the right hand
python3 report/check2.py low  -1.0 --equal    # update 1's equal weights, for comparison
python3 report/check2.py low  -1.0 --gamma 0  # no damping
python3 report/check2.py --nolimits           # no joint-limit push
```

## 2. Files

| File | What it does |
|------|--------------|
| `muscleup_update2/g1.py` | Robot model (joints, limits, bar, grip, fingers) and the **prioritized whole-body IK** (`class G1`). No ROS. |
| `muscleup_update2/muscleup.py` | Trajectory (`HANG`, `PULL`, `DIP`, `SUPPORT`, `knots`, `trajectory`) and the ROS node. Parameters: `motion`, `target`. |
| `launch/muscleup.launch.py` | Starts `robot_state_publisher`, RViz (side view, `rviz/muscleup_side.rviz`), and the node. Args: `motion`, `target`, `priority`, `view`. |
| `report/check2.py` | Runs a motion offline for two cycles and reports errors, speeds, elbows, singular values, and limits. |
| `muscleup_update1/KinematicChain.py` | HW5 chain, reused unchanged. |

## 3. Method

**The IK solves for 23 DOFs** = 6 floating pelvis (v, ω) + 17 upper-body
joints (3 waist, 14 arms). Each hand's chain is pelvis → 3 waist → 7 arm
joints → palm.

- **The 12 leg joints are not in the solve.** No task uses them (their
  Jacobian columns would be all zero), so they just follow the posture
  directly: `qdot_legs = lams (qnom − q) + joint-limit push`. An earlier
  version solved for all 35 (legs included). It gave the same motion: the
  two versions agree to within 1e-12 rad over 300 steps, in both priority
  and equal-weight modes.
- **The 14 Dex3 finger joints are fixed** and not part of the IK.

**Tasks, in priority order:**

| Priority | Task | Rows |
|---|---|---|
| 1 | Each hand: grip point on the bar (3) + grip axis along the bar (2) | 10 |
| 2 | Pelvis position (3) + orientation (3) | 6 |
| 3 | Posture (waist, wrists) + joint-limit push | null space, 23 − 16 = 7 |

Each hand gets 5 constraints. The 6th, rotation about the bar, is left
free: `PERP = [x̂; ẑ]` keeps only the ω_x, ω_z rows of the hand's angular
Jacobian, and the matching two components of the alignment error
`a × ŷ`. During the muscle-up each hand rolls about 187° about the bar.

**One IK step (`G1.step`):**
```
xr1  = lam e1                                   grip: the bar is still
xr2  = [vd; wd] + lam cap(e2)                   pelvis: feedforward + feedback
x    = J1# xr1 + N1 (J2 N1)# (xr2 - J2 J1# xr1) + (I - J12# J12) xsec
N1   = I - J1# J1                               x = [v; w; qdot_upper]  (23)
qdot_legs = lams (qnom - q) + push              outside the solve
J#   = W (JW)^T [(JW)(JW)^T + gamma^2 I]^-1     weighted, damped
```
- `lam = 20`. The waist has weight `W = 0.15`, so the arms do the work.
- Grip damping is `gamma = 0.02`. Pelvis damping is `gamma2 = 0.05`, so an
  unreachable pelvis can't whip the arms.
- `cap` limits the pelvis feedback error to 0.10 m.
- Posture uses `lams = 5`. The joint-limit push uses `lamlim = 50` within
  0.15 rad of a limit.
- The start pose comes from Newton–Raphson (200 steps with `lam = 1/dt`).

**Trajectory:** cubic splines through the waypoints. Interior knots get the
Catmull–Rom velocity, and holds get zero velocity. Waypoints are given as
(x, y, z) relative to the bar, plus pelvis pitch and the leg hip/knee
posture:

```
HANG    = (-0.03, 0, -0.73)  pitch  0.00   hip -0.10  knee 0.10
PULL    = (-0.13, 0, -0.44)  pitch -0.10   hip -0.35  knee 0.20
DIP     = (-0.25, 0, -0.15)  pitch  0.40   hip -0.70  knee 0.40
SUPPORT = (-0.12, 0, +0.12)  pitch  0.12   hip -0.15  knee 0.05
```

## 4. Results (muscle-up, `report/check2.py`)

| Metric | Value |
|---|---|
| Worst hand (grip point) error | 1.7 mm |
| Worst pelvis error | 5.8 mm |
| Fastest joint | 1.49 rad/s |
| Joint-limit violations | none (the elbows reach −1.04 in the dip, limit −1.047) |
| Cycle 2 vs cycle 1 | 0.0000 rad, so the loop repeats exactly |

## 5. Out-of-reach tests

All three columns use the same pelvis error cap. **Grip-first** is the
update 2 IK. **Equal weights** is update 1's single stacked solve. **No
damping** is the update 2 IK with `gamma = gamma2 = 0`.

### 5.1 Pelvis too low (`low`): the arms are fully straight at z ≈ −0.78

| Target z | Grip-first: hand err / max speed | Equal weights | No damping |
|---|---|---|---|
| −0.78 | 0.3 mm / 0.7 rad/s | 1.0 mm / 0.8 rad/s | 0.1 mm / 0.9 rad/s |
| −0.85 | 0.3 mm / 1.6 rad/s | 23 mm / 1.8 rad/s | 771 mm / 572 rad/s |
| −1.00 | 0.3 mm / 2.1 rad/s | 126 mm / 59 rad/s | 853 mm / 905 rad/s |
| −1.50 | 0.4 mm / 3.4 rad/s | 238 mm / 91 rad/s | 1610 mm / 1670 rad/s |
| −3.00 | 0.7 mm / 5.5 rad/s | | |

**Grip-first:** the robot hangs at full stretch with its hands on the bar.
The pelvis stops at z ≈ −0.78, and the elbows stop at 1.41–1.42 rad, just
short of straight (~1.5). No limit is crossed. This is the straight-arm
singularity: `J2 N1` loses rank in the vertical direction, and damping sends
that gain to 0.

**Equal weights:** the hands slide off the bar, because least squares splits
the error between the pelvis and the grip.

**No damping:** 1/σ → ∞. The arms whip through every limit, and the elbows
wind to 4–11 rad.

### 5.2 Too high (`high`): the arms are fully straight at z ≈ +0.22

The robot does the muscle-up to support (z = +0.12), and then the pelvis is
asked to rise to the target and hold for 3 s. It pauses 0.5 s at support on
the way back down, like the normal muscle-up does. Cycle: 18 s.

| Target z | Grip-first: hand err / pelvis short / max speed | Equal weights: hand / pelvis / speed | No damping: hand / speed |
|---|---|---|---|
| +0.20 | 1.7 mm / 20 mm / 1.5 rad/s | 4.2 mm / 8 mm / 1.5 rad/s | 0.1 mm / 1.5 rad/s |
| +0.30 | 3.5 mm / 84 mm / 1.7 rad/s | 26 mm / 50 mm / 2.2 rad/s | 65 mm / 68 rad/s |
| +0.50 | 4.5 mm / 281 mm / 2.7 rad/s | 137 mm / 165 mm / 63 rad/s | 684 mm / 321 rad/s |
| +1.00 | 5.4 mm / 781 mm / 4.4 rad/s | | |

- **This is the same straight-arm singularity as "too low", flipped.** In
  support the arms point down from the bar to the pelvis. At z ≈ +0.22 they
  are straight (elbows 1.43–1.44 rad), so nothing can push the pelvis any
  higher. Grip-first stops the pelvis there with the hands on the bar.
- **Equal weights** pulls the hands 26–137 mm off the bar to get the pelvis
  closer. **No damping** whips the arms (68–321 rad/s) and, at +0.50, the
  loop no longer repeats (cycle 2 differs from cycle 1 by 3.5 rad).
- **Limits:** none crossed up to +0.30. At +0.50 and +1.00 the elbows go
  0.002–0.004 rad past their bent limit at the bottom of the dip on the way
  down. Without the 0.5 s pause at support it was 0.008–0.013 rad.

### 5.3 Too far left / right (`side`): the far arm is straight at |y| ≈ 0.30–0.35

| Target \|y\| | Grip-first: hand / pelvis short / speed | Equal weights: hand / pelvis / speed | No damping: hand / speed |
|---|---|---|---|
| 0.30 | 2.3 mm / 15 mm / 2.1 rad/s | 5.2 mm / 5 mm / 2.1 rad/s | 0.2 mm / 2.2 rad/s |
| 0.40 | 6.2 mm / 69 mm / 3.0 rad/s | 34 mm / 34 mm / 3.3 rad/s | 86 mm / 55 rad/s |
| 0.60 | 10 mm / 256 mm / 4.6 rad/s | 180 mm / 115 mm / 68 rad/s | 1077 mm / 734 rad/s |
| 1.00 | 12 mm / 650 mm / 6.9 rad/s | | |

- **Left and right are mirror images.** Every number matches to 0.1 mm.
- **The far shoulder roll goes slightly past its limit** (0.007–0.025 rad)
  from |y| ≈ 0.25 up, with every method. The limit push is priority 3, so it
  can't overrule the grip or the pelvis. Turning the push off lets the joints
  run 4.5 rad past their limits.
- **The price of γ2 = 0.05** is pelvis lag near the reach edge: 15 mm at
  0.30, against 5 mm with equal weights at γ = 0.02.

### 5.4 What each update 2 change buys (measured with it removed)

| Change | Without it |
|---|---|
| Grip before pelvis | hands 23–238 mm off the bar (z = −0.85 to −1.5) |
| `N1 @` in front of `(J2 N1)#` | 6–10 mm grip leak (0.3 mm with it) |
| γ2 = 0.05 for the pelvis | 88 rad/s, elbows bent backwards (z = −1.0) |
| Pelvis error cap 0.10 m | 75 rad/s, 126 mm hand error (z = −1.5) |

### 5.5 What keeps the hands on the bar

The **grip task (priority 1)** does. Each hand has 5 constraints:

- **Grip point on the bar axis (3 rows).** Its target `PHAND` is fixed in
  the world, so the hand can't slide along the bar, lift off it, or move
  around it.
- **Grip axis along the bar (2 rows).** The hand can't twist off the bar.
- **Free: rotation about the bar.** That's the roll a real hand makes over
  the bar in a muscle-up.

Because it is priority 1, nothing else can trade it away:

1. **Fixed target plus feedback:** `xr1 = lam e1` pulls each grip point
   back to the bar every 10 ms tick.
2. **Grip solved first:** `J1# xr1` uses all 23 DOFs with nothing
   competing.
3. **Pelvis only in the grip's null space:** `N1 (J2 N1)# (…)`, with
   `N1 = I − J1# J1`. The extra leading `N1` removes the leak that the
   weighted, damped pseudo-inverse would otherwise let through (0.1–0.6 mm/s
   with it, up to 235 mm/s without it).
4. **Posture only in the null space of all 16 rows:** `N12 xsec`.
5. **Bounded pelvis requests:** the 0.10 m error cap and `gamma2 = 0.05`.

In "equal weights" mode (update 1) the grip has no priority, so the hands
slide off.

**Where the remaining few mm of hand error comes from:** mostly the
posture term. `N12` is damped and has no extra `N1` in front, so it leaks
7–121 mm/s into the grip, and the feedback settles at `e1 ≈ leak / lam`.
Adding the leading `N1` there too (`N1 N12 xsec`) was tested and drops the
worst hand error to 0.1–0.2 mm in every test, with the same joint speeds.
It is not applied in the code. The full step-by-step breakdown is in
`STUDY_GUIDE.md` Section 11.4.

"Slipping" here means hand error in the IK, not a physical slip. This is
kinematics only: no forces, friction, torques, dynamics, or collision
checks. So it can't tell whether the real robot's grip would hold.

### 5.6 Switching off the safety pieces: what goes wrong

Two launch switches turn off the pieces that hide bad behavior, so you
can see it in RViz. `check2.py` has the same switches (`--nolimits`,
`--gamma 0`).

**Seeing a limit violation in RViz.** RViz and `robot_state_publisher`
never check joint limits; they draw whatever angle is published. So the node
checks every tick (`q` against the URDF limits in `LIMITS`). Any joint past
its limit gets a **red sphere and a label** (e.g. `left_shoulder_roll +0.009`)
on the link it moves, published on `/visualization_marker_array`. The node
also prints a warning (at most once a second) listing each joint and how far
past it is. The markers disappear as soon as the joint is back inside.
Other ways to check, from class: `ros2 run rqt_plot rqt_plot` on
`/joint_states/position[i]` live, or record a bag and plot with
`ros2 run utils plotjoints` (Runtime Tips §4).

**`limits:=false`: no joint-limit push.** The push isn't from class (6.3).
The class version is HW7 P2(c)'s "drive each joint toward the center of its
range". Without the push:

| Motion | Push on: worst past a limit / speed | Push off: worst past a limit / speed |
|---|---|---|
| Muscle-up | none / 1.5 rad/s | **3.21 rad** (shoulder yaw and pitch, both arms) / 4.0 rad/s |
| Too low (−1.0) | none / 2.1 rad/s | 0.23 rad (shoulder pitch) / 2.1 rad/s |
| Too high (+0.40) | 0.000 rad / 2.2 rad/s | **3.22 rad** (shoulder yaw and pitch) / 3.5 rad/s |
| Side (+0.40) | 0.009 rad / 3.0 rad/s | **4.51 rad** (left shoulder roll), 2.9 rad (left elbow) / 7.1 rad/s; the loop stops repeating (0.57 rad) |

**What this shows:** even the normal muscle-up only stays inside the joint
limits because of the push. The shoulders and elbows aren't in the posture
task (`wpost = 0`), so nothing else controls the arm's spare motions (the
elbow swivel, and the roll about the bar). The IK lets them drift up to
180° past a limit. The hands stay on the bar the whole time (≤ 7.7 mm),
so the grip task is not what goes wrong.

Tested, not applied: replacing the push with HW7 P2(c)'s centering on
the shoulders and elbows (gain 1) cuts the overshoot to about 0.22 rad,
but doesn't remove it.

**`damping:=false`: γ = γ2 = 0.** This is the singularity behavior from
HW7 P3(a):

| Motion | Hand off the bar | Fastest joint | Past a limit |
|---|---|---|---|
| Muscle-up | 0.1 mm | 1.5 rad/s | none (no singularity, so no effect) |
| Too low (−1.0) | **758 mm** | **610 rad/s** | 7.6 rad; the loop doesn't repeat |
| Too high (+0.40) | 276 mm | 128 rad/s | 0.53 rad |
| Side (+0.40) | 86 mm | 55 rad/s | 0.17 rad |

## 6. Where each method comes from (checked against the class refs)

Every piece of update 2 was checked against the class material:

- **`refs/`**: the HW4–HW6 solution code (`hw4sols`, `hw5sols`, `hw6sols`,
  including `KinematicChainSol.py` and the launch files), `ROS Runtime
  Tips.pdf`, and `ROS Cheat Sheet.pdf`.
- **The HW5, HW6, and HW7 handouts.** There's no HW7 solution code in `refs/`.

Lecture notes weren't available, so "not in the class material" means not
in any of the above. It may still have come up in lecture.

**Status:** ✅ taken directly from class. 🔶 built by combining or
extending class pieces (the step beyond class is named). ❌ not in the
class material.

### 6.1 Kinematics and the robot model

| What we do | Status | Where it's from |
|---|---|---|
| `KinematicChain.fkin()`: walk the URDF, `Jv_i = n_i × (p_tip − p_i)`, `Jw_i = n_i` | ✅ | `refs/hw5sols/KinematicChainSol.py`. Our `KinematicChain.py` is the same code (only line breaks differ). |
| Two chains on one robot (pelvis → each palm) | ✅ | HW7 P2(d) builds extra chains (`elbowchain`, `wristchain`) on one URDF. |
| `ep`, `eR`, `Rotn`, `Roty`, `Reye`, `cross`, `Pose_from_Rp`, `Twist_from_vw`, `Transform_from_Rp` | ✅ | Course `utils/TransformHelpers.py`, used throughout `hw5sols` and `hw6sols`. |
| Grip-point shift `Jv − [r]× Jw` (task point 6 cm off the palm frame) | 🔶 | Same rule as `KinematicChainSol.py` (`Jv = n × (p_tip − p_i)`), applied to a tip moved by `r`. Equivalent to adding one fixed URDF step. **Beyond class:** writing it as a matrix shift. |
| Broadcasting `world → pelvis` with a TF broadcaster | ✅ | `ROS Runtime Tips.pdf` §3: "placing the pelvis or body w.r.t. world" at run time, with the Atlas pirouette `view_frames` graph (world → pelvis). The `TransformBroadcaster` calls are as in `hw5p3sol.py`. |
| **Floating base in the IK:** pelvis v, ω as 6 unactuated DOFs, columns `[I, −[p − p_pelvis]×; 0, I]` | ❌ | Every class robot is fixed-base. Derived from the rigid-body velocity `v + ω × r` (the same rule as above), but **solving for the base inside the IK is not in the class material.** |
| Integrating the pelvis orientation `R ← Rotn(ω̂, |ω|dt) R` | 🔶 | Axis-angle `Rotn(n, β)` with `ω = n β̇` is `hw5p4sol.py`. **Beyond class:** class only integrates joint angles (`qc += dt qcdot`), never a rotation matrix. |

### 6.2 Trajectory

| What we do | Status | Where it's from |
|---|---|---|
| Cubic segments with chosen end velocities, `spline(t, T, p0, pf, v0, vf)` | ✅ | `hw5p1sol.py` case (b). |
| Holds (zero velocity at both ends) | ✅ | `goto()`, as in `hw5p1sol.py`, `hw6p3sol.py`. |
| Piecewise-by-time segments, looping with modulo | ✅ | `hw5p1sol.py` (`fmod(self.t, 6.0)` with `if/elif` per segment). We put the segments in a list (`knots`) instead of `if/elif`. |
| Pelvis pitch as a path variable: `Rd = Roty(pitch)`, `wd = ŷ · pitch_dot` | ✅ | `hw6p3sol.py`: `Rd = Rotz(π/2 sR)`, `wd = nz() · (π/2 sR_dot)`. |
| **Velocity at a pass-through waypoint: average of the neighbors** `(P[k+1] − P[k−1]) / (T[k+1] − T[k−1])` | ❌ | **Not the class method.** `hw5p1sol.py` uses `goto(2, 4, 0, −π)`: the midpoint velocity of one long spline, which is 1.5× the average. Both are C¹ (HW6 P4's requirement), because neighboring segments share the knot velocity. The averaging rule (Catmull–Rom) is from outside class. |

### 6.3 Inverse kinematics

| What we do | Status | Where it's from |
|---|---|---|
| `qdot = J# (vd + λ e)`, λ = 20, dt = 0.01, integrate, error from the last command | ✅ | `hw5p3sol.py`, `hw5p4sol.py`, `hw6p3sol.py`. |
| Stacking position and orientation rows (`np.vstack`, `np.concatenate`) | ✅ | `hw6p3sol.py`; `ROS Runtime Tips.pdf` §5.4–5.5. |
| Weighted pseudo-inverse `W (JW)^+` (waist weight 0.15) | ✅ | HW6 P1 (scaling by max joint speed). |
| Damped inverse `J^T (J J^T + γ² I)^-1` | ✅ | HW6 P2(c)–(d), HW7 P3(b). |
| Weighted **and** damped in one formula | 🔶 | The two HW6 formulas combined: `W (JW)^T [(JW)(JW)^T + γ² I]^-1`. Neither homework uses both at once. |
| Pseudo-inverse for a redundant robot | ✅ | HW7 P2(a); `np.linalg.pinv` in `ROS Runtime Tips.pdf` §5.9. |
| Secondary task in the null space `(I − J#J) q̇_sec` | ✅ | HW7 P2(c)–(d), HW7 P3(c). |
| Posture pull `λ_s (q_nom − q)`, speed proportional to distance | ✅ | HW7 P2(c) (center of joint range), HW7 P3(c) (elbow to −90°). |
| Joint-limit push, only within 0.15 rad of a limit (gain 50) | 🔶 | HW7 P2(c)'s "stay in range" secondary task. **Beyond class:** one-sided, with a margin, and HW7 P2(c) says "you will not enforce the limits". It does real work: without it even the normal muscle-up goes 3.2 rad past the shoulder limits (5.6). |
| Custom task rows: 2 of 3 rotation rows (`PERP`), error `a × ŷ` | 🔶 | Dropping rows: HW5 P2–P3 (translation only). Adding a hand-made row: HW7 P2(b). `a × ŷ` is the one-axis version of `eR = ½ Σ R[:,i] × Rd[:,i]`. **Beyond class:** keeping a partial orientation task. |
| Equal-weight stack of all 16 rows (update 1, kept as `priority:=false`) | ✅ | HW7 P2(b) (one solve with an added row). |
| **Strict task priority** `J1# xr1 + N1 (J2 N1)# (xr2 − J2 J1# xr1)` | ❌ | In class the null space only takes a joint velocity `q̇_sec` (HW7). **Projecting a second *task*, with its own Jacobian, into the first task's null space is not in the class material.** It's the next step of the HW7 idea. (HW7 P2(d) says "as we are starting to discuss in class", so it may have been in lecture.) |
| Extra leading `N1` (`N1 (J2 N1)#`) | ❌ | Follows from the above. It's needed because a weighted, damped `(J2 N1)#` doesn't stay exactly in the null space. |
| Different damping per level (γ = 0.02 grip, γ2 = 0.05 pelvis) | 🔶 | Choosing γ: HW6 P2, HW7 P3(b). **Beyond class:** a separate γ for each priority level. |
| **Pelvis error cap** (feedback error limited to 0.10 m) | ❌ | Not in the class material. A guard for the out-of-workspace case of HW7 P3. |
| Newton–Raphson start | ✅ | `hw4p2sol.py`: `qdelta = inv(J) @ xdelta`, iterate, and the initial guess picks the branch. Ours runs the same update through the IK step (λ = 1/dt gives `Δq = J# e`) with a pseudo-inverse in place of `inv(J)`. |

### 6.4 ROS, launch, and tooling

| What we do | Status | Where it's from |
|---|---|---|
| Node structure: `Future`, 100 Hz timer, `self.t = −dt`, `now += Duration`, wait for a `/joint_states` subscriber, `shutdown()` | ✅ | Every `hw5sols` / `hw6sols` node. |
| Publishing `/joint_states`, `/pose`, `/twist` | ✅ | `hw5p3sol.py`, `hw6p3sol.py`. |
| Publishing the fixed finger joints in `/joint_states` | ✅ | Same `JointState` message, extra names. Without them those links have no TF (Runtime Tips §3). |
| Launch file: `robot_state_publisher` + RViz + our node, `on_exit=Shutdown()` | ✅ | `refs/hw5sols/launch/*`, `refs/hw6sols/launch/*`. |
| Launch arguments (`DeclareLaunchArgument`, `LaunchConfiguration`) | 🔶 | Imported in every class launch file but never used there. **Beyond class:** actually declaring and passing them. |
| `ParameterValue`, `PathJoinSubstitution` (typed args, RViz config path) | ❌ | Not in the class material. Standard ROS 2 launch API. |
| Node parameters (`declare_parameter` for `motion`, `target`, `priority`) | 🔶 | `ROS Runtime Tips.pdf` §2.5 covers `ros2 param` but says our nodes "probably don't define any parameters (yet)". HW7 P2 suggests "a mode parameter". **Beyond class:** declaring them in code. |
| **Bar drawn with a `MarkerArray`** | ❌ | Not in the class material. Display only; doesn't affect the IK. |
| SVD / smallest singular value in `check2.py` | ✅ | HW6 P2(a), HW7 P1; `np.linalg.svd` in Runtime Tips §5.9. |
| **Running the IK offline without ROS** (`check2.py` builds `KinematicChain` from the URDF file with a stub node) | ❌ | Our own test tool. It reuses `parse_HTML` from `KinematicChainSol.py` but bypasses the ROS node. |

### 6.5 Summary: what is not from class

| Item | Why it's there | How to justify it |
|---|---|---|
| Floating base inside the IK | The G1 hangs; nothing is bolted down. | `v + ω × r`, the same rule as `Jv` in `KinematicChainSol.py`. |
| Strict task priority (+ the extra `N1`) | So the grip can't be traded for the pelvis (Section 5). | HW7's null-space idea applied to a second task. |
| Pelvis error cap | Bounded requests when the target is unreachable. | Saturating the HW5 P3 feedback term. |
| Catmull–Rom via-point velocity | One rule for any list of waypoints. | Class uses `goto()`'s midpoint velocity; either gives C¹. Could switch to the class rule. |
| `ParameterValue`, `PathJoinSubstitution`, `MarkerArray` | Launch plumbing and drawing the bar. | Standard ROS 2 API; no effect on the robotics. |
| Offline `check2.py` | Testing without RViz. | A test harness, not part of the robot code. |

Everything else is either straight from class (✅) or a small,
named step beyond it (🔶).

### 6.6 Numbers and derivations not computed by the running code

The class asked for some things to be solved by hand. For example, HW5
P1(b) asks for the velocity at B. This lists every number or derivation in
update 2 that the code doesn't compute while running, who produced it, and
what you should be able to redo yourself.

| Item | How it was produced | What to be able to do yourself |
|---|---|---|
| **Waypoint velocities** (e.g. v(PULL) = +0.166 m/s in z) | **Not solved by hand.** `trajectory()` computes them every tick from `(P[k+1] − P[k−1]) / (T[k+1] − T[k−1])`. | The HW5 P1(b) skill: compute one by hand and explain why it gives C¹. The worked example in `STUDY_GUIDE.md` §15.1 (v(PULL), v(DIP), the cubic's coefficients for the pull) **was computed by Claude**. Re-derive it yourself. If you switch to the class rule (`goto` midpoint, §6.2), derive the 1.5× factor too. |
| **`GRIP` offset** `(0.062, ∓0.038, 0)` and **`FINGERS` angles** | Hard-coded in update 1 (first commit, `samxie14`). **No derivation is recorded** in the repo. Checked by Claude from the URDF: with these angles, the last joint of each finger (index, middle, thumb) is 30 mm from the bar axis, which is consistent with a deliberate wrap (see `STUDY_GUIDE.md` §6.1). | How they were found: where the bar sits in the palm frame, and the finger angles that wrap each segment tangent to a 1.6 cm bar. If you can't reproduce this, write it down or ask whoever chose them. |
| **`GRIPAXIS` signs** (−z left, +z right) | Read off the mirrored palm frames in the URDF. Not written down as a derivation. | Show from the URDF (or RViz TF) which palm axis points along +ŷ for each hand. |
| **Waypoints** `HANG`, `PULL`, `DIP`, `SUPPORT` | Design choices, tuned and checked with `check2.py`. Not derived. | Say why each value was chosen. For example, HANG z = −0.73 is just short of full arm extension (−0.78). |
| **Gains and weights** (`lams` 5, `lamlim` 50, γ 0.02 / γ2 0.05, waist `W` 0.15, cap 0.10 m) | Tuned by running. λ = 20 is the class value. | How each was tuned: the HW6 P2 / HW7 P2(d) approach (too small vs too big, keep doubling). |
| **Edges of reach** (z ≈ −0.78, z ≈ +0.22, \|y\| ≈ 0.30–0.35) | **Measured** by running `check2.py`. The +0.22 was measured by Claude this session. | Optional: estimate one by hand from the arm length (about 0.49 m shoulder to grip point) and compare. |
| **Why `N1` appears twice**, and the grip-leak analysis (`STUDY_GUIDE.md` §11.4) | **Derived and measured by Claude** this session. | Explain why a weighted, damped `(J2 N1)#` isn't exactly in the grip's null space, and what the extra `N1` fixes. |
| **Floating-base Jacobian** `[I, −[p − p_pelvis]×; 0, I]` and the **grip shift** `Jv − [r]× Jw` | Derived in update 1 (README §3) from `v + ω × r`. | Derive both on paper. Neither is in the class solutions (§6.1), so you must be able to justify them. |
