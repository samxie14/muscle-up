# G1 Muscle-up: Derivations

Every calculation in [`STUDY_GUIDE.md`](STUDY_GUIDE.md), derived in the
fewest lines that still go step by step, so each can be redone on a
whiteboard. In the study guide each one appears as a highlighted
**✏️ DERIVATION Dn** box at the place it's used. The boxes are generated
from this file, so the two always match.

**How to read a board:** the `Result` line is what you write first and
circle at the end. The lines in between are the steps; anything in
parentheses on the right is the identity or fact that justifies that line.

**Where each derivation comes from.** Every box has a **Class source**
line naming the lecture-note section and the homework, Set 7 or quiz
problem it follows, a **Study** line saying whose half of the
presentation it belongs to (🟦 Karen: parts (a)–(b); 🟧 Sam: parts (c)–(d);
⬜ Both: Other, as in [`README.md`](README.md)), and an **Ours** line for any step that isn't from class.
Abbreviations for the notes in `archive/refs/`:

| Short | Lecture notes |
|---|---|
| KC | Kinematic Chain (`KinematicChain.pdf`) |
| MKC | Multiple Kinematic Chains (`MultipleKinematicChains.pdf`) |
| IK | Inverse Kinematics (`InverseKinematics.pdf`) |
| GI | Generalized Velocity Inverse Kinematics (`GeneralizedInverse.pdf`) |
| Traj | Paths and Trajectories (`Trajectories.pdf`) |

HW3–HW6 are the homework sets (`hwN.pdf`, solutions in `hwNsols/`), Set 7
is our own submission (`ME_133a_Set_7.pdf`), and Quiz/Practice Quiz 1–2 are
the posted solutions. The full joint-by-joint list of the G1 is at the end:
[G1 joint map](#g1-joint-map-every-dof).

**Five facts used over and over** (worth writing in a corner first):

```
a × b = −b × a                     [a]× b = a × b         [a]×ᵀ = −[a]×
a × (b × c) = b(a·c) − c(a·b)      (a × b) × c = b(a·c) − a(b·c)
Ṙ = [ω]× R   (a frame rotating at ω, ω in world)
```

| # | Derivation | Study guide | Who | Class source |
|---|---|---|---|---|
| D1 | [Counting DOFs, rows and matrix sizes](#d1-counting-dofs-rows-and-matrix-sizes) | §2 | 🟦 Karen (a) | Quiz 1 P1–P2; GI §1, §3 |
| D2 | [Reference velocity: why the error decays, tau = 50 ms](#d2-reference-velocity-why-the-error-decays-tau--50-ms) | §3 | 🟦 Karen (a) | IK §3.2, §5; HW5 P3 |
| D3 | [The rotation error eR](#d3-the-rotation-error-er) | §3 | 🟦 Karen (a) | IK §7, §4 |
| D4 | [The grip orientation error a x y](#d4-the-grip-orientation-error-a-x-y) | §4.3 | 🟦 Karen (a) | IK §7, §6, §4 + ours |
| D5 | [Forward kinematics and the world grip point](#d5-forward-kinematics-and-the-world-grip-point) | §5 | 🟦 Karen (b) | KC §3.3, §4.1; HW5 P6 |
| D6 | [Jacobian column of a revolute joint](#d6-jacobian-column-of-a-revolute-joint) | §5 | 🟦 Karen (b) | KC §4.2.2, §5, §6; Quiz 2 P2 |
| D7 | [Shifting the Jacobian to the grip point](#d7-shifting-the-jacobian-to-the-grip-point) | §6 | 🟦 Karen (b) | KC §4.2.1 |
| D8 | [The floating-base hand Jacobian](#d8-the-floating-base-hand-jacobian) | §6 | 🟦 Karen (b) | MKC §3 Steps 1–2 + ours |
| D9 | [Why the grip Jacobian keeps full rank](#d9-why-the-grip-jacobian-keeps-full-rank) | §6 | 🟦 Karen (b) | ours (GI §2.5) |
| D10 | [The damped inverse from least squares](#d10-the-damped-inverse-from-least-squares) | §7 | 🟧 Sam (c) | GI §2.5, §1.5; HW6 P2 |
| D11 | [The damped gain in SVD terms and its maximum](#d11-the-damped-gain-in-svd-terms-and-its-maximum) | §7 | 🟧 Sam (c) | GI §1.6; HW6 P2; Quiz 2 P3 |
| D12 | [The null-space projector](#d12-the-null-space-projector) | §8.1 | 🟧 Sam (c) | GI §1.4, §3; Set 7 P2 |
| D13 | [The primary correction holds the grip](#d13-the-primary-correction-holds-the-grip) | §8.3 | 🟧 Sam (c) | GI §3; Set 7 P2–P3 + ours |
| D14 | [Joint goal time constants](#d14-joint-goal-time-constants) | §9.1 | 🟧 Sam (c) | GI §3.3; Set 7 P2(c), P3(c) |
| D15 | [The joint-limit row](#d15-the-joint-limit-row) | §10.1 | 🟧 Sam (c) | Set 7 P2(b); IK §3.2 + ours |
| D16 | [Elbow lock reach: law of cosines](#d16-elbow-lock-reach-law-of-cosines) | §10.2 | 🟧 Sam (c) | Set 7 P3; law of cosines |
| D17 | [The two caps](#d17-the-two-caps) | §11 | 🟧 Sam (c) | ours (GI §2.5) |
| D18 | [Exact pelvis rotation update](#d18-exact-pelvis-rotation-update) | §12 | 🟧 Sam (c) | IK §6, §6.1; HW5 P4 |
| D19 | [Newton-Raphson from the IK step](#d19-newton-raphson-from-the-ik-step) | §13 | 🟧 Sam (c) | IK §1; HW4 P2 |
| D20 | [Desired pelvis velocity from the waypoint fields](#d20-desired-pelvis-velocity-from-the-waypoint-fields) | §19.1 | ⬜ Both | IK §6.2; HW6 P3 |
| D21 | [Cubic spline coefficients](#d21-cubic-spline-coefficients) | §19.3 | ⬜ Both | Traj §2.3; HW4 P3 |
| D22 | [Waypoint velocities](#d22-waypoint-velocities) | §19.4 | ⬜ Both | HW5 P1(b) + ours (1× not 1.5×) |
| D23 | [Worked spline and the 0.30 m/s peak](#d23-worked-spline-and-the-030-ms-peak) | §19.4 | ⬜ Both | Traj §2.3 |
| D24 | [Sliders: rate limit, lag and feedforward](#d24-sliders-rate-limit-lag-and-feedforward) | §20.3 | ⬜ Both | IK §3.2 + ours |
| D25 | [Geometry and slider-range numbers](#d25-geometry-and-slider-range-numbers) | §15.2 | 🟧 Sam (d) | ours |

---

## D1. Counting DOFs, rows and matrix sizes

**Result:** 35 DOFs on the robot, N = 23 in the IK, 19 task rows, 4 spare (2 per arm).

**Study:** 🟦 **Karen**, part (a): DOFs, tasks, Jacobian sizes

**Class source:** Quiz 1 P1–P2 and Practice Quiz 1 P1 (counting DOFs; a free 3D body has m = 6); GI §1 (M × N Jacobian, rank r) and GI §3 (spare dimensions when r < N, used for a secondary task).

**Ours:** the G1 count itself.

```
robot:    6 pelvis (v, ω) + 12 legs + 3 waist + 7 + 7 arms = 6 + 29 = 35     (+14 fingers, fixed)
IK:       legs are in no task → zero columns → dropped
          N = 6 + 3 + 7 + 7 = 23
rows:     grip   2 hands × (3 position + 2 orientation) = 10
          torso  3 position + 3 orientation             =  6
          waist  3                                       =  3
          task t = 10 + 6 + 3                            = 19
spare:    23 − 19 = 4  →  2 per arm (elbow swivel, roll about the bar)
          per arm: 7 joints − 5 grip rows = 2
sizes:    J_hand 6×23    J_grip = J_p 10×23    J_t 19×23    J_torso = [I₆ 0] 6×23
          J† = Jᵀ (J Jᵀ + γ²I)⁻¹  →  (23×19)(19×19) = 23×19
          I − J_t† J_t  is 23×23, trace ≈ N − rank = 23 − 19 = 4
```

## D2. Reference velocity: why the error decays, tau = 50 ms

**Result:** `ẋ_r = ẋ_d + λe` gives `e(t) = e(0) e^(−λt)`, τ = 1/λ = 50 ms; per tick the error shrinks by `(1 − λdt)` = 20 %, so `λ < 1/dt = 100`.

**Study:** 🟦 **Karen**, part (a): DOFs, tasks, Jacobian sizes

**Class source:** IK §3.2 (`ẋ_r(t_k) = ẋ_d(t_k) + λ e(t_(k−1))`, time constant T = 1/λ), IK §5 (the loop, steps 1–8); HW5 P3 (λ = 20, "10–100 range"); HW6 P3/P4 solutions (`vr = vd + lam*eplast`); Quiz 2 P5.

**Ours:** only the per-tick `(1 − λdt)` bound, one line on top of IK §3.2.

```
task:         J q̇ = ẋ_r = ẋ_d + λ e,      e = x_d − x
rows met:     ẋ = J q̇ = ẋ_d + λ e
error rate:   ė = ẋ_d − ẋ = ẋ_d − (ẋ_d + λe) = −λ e
solve:        e(t) = e(0) e^(−λt)
τ = 1/λ = 1/20 = 0.05 s = 50 ms

per tick (dt = 0.01 s):   e_(k+1) = e_k − dt·λ e_k = (1 − λ dt) e_k = (1 − 0.2) e_k
                          → 20 % of the error removed per tick
no overshoot:             1 − λ dt > 0  ⇒  λ < 1/dt = 100
```

## D3. The rotation error eR

**Result:** `eR(R_d, R) = ½ Σᵢ R[:,i] × R_d[:,i] = n̂ sin θ`, the axis n̂ times the sine of the angle θ that turns R onto R_d; ≈ θ n̂ when small.

**Study:** 🟦 **Karen**, part (a): DOFs, tasks, Jacobian sizes

**Class source:** IK §7 (Orientation Error, steps (a)–(e), reproduced below) and IK §4 (task table: `e_R = ½(x̂_c × x̂_d + ŷ_c × ŷ_d + ẑ_c × ẑ_d)`); HW6 P3/P4 (`wr = wd + lam*eRlast`).

**Ours:** the small-angle check at the bottom (a shortcut, not the class proof).

```
IK §7:  e_R(R_A, R_B) = ½ (x̂_B × x̂_A + ŷ_B × ŷ_A + ẑ_B × ẑ_A)       A = R_d (desired), B = R (current)
(a) relative rotation:   ΔR = R_Bᵀ R_A,     ΔR_ij = (column i of R_B) · (column j of R_A)
(b) axis/angle:          θ = acos((ΔR11 + ΔR22 + ΔR33 − 1)/2)
                         n̂ = 1/(2 sin θ) · (ΔR32 − ΔR23,  ΔR13 − ΔR31,  ΔR21 − ΔR12)
(c) error, in B:         ᴮe = n̂ sin θ = ½ (ΔR32 − ΔR23, ΔR13 − ΔR31, ΔR21 − ΔR12)
                         ΔR32 − ΔR23 = ẑ_B·ŷ_A − ŷ_B·ẑ_A    (and so on)
(d) to the world:        e = R_B ᴮe = ½ [ x̂_B(ẑ_B·ŷ_A − ŷ_B·ẑ_A) + ŷ_B(x̂_B·ẑ_A − ẑ_B·x̂_A)
                                         + ẑ_B(ŷ_B·x̂_A − x̂_B·ŷ_A) ]
(e) group the x̂_A terms:  ẑ_B(ŷ_B·x̂_A) − ŷ_B(ẑ_B·x̂_A) = (ŷ_B × ẑ_B) × x̂_A     ((c × b) × a = b(c·a) − c(b·a))
                                                     = x̂_B × x̂_A           (ŷ × ẑ = x̂)
    same for ŷ_A, ẑ_A  ⇒   e = ½ (x̂_B × x̂_A + ŷ_B × ŷ_A + ẑ_B × ẑ_A) = n̂ sin θ   ✓
sin θ (not θ): shortest way round, continuous through 180°

quick small-angle check (ours):  rᵢ = column i of R,   R_d = R turned by a small θ
    r_dᵢ ≈ rᵢ + θ × rᵢ
    rᵢ × r_dᵢ = rᵢ × (θ × rᵢ) = θ(rᵢ·rᵢ) − rᵢ(rᵢ·θ) = θ − rᵢ(rᵢ·θ)      (a × (b × c) = b(a·c) − c(a·b))
    Σᵢ = 3θ − θ = 2θ        (Σ rᵢrᵢᵀ = I)        ⇒   ½ Σᵢ = θ   ✓
```

## D4. The grip orientation error a x y

**Result:** error `PERP (a × ŷ)` with rows `PERP Jh[3:6]` (ω_x, ω_z); ω_y, roll about the bar, doesn't change it, so it's left free.

**Study:** 🟦 **Karen**, part (a): DOFs, tasks, Jacobian sizes

**Class source:** built from IK §7 (error = n̂ sin θ, so `|a × ŷ|` = sin of the angle), IK §6 (`Ṙ = [ω]×R`) and IK §4 (a task can be any subset of position/orientation rows).

**Ours:** the 5-row grip (drop the row about the bar) is our design, not a class formula.

```
a = R · GRIPAXIS   (palm axis, world),   want a = ŷ (along the bar)
|a × ŷ| = sin(angle a→ŷ),  direction = axis that turns a onto ŷ       → same form as eR (D3)
y part:   (a × ŷ)·ŷ = 0   ⇒ only x, z carry information   ⇒ PERP = [[1,0,0],[0,0,1]]

how ω changes it:   ȧ = ω × a,   near the goal a ≈ ŷ
d/dt (a × ŷ) = (ω × a) × ŷ ≈ (ω × ŷ) × ŷ
             = ŷ (ω·ŷ) − ω (ŷ·ŷ)                  ((a × b) × c = b(a·c) − a(b·c))
             = −(ω − ω_y ŷ) = −(ω_x, 0, ω_z)
⇒ ω_y (roll about the bar) doesn't change the error   → drop that row, roll is free
⇒ rows ω_x, ω_z = λ (a × ŷ)_x,z   give   ė = −λ e     (same decay as D2)
```

## D5. Forward kinematics and the world grip point

**Result:** `T = Π (Tshift · Rot(n, qᵢ))` down the chain; world grip point `p = p_c + R_c (p_palm + R·GRIP)`.

**Study:** 🟦 **Karen**, part (b): forward kinematics and Jacobians

**Class source:** KC §3.3 (URDF → chain: fixed `<origin>` then `Rot(n, θ)`), KC §4.1 (`T⁰ᵢ = T⁰ᵢ₋₁ · ⁱ⁻¹Tᵢ`, `nᵢ = R⁰ᵢ n_local`); HW5 P6 (fkin in KinematicChain.py: `T @ T_from_Rp(Rotn(nlocal, q), pzero())`); Quiz 1 P5, Practice Quiz 1 P3 (chains by hand); MKC §3 Step 2 (chaining a frame onto another).

**Ours:** the GRIP offset values.

```
T = I                                   (pelvis frame)
each URDF step:   T ← T · Tshift        (fixed <origin xyz rpy>)
revolute joint:   T ← T · Rot(n_local, qᵢ)
                  record  pᵢ = position of T,   nᵢ = R_T · n_local
tip:              (p_palm, R) = T        (pelvis frame)
grip offset:      r = R · GRIP           (GRIP = (0.062, ∓0.038, 0) in the palm frame)
world:            p = p_c + R_c (p_palm + r),      R_world = R_c R
```

## D6. Jacobian column of a revolute joint

**Result:** `Jv[:,i] = nᵢ × (p_tip − pᵢ)`, `Jw[:,i] = nᵢ`.

**Study:** 🟦 **Karen**, part (b): forward kinematics and Jacobians

**Class source:** KC §4.2.2 (rotary joint: `ω_i = ω_(i−1) + n_i θ̇_i`), KC §5 (sum up the chain), KC §6 (the revolute column); HW5 P6 solution (`Jv[:,i] = cross(n[i], ptip − p[i])`); Quiz 2 P2, Practice Quiz 2 P2, HW4 P4 (Jacobian by geometry).

```
joint i turns at q̇ᵢ about axis nᵢ through point pᵢ
⇒ everything past it rotates at   ω = nᵢ q̇ᵢ
a point at p_tip on that body moves at   ω × (p_tip − pᵢ) = nᵢ × (p_tip − pᵢ) q̇ᵢ
⇒ Jv[:, i] = nᵢ × (p_tip − pᵢ)        Jw[:, i] = nᵢ
all joints add:   v = Σ Jv[:,i] q̇ᵢ = Jv q̇,     ω = Jw q̇          (3×10 each)
```

## D7. Shifting the Jacobian to the grip point

**Result:** `Jv_grip = Jv − [r]× Jw`, `Jw` unchanged.

**Study:** 🟦 **Karen**, part (b): forward kinematics and Jacobians

**Class source:** KC §4.2.1 (fixed transform: `v_i = v_(i−1) + ω × (p_i − p_(i−1))`, ω unchanged): the grip point is a fixed transform past the palm.

```
r = R · GRIP   (palm origin → grip point, pelvis frame)
rigid body:   v_grip = v_palm + ω × r
                     = Jv q̇ + (Jw q̇) × r
                     = Jv q̇ − r × (Jw q̇)          (a × b = −b × a)
                     = (Jv − [r]× Jw) q̇           ([r]× b = r × b)
⇒ Jv_grip = Jv − [r]× Jw;   Jw unchanged (one rigid body has one ω)

        [  0   −r_z   r_y ]
[r]× =  [ r_z    0   −r_x ]
        [−r_y   r_x    0  ]
```

## D8. The floating-base hand Jacobian

**Result:** `J_hand = [[I₃, −[p − p_c]×, R_c Jv_grip, 0], [0, I₃, R_c Jw, 0]]`, 6×23; and `J_torso = [I₆ 0]`.

**Study:** 🟦 **Karen**, part (b): forward kinematics and Jacobians

**Class source:** MKC §3 Step 1 (put each chain's Jacobian in its own columns, zeros elsewhere) and Step 2 (differentiate through a rotating frame: `Ṙᵀ` gives the `[p]× Jω` term); IK §6 (`Ṙ = [ω]×R`).

**Ours:** treating the pelvis as 6 extra unknowns (v, ω). In class the base was fixed; the algebra is the same as MKC Step 2.

```
MKC Step 1 (full width): each chain's Jacobian goes in its own columns, 0 elsewhere
   unknowns q̇_c = [v (3), ω (3), waist (3), left arm (7), right arm (7)],   N = 23
   chain pelvis → waist → left arm → palm fills columns waist + left arm; right arm columns = 0
MKC Step 2 (a frame that moves): here the moving frame is the pelvis (p_c, R_c) in the world
p = p_c + R_c p_rel,          p_rel = p_palm + r   (pelvis frame)
ṗ = ṗ_c + Ṙ_c p_rel + R_c ṗ_rel                          (product rule)
  = v + [ω]× R_c p_rel + R_c Jv_grip q̇                   (Ṙ_c = [ω]× R_c, IK §6;  D7)
  = v + ω × (p − p_c) + R_c Jv_grip q̇                    (R_c p_rel = p − p_c)
  = v − [p − p_c]× ω + R_c Jv_grip q̇                     (a × b = −[b]× a)
ω_hand = ω + R_c Jw q̇                                    (angular velocities add, KC §4.2.2)

             v       ω              this chain (10)     other arm (7)
J_hand = [   I₃   −[p − p_c]×        R_c Jv_grip            0  ]    v rows
         [   0       I₃              R_c Jw                 0  ]    ω rows      → 6 × 23
compare MKC:  J^v = R_fᵀ(J^v_r − J^v_f) + [p_r − p_f]× J^ω_f   (same [p]× J^ω term, other direction)
torso task = pelvis (v, ω) = first 6 unknowns   ⇒   J_torso = [I₆ 0]
```

## D9. Why the grip Jacobian keeps full rank

**Result:** rank J_grip = 10 even with both arms straight, because the pelvis supplies the direction a straight arm loses. The rank loss appears only in J_t.

**Study:** 🟦 **Karen**, part (b): forward kinematics and Jacobians

**Class source:** background only: GI §2.5 (singularity = temporary rank deficiency, huge q̇ nearby), GI §4(c) (γ as small as the singular values may go); HW6 P2 (near-singular 3 DOF).

**Ours:** the whole rank argument.

```
straight arm: loses 1 direction, the hand moving outward along the arm (mostly vertical here)
pelvis (v, ω) moves the hands by:
   left:   v + ω × (p_L − p_c)
   right:  v + ω × (p_R − p_c)
   common part:  v            → any vector
   difference:   ω × (p_L − p_R),  p_L − p_R ≈ 0.44 ŷ  → any vector ⊥ to the bar (via ω_x, ω_z)
⇒ any pair (left outward, right outward) can be made by some (v, ω); the arms do the rest
⇒ the 10 grip rows stay independent → rank 10 → small γ_p = 0.02 is safe
in J_t the torso rows [I₆ 0] also fix (v, ω) → nothing left to cover outward
⇒ two rows of J_t nearly dependent → σ_min(J_t) → 0 (one per straight arm)
```

## D10. The damped inverse from least squares

**Result:** `J† = Jᵀ (J Jᵀ + γ² I)⁻¹` minimizes `‖J q̇ − ẋ‖² + γ² ‖q̇‖²`: the left inverse of the task with extra rows `γI q̇ → 0`.

**Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)

**Class source:** GI §2.5 (cost `½‖v − Jq̇‖² + ½γ²‖q̇‖²` = extra rows `[J; γI]`, left inverse, reproduced below), GI §1.5 (both forms equal: multiply out), GI §1.2–1.3 (left/right inverse); HW6 P2(c) (γ = 0.01, 0.1); Set 7 P3(b) (γ = 0.05); Practice Quiz 2 P4.

```
GI §2.5:   q̇ = argmin  ½‖ẋ − J q̇‖² + ½γ²‖q̇‖²
same as extra task rows:   [ J  ] q̇ → [ ẋ ]          ‖[J; γI] q̇ − [ẋ; 0]‖² = ‖Jq̇ − ẋ‖² + γ²‖q̇‖²
                           [ γI ]      [ 0 ]          A = [J; γI] is (M+N)×N: tall, always full column rank
left inverse (GI §1.3):    q̇ = (AᵀA)⁻¹ Aᵀ b
      AᵀA = JᵀJ + γ²I,      Aᵀb = Jᵀẋ + γI·0 = Jᵀẋ
      q̇ = (JᵀJ + γ²I)⁻¹ Jᵀ ẋ                       (23×23 inverse)
(same by calculus:  ∂/∂q̇ = −Jᵀ(ẋ − Jq̇) + γ²q̇ = 0)
GI §1.5, multiply out:   Jᵀ (J Jᵀ + γ² I) = JᵀJJᵀ + γ²Jᵀ = (Jᵀ J + γ² I) Jᵀ
             ⇒   (Jᵀ J + γ² I)⁻¹ Jᵀ = Jᵀ (J Jᵀ + γ² I)⁻¹
                 q̇ = Jᵀ (J Jᵀ + γ² I)⁻¹ ẋ = J† ẋ            (19×19 inverse: the code's dinv)
γ = 0:  J⁺ = Jᵀ (J Jᵀ)⁻¹, the right inverse (GI §1.2); J Jᵀ singular at a singularity → fails
γ > 0:  eigenvalues of J Jᵀ + γ² I are σ² + γ² ≥ γ² > 0 → always invertible
```

## D11. The damped gain in SVD terms and its maximum

**Result:** each direction's gain `1/σ` becomes `σ/(σ² + γ²)`: ≈ 1/σ when σ ≫ γ, → 0 as σ → 0, at most `1/(2γ)` at σ = γ (25 for γ_p, 10 for γ_t).

**Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)

**Class source:** GI §1.6 (SVD; damped `sᵢ/(sᵢ² + γ²)`; explicit blending), GI §4(c) (choosing γ); HW6 P2(c)–(e) (this exact formula, γ = 0.01 vs 0.1); Quiz 2 P3 (achieved velocity `s²/(s² + γ²)`).

**Ours:** the maximum 1/(2γ) (one derivative).

```
J = U Σ Vᵀ                    (U, V orthogonal;  Σ = diag(σ))
J Jᵀ + γ² I = U Σ² Uᵀ + γ² U Uᵀ = U (Σ² + γ² I) Uᵀ
J† = V Σ Uᵀ · U (Σ² + γ² I)⁻¹ Uᵀ = V diag( σ / (σ² + γ²) ) Uᵀ
compare J⁺ = V diag(1/σ) Uᵀ

g(σ) = σ / (σ² + γ²)
   σ ≫ γ:   ≈ σ/σ² = 1/σ          (nearly exact)
   σ → 0:   ≈ σ/γ² → 0            (gives up that direction)
max:   g'(σ) = (σ² + γ² − 2σ²) / (σ² + γ²)² = 0   ⇒   σ = γ
       g(γ) = γ / (2γ²) = 1/(2γ)
       vs undamped 1/σ = 1/γ there  →  exactly half: γ is the σ where damping takes over
numbers:   γ_p = 0.02 → 1/0.04 = 25        γ_t = 0.05 → 1/0.10 = 10
```

## D12. The null-space projector

**Result:** `J (I − J⁺J) = 0`, so the secondary can't disturb the task; `I − J_t†J_t` keeps 23 − 19 = 4 directions.

**Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)

**Class source:** GI §1.4 (`J J⁺ J = J`), GI §3 (`q̇ = J†v + (I − J†J) q̇_sec`; with J⁺ the achieved task velocity is independent of the secondary; damped blends); Set 7 P2(c) (joint centering in the null space).

```
pseudo-inverse property:   J J⁺ J = J        (from SVD: U Σ (1/Σ) Σ Vᵀ = U Σ Vᵀ)
J (I − J⁺ J) q̇_s = (J − J J⁺ J) q̇_s = (J − J) q̇_s = 0
⇒ whatever q̇_s is, the projected part changes none of the task rows
damped:   J J† = U diag( σ²/(σ² + γ²) ) Uᵀ ≈ I   when σ ≫ γ   ⇒   J (I − J† J) ≈ 0
size:     null space dimension = N − rank = 23 − 19 = 4 = trace(I − J⁺J)
```

## D13. The primary correction holds the grip

**Result:** `q̇_c = J_p† ẋ_rp + (I − J_p† J_p) q̇_s` meets the grip (`J_p q̇_c ≈ ẋ_rp`) whatever q̇_s is, and equals q̇_s when everything is reachable.

**Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)

**Class source:** GI §3 (same formula, achieved `J_p q̇ = J_p J_p⁺ v_p`); Set 7 P2(b) (extra primary rows) and P3(c).

**Ours:** nesting it twice: the full task-t solution becomes the secondary of a grip-only primary.

```
(1) multiply by J_p:
    J_p q̇_c = J_p J_p† ẋ_rp + (J_p − J_p J_p† J_p) q̇_s
            ≈ ẋ_rp + (J_p − J_p) q̇_s = ẋ_rp            (J_p J_p† ≈ I: γ_p small, rank 10 by D9)
    → grip met every tick; any shortfall lands on the torso

(2) reachable: q̇_s already meets the grip rows (they're in task t): J_p q̇_s = ẋ_rp
    q̇_c = J_p† (J_p q̇_s) + q̇_s − J_p† J_p q̇_s = q̇_s
    → the correction changes nothing in the normal motion
```

## D14. Joint goal time constants

**Result:** each joint relaxes to its goal with τᵢ = 1/(λ_s Kᵢ): roll 67 ms, yaw/wrists/waist 200 ms, elbow 2 s.

**Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)

**Class source:** GI §3.3 (`q̇_sec = λ_s (q_goal − q)`), GI §3.1 (λ_s sets the convergence speed); Set 7 P2(c) (λ = 5 joint centering) and P3(c) (elbow-only goal, λ_s = 5); per-joint weights like W in HW6 P1 / Quiz 2 P4; τ = 1/λ as in IK §3.2.

**Ours:** the per-joint K values.

```
q̇ᵢ = λ_s Kᵢ (q_goal,i − qᵢ)       (if nothing else acted on the joint)
⇒  (q_goal − q)˙ = −λ_s Kᵢ (q_goal − q)   ⇒   decays as e^(−λ_s Kᵢ t),   τᵢ = 1/(λ_s Kᵢ)
λ_s = 5 /s:
   shoulder roll   K = 3    → τ = 1/15  ≈ 67 ms     (elbows tucked firmly)
   yaw, wrists,    K = 1    → τ = 1/5   = 200 ms
   waist
   elbow           K = 0.1  → τ = 1/0.5 = 2 s       (slow: bends back, doesn't fight the press)
   shoulder pitch  K = 0    → no pull                (left to the tasks)
(it's projected by I − J_t†J_t, D12, so only the part that leaves the tasks alone acts)
```

## D15. The joint-limit row

**Result:** a locked joint gets the row `eᵢᵀ q̇ = (limit − qᵢ)/dt`, which lands it exactly on the limit.

**Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)

**Class source:** Set 7 P2(b) (add a joint as an extra primary task row, `ẋ_r = −λ x₇`); IK §3.2 (`q_k = q_(k−1) + dt q̇`).

**Ours:** rate `(limit − q)/dt`, i.e. λ = 1/dt so it lands in one tick (same idea as D19).

```
predict:     qᵢ⁺ = qᵢ + dt q̇ᵢ          lock joint i if qᵢ⁺ > q_hi or qᵢ⁺ < q_lo
want:        qᵢ + dt · rate = limit    ⇒    rate = (limit − qᵢ) / dt
row:         eᵢᵀ q̇ = rate,   eᵢᵀ = row i of I₂₃ (picks joint i's column)
example:     elbow at 1.295, lock 1.30:   rate = 0.005 / 0.01 = 0.5 rad/s → lands on 1.30
```

## D16. Elbow lock reach: law of cosines

**Result:** locking at 1.30 instead of straight (1.45) keeps ≥ `cos(0.075)` ≈ 99.7 % of the arm's reach.

**Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)

**Class source:** law of cosines, as in Set 7 P3's start pose (`acos((0.7 − 0.15)/(2·0.4))`) and the 3 DOF / planar IK of HW4 P1–P2 and Quiz 1 P4.

**Ours:** the reach-ratio bound.

```
upper arm a, forearm b, bend φ away from straight  →  inside angle at the elbow = π − φ
d² = a² + b² − 2ab cos(π − φ) = a² + b² + 2ab cos φ          (cos(π − φ) = −cos φ)
straight:  d(0) = a + b
a = b:     d² = 2a² (1 + cos φ) = 4a² cos²(φ/2)              (1 + cos φ = 2 cos²(φ/2))
           d / d(0) = 2a cos(φ/2) / 2a = cos(φ/2)
a = b is the worst case:
           (d / d(0))² = [(a + b)² − 2ab(1 − cos φ)] / (a + b)²  = 1 − [2ab/(a + b)²](1 − cos φ)
           2ab/(a + b)² ≤ ½                                  ((a − b)² ≥ 0), equality at a = b
numbers:   φ = 1.45 − 1.30 = 0.15 rad
           cos(0.075) ≈ 1 − 0.075²/2 = 1 − 0.0028 = 0.997   →  ≥ 99.7 % of full reach
```

## D17. The two caps

**Result:** uncapped feedback would ask 14 m/s; the cap limits it to `λ e_max = 2 m/s` (≈ 7× the fastest spline speed); scaling q̇_s keeps its direction.

**Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)

**Class source:** motivation only: GI §2.5 (near a singularity the speeds are "not achievable"), GI §4(c); joint-speed scaling in HW6 P1 (`ν = q̇ / q̇_max`).

**Ours:** both caps.

```
why: hang at −1.5, pelvis stuck at −0.78  →  e = 1.5 − 0.78 = 0.72 m
     λ e = 20 × 0.72 = 14.4 m/s                     (grows without bound)

error cap:   e ← e · min(1, e_max / |e|)             (same direction, |e| ≤ e_max)
             (position and rotation separately)
             max feedback = λ e_max = 20 × 0.10 = 2 m/s (and 2 rad/s)
             vs fastest spline speed 0.30 m/s (D23):  2 / 0.30 ≈ 7×

speed cap:   s = min(1, v_max / fastest(q̇_s)),    q̇_s ← s q̇_s
             J (s q̇_s) = s (J q̇_s)   → every row scaled by the same s
             → same direction, same proportions, just slower
             (clipping one joint changes the direction → rows no longer met in proportion)
             v_max = 2.5 > 2.3 (fastest normal joint, the elbow) → never acts normally
```

## D18. Exact pelvis rotation update

**Result:** `R_c ← Rot(ω/|ω|, |ω| dt) R_c` is exact for constant ω; the Euler step `R + dt[ω]×R` drifts off a rotation by dt² per step.

**Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)

**Class source:** IK §6 (`Ṙ = [ω]×R`), IK §6.1 (rotation about a constant axis: `R = R₀ Rot(n, α)`, `ω = R₀ n α̇`; a constant ω over dt is exactly this with α = |ω|dt); HW5 P4 (gimbal, `Rotn`).

**Ours:** the Euler-drift check.

```
Ṙ = [ω]× R,  ω constant over dt   ⇒   R(t + dt) = e^([ω]× dt) R(t)
e^([ω]× dt) = Rot(ω̂, |ω| dt)                     (Rodrigues: rotate by angle |ω|dt about ω̂)
Euler instead:   R⁺ = (I + dt [ω]×) R
   (I + dt[ω]×)ᵀ (I + dt[ω]×) = (I − dt[ω]×)(I + dt[ω]×)      ([ω]×ᵀ = −[ω]×)
                              = I − dt² [ω]×²   ≠ I
   → R⁺ is not orthonormal; the dt² error adds up every tick
```

## D19. Newton-Raphson from the IK step

**Result:** with `ẋ_d = 0` and `λ = 1/dt`, one IK step is `Δq = J† e`, a (damped) Newton–Raphson step.

**Study:** 🟧 **Sam**, part (c): the IK (priorities, weighting, singularities)

**Class source:** IK §1 (`qᵢ = qᵢ₋₁ + c J⁻¹ e`, c = 1; the initial guess picks the multiplicity), IK §3.2 (velocity IK "subsumes" Newton–Raphson); HW4 P2 (Newton–Raphson, full steps).

```
one tick:    Δq = dt q̇ = dt · J† (ẋ_d + λ e)
startup:     ẋ_d = 0,  λ = 1/dt
             Δq = dt · J† (e / dt) = J† e
Newton–Raphson (IK §1):   q_k = q_(k−1) + c J⁻¹ e,   c = 1   ✓   (J⁻¹ → damped J†)
300 iterations from the arms-up guess; the guess picks the branch
```

## D20. Desired pelvis velocity from the waypoint fields

**Result:** `p_d = PBAR + (x, y, z)`, `v_d = (ẋ, ẏ, ż)`; `R_d = Roty(pitch)` gives `ω_d = ŷ · pitch_dot`.

**Study:** ⬜ **Both**, Other: trajectory and sliders

**Class source:** IK §6.2 (Euler angles: each `Rot` adds `ω = R n α̇`), IK §6 (`Ṙ = [ω]×R`); HW6 P3 (`R_d = Rotz(π/2 s_R)`, `ω_d = e_z (π/2) ṡ_R`); HW5 P4.

```
position:   p_d = PBAR + (x, y, z)          ⇒   v_d = (ẋ, ẏ, ż)      (PBAR constant)
lean:       R_d = Roty(pitch(t))
            Ṙ_d = [ŷ]× Roty(pitch) · pitch_dot          (rotation about a fixed axis ŷ)
compare     Ṙ = [ω]× R   ⇒   ω_d = ŷ · pitch_dot
numbers:    pelvis z = −0.78 from the bar  →  world z = 1.6 − 0.78 = 0.82 m
```

## D21. Cubic spline coefficients

**Result:** `c0 = p0`, `c1 = v0`, `c2 = 3(pf − p0)/T² − vf/T − 2v0/T`, `c3 = −2(pf − p0)/T³ + (vf + v0)/T²`.

**Study:** ⬜ **Both**, Other: trajectory and sliders

**Class source:** Traj §2.3 (Cubic Spline: same four conditions, same c0…c3; also the matrix form `Y`), Traj §1.2 (smoothness: C¹ = continuous velocity); HW4 P3 (cubic vs quintic); HW5 P1 solution (`spline(t, T, p0, pf, v0, vf)`); Quiz 2 P1 (segments with matched velocities).

```
p(τ) = c0 + c1 τ + c2 τ² + c3 τ³        ṗ(τ) = c1 + 2c2 τ + 3c3 τ²        τ ∈ [0, T]
p(0) = p0   ⇒   c0 = p0
ṗ(0) = v0   ⇒   c1 = v0
p(T) = pf   ⇒   c2 T² + c3 T³  = pf − p0 − v0 T            (i)
ṗ(T) = vf   ⇒   2c2 T + 3c3 T² = vf − v0                   (ii)
(ii) − (2/T)(i):   c3 T² = vf − v0 − 2(pf − p0)/T + 2v0
               ⇒   c3 = −2(pf − p0)/T³ + (vf + v0)/T²
(i)/T² − c3 T:     c2 = (pf − p0)/T² − v0/T − c3 T
               ⇒   c2 = 3(pf − p0)/T² − vf/T − 2v0/T
C¹ at waypoints: neighbors share p and v; 4 coefficients are used up ⇒ acceleration can jump
linear in (p0, pf, v0, vf) ⇒ scaling all waypoints by A scales the curve by A (used in D24)
```

## D22. Waypoint velocities

**Result:** interior waypoint velocity = slope between its neighbors; 0 at the ends and at holds. PULL z 0.180 m/s; DIP z 0.213 m/s, pitch 0.167 rad/s.

**Study:** ⬜ **Both**, Other: trajectory and sliders

**Class source:** HW5 P1(b) (give an interior waypoint a nonzero velocity so the joint doesn't stop there), Traj §1.4 (segments, waypoints). Class answer: "imagine a single 4 s spline", i.e. the midpoint velocity of one rest-to-rest cubic = **1.5 ×** the neighbor slope (`vpan = 1.5·π/4`).

**Ours:** we use the neighbor slope itself (1× instead of 1.5×): simpler, works for any spacing, still C¹; the cost is that acceleration can jump at the waypoint (the class value avoids that only for two equal rest-to-rest legs).

```
interior k:   v_k = (P[k+1] − P[k−1]) / (T[k+1] − T[k−1])
ends, or a held value (P[k] equals a neighbor):   v_k = 0

muscle-up z:      HANG −0.78 @ 1.5 s,  PULL −0.45 @ 3.5 s,  DIP −0.15 @ 5.0 s,  SUPPORT +0.19 @ 6.5 s
   v_z(PULL) = (−0.15 − (−0.78)) / (5.0 − 1.5) = 0.63 / 3.5 = 0.180 m/s
   v_z(DIP)  = (0.19 − (−0.45))  / (6.5 − 3.5) = 0.64 / 3.0 = 0.213 m/s
muscle-up pitch:  HANG 0,  PULL −0.20,  DIP 0,  SUPPORT +0.30
   v_pitch(PULL) = (0 − 0) / 3.5 = 0                  → the lean back peaks exactly at PULL
   v_pitch(DIP)  = (0.30 − (−0.20)) / 3.0 = 0.167 rad/s
```

## D23. Worked spline and the 0.30 m/s peak

**Result:** pull: `z(τ) = −0.78 + 0.1575τ² − 0.0375τ³` (ends at −0.45 ✓); fastest pelvis speed 0.30 m/s at t ≈ 5.5 s in the press.

**Study:** ⬜ **Both**, Other: trajectory and sliders

**Class source:** Traj §2.3 (coefficients), plugged in; the peak from setting the derivative of ż to 0 (calculus).

**Ours:** the numbers.

```
pull, HANG (1.5 s) → PULL (3.5 s):  p0 = −0.78, pf = −0.45, v0 = 0 (leaves a hold), vf = 0.18, T = 2
   pf − p0 = 0.33
   c2 = 3(0.33)/4 − 0.18/2 − 0     = 0.2475 − 0.09  = 0.1575
   c3 = −2(0.33)/8 + (0.18 + 0)/4  = −0.0825 + 0.045 = −0.0375
   z(τ) = −0.78 + 0.1575 τ² − 0.0375 τ³
   check:  z(2) = −0.78 + 0.63 − 0.30 = −0.45 ✓     ż(2) = 0.63 − 0.45 = 0.18 ✓
   t = 2.0 (τ = 0.5):   z = −0.745,   ż = 0.1575 − 0.028 = 0.129 m/s

press, DIP (5.0 s) → SUPPORT (6.5 s):  p0 = −0.15, pf = 0.19, v0 = 0.213, vf = 0 (hold), T = 1.5
   pf − p0 = 0.34
   c2 = 3(0.34)/2.25 − 0 − 2(0.213)/1.5 = 0.453 − 0.284 = 0.169
   c3 = −2(0.34)/3.375 + (0 + 0.213)/2.25 = −0.201 + 0.095 = −0.107
   ż(τ) = 0.213 + 2(0.169) τ + 3(−0.107) τ² = 0.213 + 0.338 τ − 0.320 τ²
   max:  z̈ = 0.338 − 0.640 τ = 0   ⇒   τ = 0.53   (t ≈ 5.5 s)
   ż_max = 0.213 + 0.338(0.53) − 0.320(0.53)² = 0.213 + 0.179 − 0.090 ≈ 0.30 m/s
```

## D24. Sliders: rate limit, lag and feedforward

**Result:** ≤ 3 mm per tick; a yank from −0.78 to −1.20 takes 1.4 s; without feedforward a 0.3 m/s target trails by `v/λ = 15 mm`; feedforward `∓ḋz/2` and `ẏ = Ȧu + Au̇`.

**Study:** ⬜ **Both**, Other: trajectory and sliders

**Class source:** IK §3.2 (feedforward ẋ_d + feedback λe, bandwidth λ, time constant 1/λ); product rule as in IK §6.2 / HW5 P4 (`wd = nO·betadot + Rotn(nO, beta) @ ny()·alphadot`).

**Ours:** the rate limit and the lag estimate.

```
rate limit:    per tick ≤ RATE · dt = 0.3 × 0.01 = 0.003 m = 3 mm
yank time:     −0.78 → −1.20 is 0.42 m;   0.42 / 0.3 = 1.4 s

lag without feedforward (target moving at v, rows met):
   ė = ẋ_d − ẋ = v − λ e          (the feedback only sees λe)
   steady state ė = 0   ⇒   e = v / λ = 0.3 / 20 = 0.015 m = 15 mm

feedforward keeps ẋ_d = d/dt x_d:
   bar offset:   lz = −dz/2,  rz = +dz/2      ⇒   l̇z = −ḋz/2,   ṙz = +ḋz/2
   typewriter:   y(t) = A u(t)                (spline linear in waypoints, D21)
                 ẏ = Ȧ u + A u̇               (product rule: spline gives A u̇, we add Ȧ u)
```

## D25. Geometry and slider-range numbers

**Result:** hands 0.44 m apart; the slider ends are 42 cm and 41 cm past reach.

**Study:** 🟧 **Sam**, part (d): tuning

**Class source:** arithmetic on the values in `robot.py` and `scenarios.py`.

**Ours:** all of it.

```
hands:          ±0.22 from the middle  →  2 × 0.22 = 0.44 m apart
pelvis height:  bar 1.6 + (−0.78) = 0.82 m above the floor at the hang
bottom slider:  1.20 − 0.78 = 0.42 m past reach
top slider:     0.60 − 0.19 = 0.41 m past reach
```

---

## G1 joint map: every DOF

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
