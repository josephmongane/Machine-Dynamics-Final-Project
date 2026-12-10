# Shared System Spec: Skateboard Pop and Slide (ME 314 Final Project)

**Orchestrator ("elephant") reference. Subagents do not read this file.** This is the master copy of the model, the notation and the file contracts. Each task file (`01_…` to `04_…`) is a self-contained "goldfish" brief that inlines only the parts of this spec that its subagent needs. When the model changes, edit this file **and** every brief that repeats the changed section (see §12).

The derivations come from the student's handwritten notes. Where a note below says **VERIFY**, the transcription is uncertain or the note may contain an error. Check the geometry numerically (plot the frames) before relying on it, and record what you decided in a markdown cell.

---

## 1. Physical setup (planar, in the x–y plane)

- **Board**: a rigid body made up of a flat deck, two angled tails (tail and nose), two trucks and two wheels. Each wheel is a **diamond** for contact purposes and a **disk** for inertia.
- **Foot 1**: not a body. It is a time-varying downward force `F(t)` applied at the tail tip frame {T1}.
- **Foot 2**: a rigid rectangular block of mass `M_foot`, translation only (no rotation). It moves with an initial velocity and hits the top of the board. This collision stands in for the "slide".
- Gravity `g` points in −y. The ground is the line y = 0 in {s}.
- **Ground impacts (φ1–φ10) are elastic**: energy is conserved across them.
- **Foot–board impacts (φ11–φ16, the foot corners r8/r9) are plastic**: the foot and board leave the impact with zero relative normal velocity, and energy is lost.

### Configuration

```
q = [x_A, y_A, theta_A, x_B, y_B]      # 5 DOF
```
- `x_A, y_A, theta_A`: pose of board frame {A} in the world frame {s}
- `x_B, y_B`: position of the foot frame {B} (its center) in {s}

## 2. Parameters (names are shared with param.csv)

| Name | Meaning |
|---|---|
| `w` | deck thickness |
| `l1` | horizontal distance from {A} to each wheel/truck center |
| `l2` | half-length of the flat deck (from {A} to the start of the tail bend) |
| `l3` | length of each angled tail |
| `h2` | height of the truck (deck bottom to wheel center) |
| `d` | wheel diamond width (corner to corner) |
| `theta_T` | angle of the tail/nose kick relative to the deck |
| `M_B` | deck mass (flat part plus the two tails) |
| `M_T` | mass of one truck |
| `M_w` | mass of one wheel |
| `M_foot` | mass of foot 2 |
| `h_f`, `w_f` | height and width of the foot block |
| `g` | gravity |
| forcing parameters | see §6 |

`h1` is **derived, not a parameter**: it is the vertical offset from {A} to the bottom of the deck, equal to −ȳ (see §3).

## 3. Frames (all transforms are SE(3) 4×4, planar)

Write `T(x,y)` for a pure translation and `R(θ)` for a rotation about z.

- `g_sA = T(x_A, y_A) · R(theta_A)`. {A} is the board's center of mass, with the deck centered over it.
- `g_sB = T(x_B, y_B)`. {B} is the center of the foot block.
- Wheel frames, at the wheel centers:
  - `g_Aw1 = T(-l1, -h2 + h1)` (rear wheel)
  - `g_Aw2 = T(+l1, -h2 + h1)` (front wheel)
  - **VERIFY** the sign of the y offset. {A} sits h1 below the deck bottom (it is the COM), and the wheel center is h2 below the deck bottom, so the y offset of the wheel relative to {A} should be `h1 - h2`, which is negative when h2 > h1. Confirm with a plot.
- Tail frames, at the tips of the tail and nose:
  - Intent: start at {A}, go to the bend point at the end of the flat deck, rotate by the kick angle, then go along the tail a distance l3.
  - From the notes: `g_AT1 = T(-l2, h1) · R(theta_T) · T(-l3, 0)`. The notes write the factors in a different order and the translation labels are hard to read, so **VERIFY** that {T1} lands at the upper-left tip of the tail.
  - `g_AT2` is the mirror image (nose, upper right): `T(+l2, h1) · R(-theta_T) · T(+l3, 0)`. **VERIFY** the signs. (Subagent 0 confirmed both tips land correctly with `theta_T < 0`.)
- `g_sX = g_sA · g_AX` for any board frame X.

### Center of mass (in the deck-attached frame {A'}, used to locate {A})

```
M_flat = M_B * l2/(l2+l3)      M_tail = M_B * l3/(l3+l2)
h_b    = [M_tail*((l3/2)*sin(-theta_T) + w/2) + M_flat*(w/2)] / M_B   # tail centroid height; theta_T < 0
ybar   = [M_B*h_b - 2*M_T*(h2/2) - 2*M_w*h2] / (M_B + 2*M_T + 2*M_w)
xbar   = 0       (by symmetry)
h1     = -ybar   # ybar is measured up from the deck bottom and is negative (COM below the deck)
```
**Resolved** (Subagent 0 run, 2026-12-09):
- Two trucks and two wheels (`2*M_T`, `2*M_w`). The notes counted one of each.
- `h1 = -ybar`. Taken literally, `h1 = ybar` from the notes is negative.
- The tail term in `h_b` uses the tail centroid height `(l3/2)*sin(-theta_T) + w/2`. The notes used the tip height `l3*sin(theta_T)`.
- `theta_T < 0`, so that the tails kick up under the §3 transforms.

## 4. Mass and inertia

Total board mass: `M_tot = M_B + 2*M_T + 2*M_w`.

Planar rotational inertia about {A}, from the parallel-axis theorem (`I' = I + m r^2`), summed over the parts:

- Flat deck: `M_flat*(4*l2**2 + w**2)/12 + M_flat*(h1 + w/2)**2`
- Each tail (×2): `(M_tail/2)*(l3**2 + w**2)/12 + (M_tail/2)*[(l2 + (l3/2)*cos(theta_T))**2 + (h1 + w/2 + (l3/2)*sin(-theta_T))**2]` (`M_tail` is the mass of **both** tails together, so each tail is `M_tail/2`)
- Each truck (×2): `M_T*(2*h2**2)/12 + M_T*[l1**2 + (h1 - h2/2)**2]`
- Each wheel (×2): disk inertia `+ M_w*[l1**2 + (h1 - h2)**2]`
  - **VERIFY**: the notes give `M_w*pi*d**4/64`, which is an *area* moment, not a mass moment. The mass moment of a disk of diameter d is `M_w*d**2/8`. Use the latter unless the student says otherwise.
  - **VERIFY**: the sign conventions for h1 (deck bottom above {A}) in these offsets are the notes' own. Check that they match the frame geometry in §3.

Board spatial inertia matrix (6×6): `G_B = diag(M_tot, M_tot, M_tot, I_xx, I_yy, I_zz)`. Only `I_zz` matters in the plane; give the others any positive placeholder value.

## 5. Energies and Lagrangian

- Board body twist: `V_b = unhat( inv(g_sA) · d/dt(g_sA) )`, so `KE_board = 1/2 · V_bᵀ G_B V_b`
- Foot: `KE_foot = 1/2 · M_foot · (xdot_B**2 + ydot_B**2)`
- `PE = M_tot*g*y_A + M_foot*g*y_B`
- `L = KE - PE`
- Hamiltonian (energy): `H = KE + PE`

## 6. External force (foot 1)

- Force at {T1}, pointing straight down in the **world** frame, with magnitude `F(t) ≥ 0`.
- The notes write `F_sT1 = [0, -F(t), 0]` and `F_ext = ∂/∂q (V_sT1^b · F_sT1)`, with `V_sT1^b = unhat(inv(g_sT1) · ġ_sT1)`.
  - **VERIFY / FIX**: the generalized force from a body wrench is `F_q = (∂V^b/∂q̇)ᵀ · F^b`, so the derivative is taken with respect to **q̇**, not q. The wrench must also be a 6-vector `[f_x, f_y, f_z, τ_x, τ_y, τ_z]` expressed in the **{T1} body frame**. Rotate the world-frame force `[0, -F, 0]` into {T1} with `R_sT1ᵀ` before taking the dot product.
- Foot 2 has no applied force apart from gravity, which is already in PE.
- `F(t)` is defined by Subagent 0 (§ param.csv). It must go to zero after a finite time `t_push`.

## 7. Equations of motion

`d/dt(∂L/∂q̇) − ∂L/∂q = F_ext`. Solve symbolically for `q̈`.

The board is in free flight between impacts, so **no persistent holonomic constraint** applies. A λ is only needed if a sample-code template expects one. Otherwise solve for the 5 accelerations alone.

## 8. Impact conditions (16 cases)

Every φ is the **y-coordinate of a contact point**. It is in the world frame for ground contacts and in a board frame for foot–board contacts. An impact happens when φ crosses its threshold, moving toward contact.

Contact points in the local frame (homogeneous 4-vectors):
```
Wheel diamond (frame w_i):  r1 = [0, -d/2, 0, 1]  (bottom)
                            r2 = [-d/2, 0, 0, 1] (left)   r3 = [d/2, 0, 0, 1] (right)
Tail (frame T1):            r4 = [l3, 0, 0, 1]   r5 = [0, 0, 0, 1]
                            r6 = [0, w, 0, 1]   (tip top, in T1)
                            r7 = [0, w, 0, 1]   (tip top, in T2)
Foot (frame B):             r8 = [ w_f/2, -h_f/2, 0, 1]   r9 = [-w_f/2, -h_f/2, 0, 1]
```
Let `ey = [0,1,0,0]`.

| # | Contact | Condition |
|---|---|---|
| φ1 | rear wheel, left corner vs ground | `ey · g_sw1 · r2 = 0` |
| φ2 | rear wheel, bottom corner vs ground | `ey · g_sw1 · r1 = 0` |
| φ3 | front wheel, right corner vs ground | `ey · g_sw2 · r3 = 0` |
| φ4 | front wheel, bottom corner vs ground | `ey · g_sw2 · r1 = 0` |
| φ5–φ7 | tail points r4, r5, r6 vs ground | `ey · g_sT1 · r_k = 0` |
| φ8–φ10 | nose points (−r4 mirrored, r5, r7) vs ground | `ey · g_sT2 · r_k = 0` |
| φ11–φ12 | foot corners r9, r8 vs deck top | `ey · g_AB · r_k = h1 + w`, active only while `-l2 - w_f/2 < x_AB < l2 + w_f/2` |
| φ13–φ14 | foot corners r8, r9 vs tail top | `ey · g_T1B · r_k = w`, active only while `0 < x_T1B < l3` |
| φ15–φ16 | foot corners r8, r9 vs nose top | `ey · g_T2B · r_k = w`, active only while `-l3 < x_T2B < 0` |

Here `g_AB = inv(g_sA)·g_sB` and `x_AB = [1,0,0,0]·g_AB·[0,0,0,1]ᵀ` (the same pattern applies for T1 and T2).

**VERIFY**: the notes write "h1 + w_B" for the deck-top height. This should be the deck top relative to {A}, which is `h1 + w`. Also check the mirrored nose points, since the notes use `-r4` for the nose tip.

Write each φ as `phi_i(q) - threshold` so that contact happens at 0.

### Impact update laws (for the active φ_i)

**Elastic: ground contacts φ1–φ10.**
```
∂L/∂q̇ |_{τ+} − ∂L/∂q̇ |_{τ−} = λ · ∂φ_i/∂q
[∂L/∂q̇ · q̇ − L(q, q̇)]_{τ+} − [ … ]_{τ−} = 0        (H conserved: elastic)
```
These are 6 equations in 6 unknowns (`q̇⁺` with 5 entries, and λ). Discard the trivial solution `q̇⁺ = q̇⁻`. Closed form, with `M` the mass matrix and `J = ∂φ_i/∂q`:
`q̇⁺ = q̇⁻ − 2 (J q̇⁻)/(J M⁻¹ Jᵀ) · M⁻¹ Jᵀ`.

**Plastic: foot–board contacts φ11–φ16 (foot corners r8, r9).**
```
p |_{τ−}^{τ+} = λ · ∂φ_i/∂q          (p = ∂L/∂q̇)
Dφ_i(q(τ)) · q̇(τ+) = 0               (no relative normal velocity after impact)
```
These are 6 linear equations in 6 unknowns, with a unique solution and no trivial branch. Closed form:
`q̇⁺ = q̇⁻ − (J q̇⁻)/(J M⁻¹ Jᵀ) · M⁻¹ Jᵀ`.
This is the elastic formula with the factor 2 replaced by 1. The energy lost is `(J q̇⁻)² / (2 J M⁻¹ Jᵀ) ≥ 0`.

After a plastic impact the foot rests on the surface, and gravity pushes it back in on the next steps. A plastic contact may therefore **re-trigger without separating first**: apply the plastic update again whenever `φ_i ≤ 0` inside its range with `J q̇ < 0`. This approximates resting or sliding contact (frictionless, so the foot can slide along the deck). The contact ends naturally when the board moves away or the foot leaves the active range. Elastic ground contacts keep the rule that they must separate before they can re-trigger.

## 9. File contracts (do not change without updating every task file)

### `param.csv`, written by Subagent 0
Two columns with header `name,value`, one row per scalar. It must include every name in §2 plus:
```
b                                  # deck width, documentation only (sets the masses)
F_peak, t_push, F_shape            # F_shape: 0 = half-sine pulse, 1 = constant (rectangular) pulse
t0, tf, dt
x_A0, y_A0, theta_A0, x_B0, y_B0
xdot_A0, ydot_A0, thetadot_A0, xdot_B0, ydot_B0
```
Use SI units (m, kg, s, N, rad).

### `traj.csv`, written by Subagent A
Header row:
```
t,x_A,y_A,theta_A,x_B,y_B,xdot_A,ydot_A,thetadot_A,xdot_B,ydot_B,F,impact_id
```
- `F` is the foot-1 force applied at that time step.
- `impact_id` is 0 when there is no impact on that step and 1–16 when an impact update was applied on that step.

### `notes/param_notes.md`, written by Subagent 0
A short table of the values, plus the free-flight estimates of the tail-strike time and the foot-landing time. Under 40 lines. Read by Subagent A.

### `notes/model_notes.md`, written by Subagent A
Under 20 lines:
- the **Run status** (`COMPLETE`, or `TIMED OUT at t = …` under the 300 s simulation wall-time limit) and the wall time
- whether the first ground impact was a tail point
- the impact list
- any model change, with the reason

Read by Subagents B and C, who cannot see `skate.ipynb`.

## 10. Execution order

```
Subagent 0  →  Subagent A  →  { Subagent B , Subagent C }   (B and C run in parallel)
```

## 11. Scenario and output style (2026-12-10 revision)

**Scenario.**
- The board starts **in the air**, with the lowest wheel about 5–15 cm up.
- The deck is slightly narrower (`b ≈ 0.18 m`, `M_B` scaled down).
- Foot 1's push is tuned so that the **tail hits the ground first** (the pop). Subagent 0 checks this with a free-flight integration.
- Foot 2 starts 0.2–0.5 m above the deck and lands on the board **after** the pop.

**Energy-balance revision (2026-12-10).** Foot–board impacts are plastic. The parameters are chosen so that:
- the push ends before the tail strikes
- foot 2 starts moving up and forward (`xdot_B0 > 0`, `ydot_B0 > 0`)
- the foot hits the board while the board is airborne
- the plastic loss at that impact cancels the push's work (`abs(W − E_loss) ≤ 0.1·W`), so the board ends with about its starting energy

**Ollie revision (2026-12-10).**
- Foot 2 starts low on the deck, moving up and forward.
- After the tail strike (after the push), the board is airborne and steeply nose-up (`pi/4 < theta_A < pi/2`) when the foot makes contact.
- The foot slides at least 0.1 m up the deck toward the nose, which rotates the board nose-down (`thetadot_A < 0`, `theta_A < pi/4` at the next ground contact).
- Energy balance `abs(W − E_loss) ≤ 0.1·W` is now a soft target.
- Animation: `speed=0.25`, `fps=60`.

**Output style.**
- The briefs ask for short, plain code and keep the plots, but drop the extra self-checks:
  - no drop test
  - no symbolic-vs-closed-form comparison
  - no EL residual
  - no per-impact energy printouts in A
- A uses the closed-form impact updates directly: elastic for the ground, plastic for the foot on the board (§8).
- B validates energy numerically, with the work computed as `∫F d(−y_T1)`.
- C's animation draws only the board, foot, ground and push arrow: no impact flashes or labels.
- Notebooks run headless with `python3 run_nb.py <notebook>`, because nbconvert is not installed.

## 12. Elephant / goldfish structure

The orchestrator (elephant) holds this spec and the run history. Each subagent (goldfish) starts cold with only its brief and its input files, and passes state on only through output files.

| Brief | Spec sections inlined | Reads | Writes |
|---|---|---|---|
| `01_subagent_0_parameters.md` | §1, §2, §3, §4, §6 (forcing), §8 (φ, no impact laws), §9 param.csv | none | `param.csv`, `notes/param_notes.md` |
| `02_subagent_A_simulate.md` | §1–§8 in full, §9 | `param.csv`, `notes/param_notes.md`, `skate.ipynb` sample | `skate.ipynb`, `traj.csv`, `notes/model_notes.md` |
| `03_subagent_B_validate.md` | §1–§6, §8 ground φ1–φ10 only, §9 traj.csv | `param.csv`, `traj.csv`, `notes/model_notes.md` (not `skate.ipynb`) | `validate.ipynb`, `plots/validate_*.png` |
| `04_subagent_C_animate.md` | §1, §2, §3, §8 contact points and impact ids, §9 traj.csv | `param.csv`, `traj.csv`, `notes/model_notes.md`, `animate.ipynb` sample | `animate.ipynb`, `plots/*` |

All earlier VERIFY items are now resolved and written into the briefs:
- two trucks and two wheels in the COM; `h1 = -ybar`; tail centroid height in `h_b`; `M_tail/2` per tail in `I_zz`; wheel inertia `M_w*d**2/8`
- wheel y-offset `h1 - h2`
- `theta_T < 0`, with the tail and nose transforms as written
- `F_ext = J_T1ᵀ[0, −F]`
- deck-top threshold `h1 + w`; tail and nose tops at `w` in their own frames, with r6/r7 = `[0, w]` and the ranges above
