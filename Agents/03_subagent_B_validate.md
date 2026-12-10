# Subagent B: Independent Validation (`validate.ipynb`)

This brief is self-contained. You do not need any other file in `Agents/`.

## Purpose
Check the simulation in `traj.csv` **independently**. Rebuild the energy expressions yourself from the model below. Do **not** open or copy code from `skate.ipynb`. The point is that this check doesn't grade its own work.

## Inputs
- This brief: the model you need is below.
- `param.csv`: all parameter values, loaded by name.
- `traj.csv`: the simulated trajectory (format below).
- `notes/model_notes.md`: the simulation author's final decisions on uncertain geometry (frame transforms, sign of `theta_T`, inertia convention). Where it differs from this brief, **use `notes/model_notes.md`** so you evaluate the same model that was simulated, and list each difference in your verdict cell. This file holds decisions only, never code; reading it does not break independence. Check its **Run status** line first. If the simulation timed out, `traj.csv` ends before `tf`: validate what is there, and state in the verdict that the run is incomplete.

## Project context
ME 314 final project: a planar (x–y) simulation of a skateboard **pop and slide**.
- **Board**: a rigid body made up of a flat deck, two angled tails (tail and nose), two trucks and two wheels (disks for inertia, diamonds for contact).
- **Foot 1**: not a body. It is a time-varying downward force `F(t)` applied at the tail tip frame {T1}, active only on `[0, t_push]`.
- **Foot 2**: a rigid rectangular block of mass `M_foot`, translation only. It hits the top of the board (the "slide").
- Gravity `g` points in −y. The ground is y = 0 in the world frame {s}. Every impact is **elastic**, so total energy changes only through the work done by foot 1.
- Configuration: `q = [x_A, y_A, theta_A, x_B, y_B]`. `x_A, y_A, theta_A` is the pose of board frame {A} (the board COM) in {s}; `x_B, y_B` is the center of the foot block.

## Model

### Parameters (names as in `param.csv`)
| Name | Meaning |
|---|---|
| `w` | deck thickness |
| `l1` | horizontal distance from {A} to each wheel/truck center |
| `l2` | half-length of the flat deck |
| `l3` | length of each angled tail |
| `h2` | truck height (deck bottom to wheel center) |
| `d` | wheel diamond width (corner to corner) |
| `theta_T` | tail/nose kick angle relative to the deck |
| `M_B`, `M_T`, `M_w` | deck mass, mass of one truck, mass of one wheel |
| `M_foot` | mass of foot 2 |
| `h_f`, `w_f` | height and width of the foot block |
| `g` | gravity |
| `F_peak, t_push, F_shape` | forcing (see below) |
| `t0, tf, dt` | timing |

`param.csv` may contain extra rows; ignore any you don't need. `h1` is derived (below).

### Frames (planar SE(3), 4×4)
`T(x,y)` is a pure translation, `R(θ)` a rotation about z.
- `g_sA = T(x_A, y_A) · R(theta_A)`, `g_sB = T(x_B, y_B)`
- Wheel centers: `g_Aw1 = T(-l1, h1 - h2)` (rear), `g_Aw2 = T(+l1, h1 - h2)` (front)
- Tail tip: `g_AT1 = T(-l2, h1) · R(theta_T) · T(-l3, 0)`. Nose tip: `g_AT2 = T(+l2, h1) · R(-theta_T) · T(+l3, 0)`
- `g_sX = g_sA · g_AX`

### Center of mass (gives h1)
```
M_flat = M_B * l2/(l2+l3)      M_tail = M_B * l3/(l3+l2)
h_b    = [M_tail*((l3/2)*sin(-theta_T) + w/2) + M_flat*(w/2)] / M_B   # tail centroid height; theta_T < 0
ybar   = [M_B*h_b - 2*M_T*(h2/2) - 2*M_w*h2] / (M_B + 2*M_T + 2*M_w)
h1     = -ybar   # ybar is measured up from the deck bottom and is negative (COM below the deck)
```

### Mass and inertia
`M_tot = M_B + 2*M_T + 2*M_w`. `I_zz` about {A} is the sum of:
- Flat deck: `M_flat*(4*l2**2 + w**2)/12 + M_flat*(h1 + w/2)**2`
- Each tail (×2): `(M_tail/2)*(l3**2 + w**2)/12 + (M_tail/2)*[(l2 + (l3/2)*cos(theta_T))**2 + (h1 + w/2 + (l3/2)*sin(-theta_T))**2]` (`M_tail` is the mass of **both** tails together, so each tail is `M_tail/2`)
- Each truck (×2): `M_T*(2*h2**2)/12 + M_T*[l1**2 + (h1 - h2/2)**2]`
- Each wheel (×2): `M_w*d**2/8 + M_w*[l1**2 + (h1 - h2)**2]`

`G_B = diag(M_tot, M_tot, M_tot, I_xx, I_yy, I_zz)`; `I_xx, I_yy` are arbitrary positive placeholders (they do not affect planar motion).

### Energies and Lagrangian
- `V_b = unhat( inv(g_sA) · d/dt(g_sA) )`, `KE_board = 1/2 · V_bᵀ G_B V_b`
- `KE_foot = 1/2 · M_foot · (xdot_B**2 + ydot_B**2)`
- `PE = M_tot*g*y_A + M_foot*g*y_B` (split as board `M_tot*g*y_A` and foot `M_foot*g*y_B`)
- `L = KE − PE`

### External force (foot 1)
- Straight down in the world frame at {T1}, magnitude `F(t)`: if `F_shape = 0`, `F(t) = F_peak*sin(pi*t/t_push)` on `[0, t_push]`; if `F_shape = 1`, `F(t) = F_peak` on `[0, t_push]`; 0 afterward. (`traj.csv` also records the `F` that was applied; check the two agree.)
- Generalized force: `F_ext = (∂V^b_T1/∂q̇)ᵀ · F^b_T1`, with `V^b_T1 = unhat(inv(g_sT1) · ġ_sT1)` and the body wrench `F^b_T1 = [R_sT1ᵀ·[0, -F, 0], 0, 0, 0]` (6-vector `[f, τ]` in {T1}).
- Power delivered: `P = F_ext · q̇`.

### Ground contact functions (for the penetration check)
Contact points in local frames (homogeneous), `ey = [0,1,0,0]`:
```
Wheel diamond (frame w_i):  r1 = [0, -d/2, 0, 1] (bottom)  r2 = [-d/2, 0, 0, 1] (left)  r3 = [d/2, 0, 0, 1] (right)
Tail (frame T1):            r4 = [l3, 0, 0, 1]   r5 = [0, 0, 0, 1]
                            r6 = [-w*sin(theta_T), w*cos(theta_T), 0, 1]
                            r7 = [ w*sin(theta_T), w*cos(theta_T), 0, 1]
```
| # | φ (height above ground) |
|---|---|
| φ1 | `ey · g_sw1 · r2` (rear wheel left corner) |
| φ2 | `ey · g_sw1 · r1` (rear wheel bottom) |
| φ3 | `ey · g_sw2 · r3` (front wheel right corner) |
| φ4 | `ey · g_sw2 · r1` (front wheel bottom) |
| φ5–φ7 | `ey · g_sT1 · r_k` for r4, r5, r6 (tail) |
| φ8–φ10 | `ey · g_sT2 · r_k` for −r4 (mirrored), r5, r7 (nose) |

`impact_id` 11–16 in `traj.csv` are foot–board impacts (foot 2 hitting the deck top, tail top or nose top); 1–10 are the ground contacts above.

## Input contract: `traj.csv`
```
t,x_A,y_A,theta_A,x_B,y_B,xdot_A,ydot_A,thetadot_A,xdot_B,ydot_B,F,impact_id
```
`F` is the foot-1 force at that step. `impact_id` is 0 with no impact, 1–16 when an impact update was applied on that step.

## Tasks

1. **Symbolic Lagrangian.** Define `q`, `qdot`, `g_sA`, `G_B` (with `M_tot`, `I_zz`, `h1` as above), the board body twist, KE_board, KE_foot, PE and `L = KE − PE`.
2. **Symbolic Euler–Lagrange equations.** Derive `d/dt(∂L/∂q̇) − ∂L/∂q`. You don't need to solve them, only to evaluate residuals (step 6).
3. **Hamiltonian.** `H = (∂L/∂q̇)·q̇ − L`. Confirm symbolically that `H − (KE + PE)` simplifies to 0.
4. **Lambdify** `KE(q, qdot)`, `PE(q, qdot)` and `H(q, qdot)`, and separate board and foot energy terms.
5. **Load `traj.csv`** and evaluate all the energy functions along the trajectory.
6. **Plots.** Save each to `plots/validate_*.png`.
   - `KE`, `PE` and `H` versus time on one axis, with vertical lines at impact times (`impact_id ≠ 0`) and shading over `[0, t_push]`.
   - **Work–energy check:** compute `P(t) = F_ext(q, t)·q̇` and its integral `W(t)`. Plot `H(t) − H(0) − W(t)`, which should stay close to 0 for the **whole** run, including the push. This is the main validation.
   - `H` after the push only (`t > t_push`): it should be flat. Report `max|H − H_mean| / H_mean`.
   - Energy jump at each impact: `H(t_k⁺) − H(t_k⁻)` as a bar chart, labeled with impact_id. These should be about 0 (elastic).
   - Board-only and foot-only energies over time. Energy should move between them at the foot–board impacts (11–16) while the total stays constant.
   - Optional: the EL residual. Finite-difference `q̇` to get `q̈`, then plot the norm of `EL(q, q̇, q̈) − F_ext`. Expect spikes at impacts and small values elsewhere.
7. **Verdict.** End the notebook with a markdown cell containing a PASS/FAIL table:
   - Energy drift after the push is below 1% (or a tolerance you justify from `dt`)
   - Work–energy residual is below 1% of the peak `H`
   - Every impact energy jump is below 1e-3 relative
   - No contact point penetrates the ground: evaluate φ1–φ10 along the trajectory and report the minimum, which should be ≥ about −1e-4 m.

   If anything fails, state which quantity failed, when, and the likely cause (step size, missed impact, wrong F_ext frame, mismatch with `notes/model_notes.md`, etc.).

## Deliverables
- `validate.ipynb`, which runs top to bottom without errors
- `plots/validate_*.png`
- The PASS/FAIL summary cell

## Do not
- Open or copy from `skate.ipynb`.
- Change `param.csv`, `traj.csv`, `notes/model_notes.md` or `skate.ipynb`.
