# Subagent A: Dynamics and Simulation (`skate.ipynb`)

This brief is self-contained. You do not need any other file in `Agents/`.

## Inputs
- This brief: the full model you implement is below.
- `param.csv` (written by Subagent 0). Load all values from it by name and hard-code nothing.
- `notes/param_notes.md` (also from Subagent 0): read it for any geometry sign decision already made, such as the sign of `theta_T`.
- **The existing sample code in `skate.ipynb`.** Read it before writing anything. Reuse its helper functions, simulation/integrator pattern and style where they exist, and keep its structure. Add cells rather than deleting the sample code, unless it conflicts.

## Project context
ME 314 final project: a planar (x–y) simulation of a skateboard **pop and slide**.
- **Board**: a rigid body made up of a flat deck, two angled tails (tail and nose), two trucks and two wheels. Each wheel is a **diamond** for contact purposes and a **disk** for inertia.
- **Foot 1**: not a body. It is a time-varying downward force `F(t)` applied at the tail tip frame {T1} (the "pop").
- **Foot 2**: a rigid rectangular block of mass `M_foot`, translation only (no rotation). It moves with an initial velocity and hits the top of the board (stands in for the "slide").
- Gravity `g` points in −y. The ground is the line y = 0 in the world frame {s}. Every impact is **elastic**.
- Configuration: `q = [x_A, y_A, theta_A, x_B, y_B]` (5 DOF). `x_A, y_A, theta_A` is the pose of board frame {A} (the board COM) in {s}; `x_B, y_B` is the center of the foot block in {s}.

Some items come from handwritten notes. Where this brief says **VERIFY**, check numerically (plot the frames) before relying on it, and record your decision in a markdown cell **and** in `notes/model_notes.md` (see Outputs). Later agents cannot see your notebook; `notes/model_notes.md` is how they learn what you decided.

## Model

### Parameters (names as in `param.csv`)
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
| `F_peak, t_push, F_shape` | forcing (see below) |
| `t0, tf, dt` | timing |
| `x_A0 … ydot_B0` | initial conditions for q and q̇ |

`param.csv` may contain extra rows (e.g. `F_peak_max`, `v_foot_max`); ignore them. `h1` is **derived** (below).

### Frames (planar SE(3), 4×4)
`T(x,y)` is a pure translation, `R(θ)` a rotation about z.
- `g_sA = T(x_A, y_A) · R(theta_A)`. {A} is the board COM, with the deck centered over it.
- `g_sB = T(x_B, y_B)`. {B} is the center of the foot block.
- Wheel centers: `g_Aw1 = T(-l1, h1 - h2)` (rear), `g_Aw2 = T(+l1, h1 - h2)` (front).
  - **VERIFY** the sign of the y offset. {A} sits h1 below the deck bottom and the wheel center is h2 below the deck bottom, so the offset should be `h1 - h2` (negative when h2 > h1). Confirm with a plot.
- Tail tips:
  - Intent: start at {A}, go to the bend point at the end of the flat deck, rotate by the kick angle, then go along the tail a distance l3.
  - `g_AT1 = T(-l2, h1) · R(theta_T) · T(-l3, 0)` (tail, upper left). **VERIFY** that {T1} lands at the upper-left tip; the notes' factor order and labels are uncertain.
  - `g_AT2 = T(+l2, h1) · R(-theta_T) · T(+l3, 0)` (nose, upper right, mirror image). **VERIFY** the signs.
- `g_sX = g_sA · g_AX` for any board frame X.

### Center of mass (gives h1)
```
M_flat = M_B * l2/(l2+l3)      M_tail = M_B * l3/(l3+l2)
h_b    = [M_tail*((l3/2)*sin(-theta_T) + w/2) + M_flat*(w/2)] / M_B   # tail centroid height; theta_T < 0
ybar   = [M_B*h_b - 2*M_T*(h2/2) - 2*M_w*h2] / (M_B + 2*M_T + 2*M_w)
h1     = -ybar   # ybar is measured up from the deck bottom and is negative (COM below the deck); xbar = 0 by symmetry
```
The notes counted one truck and one wheel; this project uses two of each, consistent with the inertia below.

### Mass and inertia
`M_tot = M_B + 2*M_T + 2*M_w`. `I_zz` about {A} (parallel-axis, `I' = I + m r^2`) is the sum of:
- Flat deck: `M_flat*(4*l2**2 + w**2)/12 + M_flat*(h1 + w/2)**2`
- Each tail (×2): `(M_tail/2)*(l3**2 + w**2)/12 + (M_tail/2)*[(l2 + (l3/2)*cos(theta_T))**2 + (h1 + w/2 + (l3/2)*sin(-theta_T))**2]` (`M_tail` is the mass of **both** tails together, so each tail is `M_tail/2`)
- Each truck (×2): `M_T*(2*h2**2)/12 + M_T*[l1**2 + (h1 - h2/2)**2]`
- Each wheel (×2): `M_w*d**2/8 + M_w*[l1**2 + (h1 - h2)**2]` (mass moment of a disk; the notes' `M_w*pi*d**4/64` is an area moment and is not used)
- `h1 > 0` is the height of the deck bottom above {A}, matching the frames. `theta_T < 0` in `param.csv`; `sin(-theta_T)` is the positive kick height.

`G_B = diag(M_tot, M_tot, M_tot, I_xx, I_yy, I_zz)`. Only `I_zz` matters in the plane; give `I_xx, I_yy` any positive placeholder.

### Energies and Lagrangian
- Board body twist `V_b = unhat( inv(g_sA) · d/dt(g_sA) )`, `KE_board = 1/2 · V_bᵀ G_B V_b`
- `KE_foot = 1/2 · M_foot · (xdot_B**2 + ydot_B**2)`
- `PE = M_tot*g*y_A + M_foot*g*y_B`
- `L = KE - PE`, `H = KE + PE`

### External force (foot 1)
- A force at {T1}, straight down in the **world** frame, magnitude `F(t) ≥ 0`.
- `F(t)` from `param.csv`: if `F_shape = 0`, `F(t) = F_peak*sin(pi*t/t_push)` for `0 ≤ t ≤ t_push`; if `F_shape = 1`, `F(t) = F_peak` for `0 ≤ t ≤ t_push`; 0 for `t > t_push`.
- Generalized force: `F_ext = (∂V^b_T1/∂q̇)ᵀ · F^b_T1`, with `V^b_T1 = unhat(inv(g_sT1) · ġ_sT1)`. The wrench is a 6-vector `[f_x, f_y, f_z, τ_x, τ_y, τ_z]` in the **{T1} body frame**: rotate the world force `[0, -F, 0]` into {T1} with `R_sT1ᵀ`. (The notes wrote `∂/∂q` and a world-frame force; both are corrected here.)
- Foot 2 has no applied force besides gravity, which is already in PE.

### Equations of motion
`d/dt(∂L/∂q̇) − ∂L/∂q = F_ext`; solve for `q̈`. The board is in free flight between impacts, so there is **no persistent holonomic constraint**. Only add λ if the sample code's template expects one.

### Contact functions φ (16 cases)
Each φ is the y-coordinate of a contact point minus its threshold: world frame for ground contacts, a board frame for foot–board contacts. Contact is at 0; impact happens when φ crosses 0 moving toward contact.

Contact points in local frames (homogeneous 4-vectors), `ey = [0,1,0,0]`:
```
Wheel diamond (frame w_i):  r1 = [0, -d/2, 0, 1] (bottom)  r2 = [-d/2, 0, 0, 1] (left)  r3 = [d/2, 0, 0, 1] (right)
Tail (frame T1):            r4 = [l3, 0, 0, 1]   r5 = [0, 0, 0, 1]
                            r6 = [-w*sin(theta_T), w*cos(theta_T), 0, 1]
                            r7 = [ w*sin(theta_T), w*cos(theta_T), 0, 1]
Foot (frame B):             r8 = [ w_f/2, -h_f/2, 0, 1]   r9 = [-w_f/2, -h_f/2, 0, 1]
```
| # | Contact | φ (= 0 at contact) |
|---|---|---|
| φ1 | rear wheel left corner vs ground | `ey · g_sw1 · r2` |
| φ2 | rear wheel bottom vs ground | `ey · g_sw1 · r1` |
| φ3 | front wheel right corner vs ground | `ey · g_sw2 · r3` |
| φ4 | front wheel bottom vs ground | `ey · g_sw2 · r1` |
| φ5–φ7 | tail points r4, r5, r6 vs ground | `ey · g_sT1 · r_k` |
| φ8–φ10 | nose points (−r4 mirrored, r5, r7) vs ground | `ey · g_sT2 · r_k` |
| φ11–φ12 | foot corners r9, r8 vs deck top | `ey · g_AB · r_k − (h1 + w)`, active only while `-l2 - w_f/2 < x_AB < l2 + w_f/2` |
| φ13–φ14 | foot corners r8, r9 vs tail top | `ey · g_T1B · r_k − w`, active only while `-w*sin(theta_T) < x_T1B < l3 - w*sin(theta_T)` |
| φ15–φ16 | foot corners r8, r9 vs nose top | `ey · g_T2B · r_k − w`, active only while `-l3 + w*sin(theta_T) < x_T2B < w*sin(theta_T)` |

`g_AB = inv(g_sA)·g_sB`, `x_AB = [1,0,0,0]·g_AB·[0,0,0,1]ᵀ` (same pattern for T1 and T2). The deck-top threshold is `h1 + w` (the notes wrote "h1 + w_B"). **VERIFY** the mirrored nose points (the notes use `-r4` for the nose tip).

### Impact update laws (for the active φ_i)
```
∂L/∂q̇ |_{τ+} − ∂L/∂q̇ |_{τ−} = λ · ∂φ_i/∂q
[∂L/∂q̇ · q̇ − L(q, q̇)]_{τ+} − [ … ]_{τ−} = 0        (H conserved: elastic)
```
6 equations in 6 unknowns (`q̇⁺`, 5 entries, and λ). Discard the trivial solution `q̇⁺ = q̇⁻`.

## Notebook structure
Follow these sections in order, each starting with a markdown header cell.

### 1. Setup
- Import `sympy as sym`, `numpy as np`, `pandas`, `matplotlib`.
- Load `param.csv` into a dict, and into a sympy substitution dict.
- Define the time symbol `t` and the configuration functions `x_A(t), y_A(t), theta_A(t), x_B(t), y_B(t)`. Build `q`, `qdot` and `qddot` as sympy Matrices.

### 2. Helper functions
- `hat(V)` / `unhat(Vhat)`: 6-vector twist ↔ 4×4 se(3) matrix
- `SE3_inv(g)`: closed-form inverse `[[Rᵀ, -Rᵀp],[0,1]]`
- `T(x, y)` and `R(theta)` builders for planar SE(3)

### 3. Lagrangian
- Build `g_sA`, `g_sB`, and all board sub-frames (`g_Aw1`, `g_Aw2`, `g_AT1`, `g_AT2`) as in **Frames**. Compute `h1`.
- **Geometry check:** substitute the param values and the initial condition, then plot the frame origins and contact points r1–r9. Confirm the tail tip, wheel positions and deck top look right. If any VERIFY transform looks wrong, fix it here and record the change.
- Compute `M_tot` and `I_zz` and build `G_B`.
- Body twist `V_b = unhat(SE3_inv(g_sA) @ g_sA.diff(t))`, then KE, PE and `L`. Simplify.

### 4. External forces and constraints
- `F_ext` as in **External force**. Keep `F` as a sympy symbol so it can be evaluated numerically at each step.
- Define all 16 `phi_i(q)` as sympy expressions written as `expr - threshold`, and the active-range checks for φ11–φ16 as separate expressions.
- Lambdify every φ and every range check with arguments `[q]`.

### 5. Euler–Lagrange equations
- `EL = (L.diff(qdot)).diff(t) - L.diff(q) - F_ext`, set equal to zero.
- Solve for `qddot` with `sym.solve`. Simplify first, and substitute numeric parameters **before** solving if it is slow.
- Lambdify the accelerations as `qddot_func(q, qdot, F)`.

### 6. Impact updates (one per φ_i, i = 1…16)
- Replace `q̇` with dummy symbols `qdot_minus` and `qdot_plus`.
- Create `phi_func`, a function to check φ.
- Compute `dLdqdot`, `H = dLdqdot·q̇ − L`, and `dphi_i/dq`.
- Impose the impact update laws above.
- Solving all 16 symbolically may be slow. Two acceptable approaches:
  1. Solve symbolically once per φ, keep the solution where `λ ≠ 0`, and lambdify it.
  2. **(Preferred for speed)** The momentum equation is linear in `q̇⁺` and the energy equation is quadratic, so use the closed-form elastic reflection: with mass matrix `M(q)` and `J = ∂φ/∂q`, `q̇⁺ = q̇⁻ − 2 · (J q̇⁻)/(J M⁻¹ Jᵀ) · M⁻¹ Jᵀ`. Show the equivalence in a markdown cell and check it against approach 1 for at least one φ.
- Wrap the result as `impact_update(q, qdot_minus, i)`, returning `q̇⁺` (use `np.linalg.solve` where a linear solve is needed).

### 7. Simulation
- `dyn(s, t)`: input `s = [q, qdot]`, output `[qdot, qddot]`, with `F(t)` from **External force**.
- RK4 with step `dt` from params. Use the sample code's `simulate` if it has one, modified for impacts.
- **Impact detection** at every step, for i = 1…16:
  - φ_i changed sign from positive to ≤ 0 (for φ11–16, only while the range check is true), **and**
  - the contact is approaching: `J_i · q̇ < 0`.
  - Then locate the crossing (bisect within the step, or at least step back to the pre-impact state), apply `impact_update`, record `impact_id = i`, and continue.
  - If several φ trigger on the same step, handle the earliest crossing first and re-check. Log a warning if two cross at the same time (the design avoids simultaneous impacts).
  - Guard against chattering: after an impact on φ_i, require φ_i to separate before it can trigger again.
- Run from `t0` to `tf`, under the runtime budget below.

### Runtime budget (applies to sections 3–7)
Symbolic solving and a fine-`dt` simulation with 16 impact checks per step can both run for a long time. Track wall-clock time and stop instead of hanging.

- **Limits**, defined as constants in the Setup cell:
  - `MAX_SIM_WALL_TIME = 300` s (5 min) for the simulation loop in section 7.
  - `MAX_SYMBOLIC_WALL_TIME = 120` s for any single symbolic step (`sym.solve`, `sym.simplify`, the impact solves in section 6).
- **Simulation loop:**
  - Record `time.perf_counter()` before the loop. Every 10% of simulated time, print the simulated time, the elapsed wall time and the projected total (`elapsed / fraction_done`).
  - If the projected total exceeds `MAX_SIM_WALL_TIME` after the first 10%, print a warning straight away; don't wait for the limit.
  - If the elapsed wall time exceeds `MAX_SIM_WALL_TIME`, **break** out of the loop cleanly. Keep every step simulated so far, write it to `traj.csv` as usual (so it ends before `tf`), and print `SIMULATION TIMED OUT at t = … of tf = …`.
- **Symbolic steps:**
  - Time each one and print its duration.
  - Enforce the limit with `signal.alarm(MAX_SYMBOLIC_WALL_TIME)` around the call (Jupyter runs cells in the main thread on macOS/Linux, so `SIGALRM` works), and catch the timeout.
  - On a timeout, fall back rather than giving up:
    - Substitute numeric parameters before solving.
    - Or solve for `qddot` as a linear system: `EL` is linear in `q̈`, so extract `M(q)` and the right-hand side with `sym.linear_eq_to_matrix` and solve numerically with `np.linalg.solve` at each step.
    - Or use the closed-form impact reflection (approach 2).
  - Record which fallback you used.
- **Likely causes to check when it is slow:**
  - `dt` smaller than needed
  - lambdified functions not used inside the loop (sympy `subs` per step is very slow)
  - re-evaluating all 16 φ symbolically instead of through the lambdified functions
  - a chattering impact
- **Running the notebook headless:** your shell tool may time out before the notebook finishes. Run it with `jupyter nbconvert --to notebook --execute --ExecutePreprocessor.timeout=900 skate.ipynb`, or in the background, rather than in a short foreground call.
- **Report** in `notes/model_notes.md` (see Outputs), and in the section 8 summary:
  - the wall time of the symbolic setup and of the simulation
  - whether the run timed out, and the last simulated `t` if so
  - any fallback used

  A timed-out run is still a deliverable, but say plainly that it is incomplete. Do not quietly raise `dt` or shorten `tf` to fit the budget; if you change either, report the old and new values and why.

### 8. Output
- Write `traj.csv` (contract below).
- Print a summary: the impacts as (time, id), the board's peak `y_A`, and the **hang time** (from the tail-ground pop impact, φ5–φ7, until the next ground contact by any of φ1–φ10).

## Output contracts

### `traj.csv`
Header row, exactly:
```
t,x_A,y_A,theta_A,x_B,y_B,xdot_A,ydot_A,thetadot_A,xdot_B,ydot_B,F,impact_id
```
- `F` is the foot-1 force applied at that time step.
- `impact_id` is 0 when there is no impact on that step and 1–16 when an impact update was applied on that step.

### `notes/model_notes.md`
A short file for the downstream agents (validation and animation), who build the geometry and energies themselves from their own briefs and cannot read your notebook. List the **final** form of every item you checked or changed:
- `g_Aw1`, `g_Aw2`, `g_AT1`, `g_AT2` as used, and the sign of `theta_T`
- the h1/COM convention and the `I_zz` formula as used
- the nose contact points used for φ8–φ10
- any other deviation from this brief, with the reason
- a **Run status** line: `COMPLETE` or `TIMED OUT at t = …`, the wall time of the symbolic setup and of the simulation, and any fallback used. Put this first, so a truncated `traj.csv` is never mistaken for a full run.

Decisions only: no code.

## Deliverables
- `skate.ipynb`, which runs top to bottom without errors
- `traj.csv`
- `notes/model_notes.md`
- A markdown cell in the notebook listing every deviation from this brief (particularly the VERIFY items) and the reason

## Quick self-checks before handing off
- With `F_peak = 0` and the foot placed far away, the board should simply fall, hit the ground and bounce with no energy change. Run this once.
- Energy right before and right after each impact should match to about 1e-6 relative. Print this.
- The simulation finished within `MAX_SIM_WALL_TIME`, or the timeout is reported as described in the runtime budget.

## Do not
- Change `param.csv`.
- Change the `traj.csv` column names or order.
