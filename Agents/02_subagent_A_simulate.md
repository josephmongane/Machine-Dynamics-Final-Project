# Subagent A: Dynamics and Simulation (`skate.ipynb`)

## Read first
- `00_shared_system_spec.md` (all of it). §3–§8 are the model you implement.
- `param.csv` (from Subagent 0). Load all values from it and hard-code nothing.
- **The existing sample code in `skate.ipynb`.** Read it before writing anything. Reuse its helper functions, simulation/integrator pattern and style where they exist, and keep its structure. Add cells rather than deleting the sample code, unless it conflicts.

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
- Build `g_sA`, `g_sB`, and all board sub-frames (`g_Aw1`, `g_Aw2`, `g_AT1`, `g_AT2`) as in spec §3. Compute `h1` from §3.
- **Geometry check:** substitute the param values and the initial condition, then plot the frame origins and contact points r1–r9 in a quick matplotlib figure. Confirm the tail tip, wheel positions and deck top look right. If any spec transform carries a **VERIFY** flag and looks wrong, fix it here and record the change in a markdown cell.
- Compute `M_tot` and `I_zz` (spec §4) and build `G_B`.
- Body twist `V_b = unhat(SE3_inv(g_sA) @ g_sA.diff(t))`, then KE, PE and `L` (spec §5). Simplify.

### 4. External forces and constraints
- `F_ext`: the generalized force from the foot-1 wrench at {T1}, following spec §6. Use `(∂V^b_T1/∂q̇)ᵀ · F^b_T1`, with the world-frame downward force rotated into {T1}. Keep `F` as a sympy symbol so that it can be evaluated numerically at each time step.
- Define all 16 `phi_i(q)` (spec §8) as sympy expressions written as `expr - threshold`. Also define the active-range checks for φ11–φ16 as separate expressions.
- Lambdify every φ and every range check with arguments `[q]`.

### 5. Euler–Lagrange equations
- `EL = (L.diff(qdot)).diff(t) - L.diff(q) - F_ext`, then set it equal to zero.
- Solve for `qddot` with `sym.solve`. Simplify first, and substitute numeric parameters **before** solving if it is slow. There is no persistent constraint, so do not add λ unless the sample code's template needs one (spec §7).
- Lambdify the accelerations as `qddot_func(q, qdot, F)`.

### 6. Impact updates (one per φ_i, i = 1…16)
- Replace `q̇` with dummy symbols `qdot_minus` and `qdot_plus`.
- Create phi_func - a function to check phi
- Compute `dLdqdot`, the Hamiltonian expression `H = dLdqdot·q̇ − L`, and `dphi_i/dq`.
- Equations (spec §8): `dLdqdot(q̇⁺) − dLdqdot(q̇⁻) = λ_i · dphi_i/dq` and `H(q̇⁺) = H(q̇⁻)`.
- Solving all 16 symbolically may be slow. Two acceptable approaches:
  1. Solve symbolically once per φ, keep the solution where `λ ≠ 0`, and lambdify it.
  2. **(Preferred for speed)** Because the momentum equation is linear in `q̇⁺` and the energy equation is quadratic, derive the standard closed-form elastic reflection numerically: with mass matrix `M(q)` and `J = ∂φ/∂q`, use `q̇⁺ = q̇⁻ − 2 · (J q̇⁻)/(J M⁻¹ Jᵀ) · M⁻¹ Jᵀ`. This is equivalent to the spec's conditions. Show the equivalence in a markdown cell, and check it against approach 1 for at least one φ.
- Wrap the result as `impact_update(q, qdot_minus, i)`, which substitutes numeric values and returns `q̇⁺` (using `np.linalg.solve` where a linear solve is needed).

### 7. Simulation
- `dyn(s, t)`: input `s = [q, qdot]`, output `[qdot, qddot]`. Evaluate `F(t)` from the param forcing definition (spec §9: `F_shape`, `F_peak`, `t_push`).
- Use an RK4 integrator with step `dt` from params. Use the sample code's `simulate` if it has one, modified for impacts.
- **Impact detection** at every step, for i = 1…16:
  - φ_i changed sign from positive to ≤ 0 (for φ11–16, only while the range check is true), **and**
  - the contact is approaching: `J_i · q̇ < 0`.
  - When this happens, locate the crossing (bisect within the step, or at least step back to the pre-impact state), apply `impact_update` for that case, record `impact_id = i`, and continue.
  - If several φ trigger on the same step, handle the earliest crossing first and re-check. Log a warning if two cross at the same time (simultaneous impact, which the proposal avoids by design).
  - Guard against chattering: after an impact on φ_i, require φ_i to separate before it can trigger again.
- Run from `t0` to `tf`.

### 8. Output
- Write `traj.csv` with exactly the columns in spec §9 (`t, q…, qdot…, F, impact_id`).
- Print a summary: the impacts as a list of (time, id), the board's peak `y_A`, and the **hang time** (time from the tail-ground pop impact until the next ground contact by any of φ1–φ10).

## Deliverables
- `skate.ipynb`, which runs top to bottom without errors.
- `traj.csv`
- A markdown cell listing every deviation from the spec (particularly the VERIFY items) and the reason for it.

## Quick self-checks before handing off
- With `F_peak = 0` and the foot placed far away, the board should simply fall, hit the ground and bounce with no energy change. Run this once.
- Energy right before and right after each impact should match to about 1e-6 relative. Print this.
