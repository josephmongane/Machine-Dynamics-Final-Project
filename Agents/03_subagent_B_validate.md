# Subagent B: Independent Validation (`validate.ipynb`)

## Purpose
Check Subagent A's simulation **independently**. Rebuild the energy expressions from the spec yourself. Do **not** open or copy code from `skate.ipynb`. The point is that this check doesn't grade its own work.

## Read first
- `00_shared_system_spec.md` §2–§6 and §9
- `param.csv`
- `traj.csv` (columns in spec §9)

## Tasks

1. **Symbolic Lagrangian.** From the spec, define `q`, `qdot`, `g_sA`, `G_B` (with `M_tot` and `I_zz` from §4, `h1` from §3), the board body twist, KE_board, KE_foot, PE and `L = KE − PE`.
2. **Symbolic Euler–Lagrange equations.** Derive `d/dt(∂L/∂q̇) − ∂L/∂q`. You don't need to solve them, only to evaluate residuals (see step 6).
3. **Hamiltonian.** `H = (∂L/∂q̇)·q̇ − L`. Confirm symbolically that `H − (KE + PE)` simplifies to 0.
4. **Lambdify** `KE(q, qdot)`, `PE(q, qdot)` and `H(q, qdot)`, and also separate board and foot energy terms.
5. **Load `traj.csv`** and evaluate all the energy functions along the trajectory.
6. **Plots.** Save each to `plots/validate_*.png`.
   - `KE`, `PE` and `H` versus time on one axis, with vertical lines at the impact times (`impact_id ≠ 0`) and shading over the push interval `[0, t_push]`.
   - **Work–energy check:** compute the foot-1 power `P(t) = F_ext(q, t)·q̇` (build F_ext from spec §6 independently) and its integral `W(t)`. Plot `H(t) − H(0) − W(t)`, which should stay close to 0 for the **whole** run, including the push. This is the main validation.
   - `H` after the push only (`t > t_push`): it should be flat. Report `max|H − H_mean| / H_mean`.
   - Energy jump at each impact: `H(t_k⁺) − H(t_k⁻)` per impact as a bar chart, labeled with impact_id. These should be about 0 (elastic).
   - Board-only and foot-only energies over time. Energy should move between them at the foot–board impacts (φ11–16) while the total stays constant.
   - Optional: the EL residual. Finite-difference `q̇` to get `q̈`, then plot the norm of `EL(q, q̇, q̈) − F_ext`. Expect spikes at impacts and small values elsewhere.
7. **Verdict.** End the notebook with a markdown cell containing a PASS/FAIL table:
   - Energy drift after the push is below 1% (or a tolerance you justify from `dt`)
   - Work–energy residual is below 1% of the peak `H`
   - Every impact energy jump is below 1e-3 relative
   - No contact point penetrates the ground. Evaluate the ground φ1–φ10 from the spec along the trajectory and report the minimum value, which should be ≥ about −1e-4 m.

   If anything fails, state which quantity failed, the time it happened and the likely cause (step size, missed impact, wrong F_ext frame, etc.). Do not change `traj.csv` or `skate.ipynb`.

## Deliverables
- `validate.ipynb`, which runs top to bottom without errors
- `plots/validate_*.png`
- The PASS/FAIL summary cell
