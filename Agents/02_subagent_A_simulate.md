# Subagent A: Dynamics and Simulation (`skate.ipynb`)

This brief is self-contained. You do not need any other file in `Agents/`.

## Inputs
- `param.csv`: load every value by name.
- `notes/param_notes.md`: the expected tail-strike and foot-landing times.
- `skate.ipynb`: keep the sample helper functions and the simulate pattern if they fit, and drop the rest.

## Context
ME 314 final project: a planar skateboard **pop and slide**.
- **Board**: a rigid body (deck, tail, nose, two trucks, two diamond wheels).
- **Foot 1**: a downward force `F(t)` at the tail tip {T1}.
- **Foot 2**: a block `M_foot`, translation only.
- Gravity is −y and the ground is y = 0.
- Ground impacts (ids 1–10) are elastic. Foot–board impacts (ids 11–16, foot corners r8/r9) are **plastic**.
- `q = [x_A, y_A, theta_A, x_B, y_B]`: the board COM pose {A} and the foot center {B}.
- **Scenario:** the board starts in the air. The push drives the tail into the ground (the pop), and foot 2 lands on the board later.

## Model

### Geometry and inertia
`T(x,y)` is a translation and `R(θ)` a rotation, both as 4×4 planar SE(3).
```
M_flat = M_B*l2/(l2+l3)        M_tail = M_B*l3/(l2+l3)     # M_tail = both tails together
h_b  = [M_tail*((l3/2)*sin(-theta_T) + w/2) + M_flat*(w/2)] / M_B
h1   = -[M_B*h_b - 2*M_T*(h2/2) - 2*M_w*h2] / (M_B + 2*M_T + 2*M_w)    # deck bottom above {A}
M_tot = M_B + 2*M_T + 2*M_w

g_sA  = T(x_A, y_A) R(theta_A)        g_sB = T(x_B, y_B)
g_Aw1 = T(-l1, h1-h2)                 g_Aw2 = T(l1, h1-h2)
g_AT1 = T(-l2, h1) R(theta_T) T(-l3, 0)    g_AT2 = T(l2, h1) R(-theta_T) T(l3, 0)   # theta_T < 0

I_zz = M_flat*(4*l2**2 + w**2)/12 + M_flat*(h1 + w/2)**2
     + 2*[ (M_tail/2)*(l3**2 + w**2)/12 + (M_tail/2)*((l2 + (l3/2)*cos(theta_T))**2 + (h1 + w/2 + (l3/2)*sin(-theta_T))**2) ]
     + 2*[ M_T*(2*h2**2)/12 + M_T*(l1**2 + (h1 - h2/2)**2) ]
     + 2*[ M_w*d**2/8 + M_w*(l1**2 + (h1 - h2)**2) ]
```

### Lagrangian
- `KE = 1/2 V_bᵀ G_B V_b + 1/2 M_foot (xdot_B² + ydot_B²)`
  - `V_b = unhat(inv(g_sA) ġ_sA)`
  - `G_B = diag(M_tot, M_tot, M_tot, 1, 1, I_zz)`
- `PE = M_tot g y_A + M_foot g y_B`
- `L = KE − PE`

### Push (foot 1)
- `F(t) = F_peak*sin(pi*t/t_push)` on `[0, t_push]` (or a constant `F_peak` if `F_shape = 1`), and 0 afterward.
- It acts straight down at {T1}.
- Generalized force: `F_ext = J_T1ᵀ [0, −F]`, where `J_T1 = ∂(x, y of T1 in {s})/∂q`.

### Contacts (φ = 0 at contact)
Each contact point is listed in its local frame (homogeneous `[x, y, 0, 1]`).

| id | point | φ |
|---|---|---|
| 1, 2 | rear wheel: left `[-d/2, 0]`, bottom `[0, -d/2]` (w1) | y in {s} |
| 3, 4 | front wheel: right `[d/2, 0]`, bottom `[0, -d/2]` (w2) | y in {s} |
| 5, 6, 7 | tail: bend `[l3, 0]`, tip `[0, 0]`, tip top `[0, w]` (T1) | y in {s} |
| 8, 9, 10 | nose: bend `[-l3, 0]`, tip `[0, 0]`, tip top `[0, w]` (T2) | y in {s} |
| 11, 12 | foot corners `[-w_f/2, -h_f/2]`, `[w_f/2, -h_f/2]` (B) | y in {A} − (h1 + w); active while abs(x_AB) < l2 + w_f/2 |
| 13, 14 | foot corners `[w_f/2, -h_f/2]`, `[-w_f/2, -h_f/2]` (B) | y in {T1} − w; active while 0 < x_T1B < l3 |
| 15, 16 | foot corners `[w_f/2, -h_f/2]`, `[-w_f/2, -h_f/2]` (B) | y in {T2} − w; active while −l3 < x_T2B < 0 |

### Impact updates
The mass matrix is `M = diag(M_tot, M_tot, I_zz, M_foot, M_foot)`, with `J = ∂φ_i/∂q`.

**Ground, ids 1–10 (elastic):**
```
qdot⁺ = qdot⁻ − 2 (J qdot⁻)/(J M⁻¹ Jᵀ) · M⁻¹ Jᵀ
```
This solves `p|⁺₋ = λ ∂φ/∂q` with energy conserved.

**Foot on board, ids 11–16 (plastic):**
```
qdot⁺ = qdot⁻ − (J qdot⁻)/(J M⁻¹ Jᵀ) · M⁻¹ Jᵀ
```
This solves `p|⁺₋ = λ ∂φ/∂q` together with `Dφ(q)·qdot⁺ = 0`: the foot leaves the impact with zero normal velocity relative to the board, and energy is lost.

Note both laws in one markdown sentence each.

## Notebook (`skate.ipynb`)
Keep it short: plain code and a one-line markdown header per section.
1. **Setup.** Imports, load `param.csv` (use `np.genfromtxt`; don't depend on pandas), and the sympy symbols.
2. **Model.**
   - Frames, `h1`, `I_zz`, `L`.
   - Euler–Lagrange, solved for `q̈` (substitute the numbers first), lambdified as `qddot_f(q, qdot, F)`.
   - Show one inline plot of the board, wheels, tail and nose tips and foot at t = 0, to check the geometry by eye.
3. **Contacts.** Lambdify all 16 φ, the three active-range checks and the Jacobians `J_i`.
4. **Simulate.** RK4 with step `dt`. After each step, for each φ_i:
   - Trigger an impact when φ_i went from positive to ≤ 0 inside its range, with `J_i·q̇ < 0`.
   - Bisect back to the crossing, apply the impact update, and set `impact_id = i`.
   - **Ground contacts (1–10):** don't let φ_i retrigger until it has separated.
   - **Foot contacts (11–16):** the foot rests on the board after a plastic impact, and gravity pushes it back in. Let these retrigger whenever `φ_i ≤ 0` with `J_i·q̇ < 0`, with no separation needed. This gives sustained, frictionless sliding contact. If a foot contact fires on more than ~50% of steps for a long stretch, that's expected (the foot is resting on the board). Just say so in the notes.
   - Stop the loop if the run takes longer than **300 s wall time**, and keep what has been simulated so far.
5. **Output.**
   - Write `traj.csv`.
   - Print one short summary: the impacts as (t, id), peak `y_A`, hang time, and the wall time.
   - **Hang time** = from the first tail impact (id 5–7) to the next ground impact (ids 1–10).

To run the notebook headless, use `python3 run_nb.py skate.ipynb`, in the background if needed.

## Outputs
- **`traj.csv`**: header `t,x_A,y_A,theta_A,x_B,y_B,xdot_A,ydot_A,thetadot_A,xdot_B,ydot_B,F,impact_id`. `impact_id` is 0 with no impact on that step, otherwise 1–16.
- **`notes/model_notes.md`**, under 20 lines:
  - **Run status:** `COMPLETE`, or `TIMED OUT at t = …`, plus the wall time.
  - Whether the first ground impact was a tail point.
  - When the foot first lands, and the time span over which it stays in contact (ids 11–16).
  - The impact list.
  - Any change you made to this brief's model, with the reason.

## Do not
- Change `param.csv`.
- Add extra self-check runs (drop tests, symbolic-vs-closed-form comparisons, per-impact energy printouts). Subagent B validates energy.
