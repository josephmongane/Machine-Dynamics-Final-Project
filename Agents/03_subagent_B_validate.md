# Subagent B: Energy Validation (`validate.ipynb`)

This brief is self-contained. You do not need any other file in `Agents/`.

## Purpose
Check the simulation in `traj.csv` **independently**. Build the energy from the model below. Do **not** open or copy `skate.ipynb`.

## Inputs
- `param.csv`
- `traj.csv`: columns `t,x_A,y_A,theta_A,x_B,y_B,xdot_A,ydot_A,thetadot_A,xdot_B,ydot_B,F,impact_id`. `impact_id` is 0 with no impact, otherwise 1–16. Ids 11–16 are foot–board impacts.
- `notes/model_notes.md`: the run status, and any model change the simulation made. Use those changes, and mention them in your verdict.

## Model
`q = [x_A, y_A, theta_A, x_B, y_B]`: the board COM pose and the foot center. The board is a rigid body, foot 2 is a point mass that translates only, gravity is −y and every impact is elastic.
```
M_flat = M_B*l2/(l2+l3)        M_tail = M_B*l3/(l2+l3)     # both tails
h_b  = [M_tail*((l3/2)*sin(-theta_T) + w/2) + M_flat*(w/2)] / M_B
h1   = -[M_B*h_b - 2*M_T*(h2/2) - 2*M_w*h2] / (M_B + 2*M_T + 2*M_w)
M_tot = M_B + 2*M_T + 2*M_w
I_zz = M_flat*(4*l2**2 + w**2)/12 + M_flat*(h1 + w/2)**2
     + 2*[ (M_tail/2)*(l3**2 + w**2)/12 + (M_tail/2)*((l2 + (l3/2)*cos(theta_T))**2 + (h1 + w/2 + (l3/2)*sin(-theta_T))**2) ]
     + 2*[ M_T*(2*h2**2)/12 + M_T*(l1**2 + (h1 - h2/2)**2) ]
     + 2*[ M_w*d**2/8 + M_w*(l1**2 + (h1 - h2)**2) ]

KE_board = 1/2 M_tot (xdot_A² + ydot_A²) + 1/2 I_zz thetadot_A²
KE_foot  = 1/2 M_foot (xdot_B² + ydot_B²)
PE       = M_tot g y_A + M_foot g y_B
H        = KE_board + KE_foot + PE
```
The tail tip {T1} is `g_sA · T(-l2, h1) R(theta_T) T(-l3, 0)`. Its world height is `y_T1(q)`. The push does work `W(t) = ∫ F d(−y_T1)`. Integrate over position, not `∫ F·v dt`, because velocity jumps inside impact steps and the time integral miscounts the work.

## Notebook (`validate.ipynb`)
Keep it short: plain numpy code, no symbolic derivation needed. Load the CSVs with `np.genfromtxt`.

Save these plots to `plots/`:
1. **`validate_energy.png`**: KE, PE and H against time. Mark the impacts with thin vertical lines (no legend entry per line) and shade the push interval.
2. **`validate_work_energy.png`**: `H(t) − H(0) − W(t)`, which should stay near 0.
3. **`validate_board_foot.png`**: board energy and foot energy against time. They trade energy at the foot impacts.
4. **`validate_impacts.png`**: a bar chart of the relative energy jump `(H⁺ − H⁻)/H` at each impact, labeled by id.

## Verdict
End with one short markdown table:

| Check | Pass if |
|---|---|
| Energy after the push | max relative drift < 1% |
| Work–energy residual | < 1% of peak H |
| Impact energy jumps | < 1e-3 relative |
| Run complete | `tf` reached (from `notes/model_notes.md`) |

Give each row its value and PASS/FAIL. If a check fails, add one line saying when it fails and the likely cause.

To run the notebook headless, use `python3 run_nb.py validate.ipynb`.

## Do not
- Open `skate.ipynb`.
- Edit `param.csv`, `traj.csv` or `notes/`.
