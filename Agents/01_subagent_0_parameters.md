# Subagent 0: Parameters, Forcing, Initial Conditions

This brief is self-contained. You do not need any other file in `Agents/`.

## Context
ME 314 final project: a planar (x–y) skateboard **pop and slide**.
- **Board**: a rigid body (flat deck, angled tail and nose, two trucks, two wheels). Wheels are diamonds for contact and disks for inertia.
- **Foot 1**: a downward force `F(t)` at the tail tip {T1} (the pop).
- **Foot 2**: a block of mass `M_foot`, translation only, that lands on the board (the slide).
- Gravity is −y and the ground is y = 0. Ground impacts are elastic. Foot–board impacts are **plastic**: the foot lands and stays on the board rather than bouncing off.
- `q = [x_A, y_A, theta_A, x_B, y_B]`: the board COM pose {A} and the foot center {B}.

**Scenario.** The board starts **in the air**. Foot 1 drives the tail down so that the **tail is the first thing to hit the ground**, which pops the board. Foot 2 starts higher up and lands on the board **later**, after the pop.

## Model

### Parameters
| Name | Meaning |
|---|---|
| `w` | deck thickness |
| `b` | deck width (documentation only; sets the masses) |
| `l1` | horizontal distance from {A} to each truck/wheel |
| `l2` | half-length of the flat deck |
| `l3` | length of each tail |
| `h2` | truck height (deck bottom to wheel center) |
| `d` | wheel diamond width |
| `theta_T` | tail kick angle, **negative** (the tails kick up only when `theta_T < 0`) |
| `M_B`, `M_T`, `M_w` | deck mass, mass of one truck, mass of one wheel |
| `M_foot`, `w_f`, `h_f` | foot-2 mass, width and height |
| `g` | gravity |

### Geometry
`T(x,y)` is a translation and `R(θ)` a rotation, both as 4×4 planar SE(3).
```
M_flat = M_B*l2/(l2+l3)        M_tail = M_B*l3/(l2+l3)     # M_tail = both tails together
h_b  = [M_tail*((l3/2)*sin(-theta_T) + w/2) + M_flat*(w/2)] / M_B
h1   = -[M_B*h_b - 2*M_T*(h2/2) - 2*M_w*h2] / (M_B + 2*M_T + 2*M_w)    # deck bottom height above {A}, > 0
M_tot = M_B + 2*M_T + 2*M_w

g_sA  = T(x_A, y_A) R(theta_A)        g_sB = T(x_B, y_B)
g_Aw1 = T(-l1, h1-h2)                 g_Aw2 = T(l1, h1-h2)                      # wheel centers
g_AT1 = T(-l2, h1) R(theta_T) T(-l3, 0)    g_AT2 = T(l2, h1) R(-theta_T) T(l3, 0)  # tail and nose tips
```
`I_zz` about {A}:
```
  M_flat*(4*l2**2 + w**2)/12 + M_flat*(h1 + w/2)**2
+ 2*[ (M_tail/2)*(l3**2 + w**2)/12 + (M_tail/2)*((l2 + (l3/2)*cos(theta_T))**2 + (h1 + w/2 + (l3/2)*sin(-theta_T))**2) ]
+ 2*[ M_T*(2*h2**2)/12 + M_T*(l1**2 + (h1 - h2/2)**2) ]
+ 2*[ M_w*d**2/8 + M_w*(l1**2 + (h1 - h2)**2) ]
```

### Ground contact points
Each φ is the height above the ground of a contact point.
- **Wheels** (frames w1, w2): bottom `[0, -d/2]`, left `[-d/2, 0]`, right `[d/2, 0]`.
- **Tail and nose** (frames T1, T2):
  - tip bottom `[0, 0]`
  - tip top `[0, w]`
  - tail bend `[l3, 0]` in T1, nose bend `[-l3, 0]` in T2
- **Contact ids:**
  - wheels are 1–4: rear left, rear bottom, front right, front bottom
  - tail points are 5–7: bend, tip bottom, tip top
  - nose points are 8–10: the same order as the tail

### Forcing
`F(t) = F_peak*sin(pi*t/t_push)` for `0 ≤ t ≤ t_push`, and 0 afterward (`F_shape = 0`). Use `F_shape = 1` for a constant `F_peak` over the same interval. The force points straight down at {T1}.

## Tasks
1. **Board.** A street deck about 0.80 m long, slightly **narrower** than the usual 0.20 m: `b ≈ 0.18 m`. Scale `M_B` with width (about 1.2 kg). Keep `w ≈ 0.012`, `l1 ≈ 0.21`, `l3 ≈ 0.08`, `h2 ≈ 0.055`, `d ≈ 0.054`, `theta_T ≈ -0.30`. Use `M_T ≈ 0.35` and `M_w ≈ 0.2`.
2. **Foot 2.** `M_foot ≈ 3–8 kg`, `w_f ≈ 0.10`, `h_f ≈ 0.08`.
3. **Initial board state.** The board starts elevated, with the lowest wheel about 5–15 cm above the ground. Start it **already tilted tail-down** (`theta_A0 > 0`, up to about 0.5 rad), so that a gentle push is enough for the tail to land first. Board velocities are 0 or small.
4. **Forcing: a gentle pop.** Choose `F_peak` and `t_push` so that:
   - the **first ground contact is a tail point (id 5, 6 or 7)**, not a wheel
   - the board spins slowly at the strike: `abs(thetadot_A) ≤ about 10 rad/s` (the previous tuning gave about 50 rad/s and flipped the board)
   - the push has ended by the strike (`t_strike ≥ t_push`), so the tail doesn't strike twice under the push

   Prefer a larger starting tilt and a small force over a large force.
5. **Foot 2 timing.**
   - Start foot 2 above the deck with a forward `xdot_B0`, so that it **lands on the deck after the pop, near the top of the board's rise**, when the board is slow and close to level (`abs(theta_A) ≲ 0.3 rad`, `abs(thetadot_A) ≲ 5 rad/s`).
   - It should land over the middle of the deck (within ±0.6·l2 of x_A), so that it can rest and slide there. Foot–board impacts are plastic.
6. **Timing.** `t0 = 0`, `tf ≈ 1.0–1.5 s`, `dt = 5e-4`. `tf` should cover the landing of the board after the pop.
7. **One check script, `param_check.py`.** Simulate the board and foot with the push and gravity: Newton's law for the COM, `I_zz·θ̈ = (r_T1 × F)_z` for rotation, and simple Euler or RK4 steps.
   - Apply **one elastic tail impact** at the first ground contact. With `M = diag(M_tot, M_tot, I_zz)` and `J = ∂φ/∂(x_A, y_A, theta_A)` by finite differences, use `v⁺ = v⁻ − 2 (J v⁻)/(J M⁻¹ Jᵀ) M⁻¹ Jᵀ`.
   - Then continue in free flight, with no other contacts, until foot 2 reaches the deck top.

   The script should report:
   - the first ground contact id and time, which must be 5–7, plus `thetadot_A` at the strike and whether the push had ended
   - when foot 2 reaches the deck top, its x relative to x_A, and `theta_A`, `thetadot_A` at that moment
   - a plot of the board and foot at t = 0, at the strike and at the foot landing, saved to `plots/param_geometry.png`

   Adjust the parameters until every target in tasks 3–5 passes.

## Outputs
- **`param.csv`**: header `name,value`, one scalar per row, SI units. It holds:
  - every parameter above
  - `F_peak, t_push, F_shape`
  - `t0, tf, dt`
  - `x_A0, y_A0, theta_A0, x_B0, y_B0`
  - `xdot_A0, ydot_A0, thetadot_A0, xdot_B0, ydot_B0`
- **`notes/param_notes.md`**: a short table of the values, the tail-strike time and spin, and the foot landing time and board state at landing. Keep it under 40 lines.
