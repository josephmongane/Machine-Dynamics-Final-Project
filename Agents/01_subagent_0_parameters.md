# Subagent 0: Parameters, Forcing, Initial Conditions

This brief is self-contained. You do not need any other file in `Agents/`.

## Context
ME 314 final project: a planar (x–y) skateboard **pop and slide**.
- **Board**: a rigid body (flat deck, angled tail and nose, two trucks, two wheels). Wheels are diamonds for contact and disks for inertia.
- **Foot 1**: a downward force `F(t)` at the tail tip {T1} (the pop).
- **Foot 2**: a block of mass `M_foot`, translation only, that lands on the board (the slide).
- Gravity is −y and the ground is y = 0. Ground impacts are elastic. Foot–board impacts are **plastic**: the foot lands and stays on the board rather than bouncing off.
- `q = [x_A, y_A, theta_A, x_B, y_B]`: the board COM pose {A} and the foot center {B}.

**Scenario: an ollie.** The board starts **in the air**, tail-down. Foot 1 drives the tail into the ground (the pop), and the board rises steeply nose-up. Foot 2 starts low on the deck, moving up and forward. While the board is in the air at `pi/4 < theta_A < pi/2`, the foot slides up the deck toward the nose, which drives the nose back down.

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
3. **Initial state: an ollie.**
   - The board starts elevated, tilted tail-down (`theta_A0 > 0`), with small or zero velocities. It may start higher than before (the lowest wheel up to about 30 cm), so that it has room to rotate steeply before the tail strikes.
   - **Foot 2 starts low on the board:** a small gap (about 1–5 cm) above the deck top, over the middle or rear half of the deck (`x_B0 − x_A0` between about −0.6·l2 and +0.1·l2, measured along the deck). It starts moving **up and forward** (`xdot_B0 > 0`, `ydot_B0 > 0`).
4. **Hard targets: the ollie.**
   - **(a) Tail strikes after the push.** The first ground contact is a tail point (id 5–7), at `t_strike ≥ t_push`.
   - **(b) Foot velocity.** `xdot_B0 > 0` and `ydot_B0 > 0`.
   - **(c) The foot hits the board while it is airborne:** after the tail strike and before the board's next ground contact.
   - **(d) Steep board while the foot slides.** After the strike, the board is in the air and steeply nose-up: `pi/4 < theta_A < pi/2` (0.785–1.571 rad) at the moment the foot makes contact.
   - **(e) The foot slides up the board.** While the board is airborne, the foot stays in contact and moves toward the nose: `x_AB`, its position along the deck in {A}, increases by at least 0.1 m.
   - **(f) The slide forces the nose down.** While the foot is sliding, `thetadot_A < 0` (the board rotates nose-down), and `theta_A` at the board's next ground contact is below `pi/4`.
5. **Soft targets.** Relax these before relaxing any hard target, and report what you relaxed:
   - energy balance `abs(W − E_loss) ≤ 0.1·W`, where `W = ∫ F d(−y_T1)` and `E_loss` is the plastic loss of the foot impacts while the board is airborne
   - `abs(thetadot_A) ≤ about 15 rad/s` at the strike
6. **Timing.** `t0 = 0`, `tf ≈ 1.0–1.5 s`, `dt = 5e-4`.
7. **One check script, `param_check.py`.**
   - Simulate the board (3 DOF) and foot (2 DOF) with the push and gravity, using RK4. Accumulate `W`.
   - Use `M = diag(M_tot, M_tot, I_zz, M_foot, M_foot)` and `J = ∂φ/∂q` by finite differences.
   - **Tail strike:** apply the elastic update `q̇⁺ = q̇⁻ − 2 (J q̇⁻)/(J M⁻¹ Jᵀ) M⁻¹ Jᵀ`.
   - **Foot on the deck, tail or nose top** (foot corners vs. surface): apply the plastic update `q̇⁺ = q̇⁻ − (J q̇⁻)/(J M⁻¹ Jᵀ) M⁻¹ Jᵀ`.
     - Re-apply it on every step where the corner's `φ ≤ 0` and `J q̇ < 0`; this is resting, frictionless sliding contact.
     - Test each corner against its own surface range: deck `abs(x) < l2`, tail `0 < x < l3` in {T1}, nose `−l3 < x < 0` in {T2}.
     - Sum the losses into `E_loss`.
   - Run until the board's next ground contact.

   The script should report:
   - the strike id, time and `thetadot_A`
   - the time of foot contact, and `theta_A` then
   - `x_AB` and `theta_A` against time during the slide, plus the total slide distance
   - `theta_A` at the next ground contact
   - `W` and `E_loss`
   - PASS/FAIL for every hard and soft target
   - one plot of snapshots (t = 0, the strike, foot contact, mid-slide, the next ground contact), saved to `plots/param_geometry.png`

   Adjust the parameters until every hard target passes.

## Outputs
- **`param.csv`**: header `name,value`, one scalar per row, SI units. It holds:
  - every parameter above
  - `F_peak, t_push, F_shape`
  - `t0, tf, dt`
  - `x_A0, y_A0, theta_A0, x_B0, y_B0`
  - `xdot_A0, ydot_A0, thetadot_A0, xdot_B0, ydot_B0`
- **`notes/param_notes.md`**: a short table of the values; the tail-strike time and spin; the foot-contact time and `theta_A`; the slide distance and `theta_A` at the next ground contact; and `W`, `E_loss`. Keep it under 40 lines.
