# Subagent 0: Parameters, Forcing, Initial Conditions

This brief is self-contained. You do not need any other file in `Agents/`.

## Project context
ME 314 final project: a planar (x–y) simulation of a skateboard **pop and slide**.
- **Board**: a rigid body made up of a flat deck, two angled tails (tail and nose), two trucks and two wheels. Each wheel is a **diamond** for contact purposes and a **disk** for inertia.
- **Foot 1**: not a body. It is a time-varying downward force `F(t)` applied at the tail tip frame {T1}. It produces the "pop".
- **Foot 2**: a rigid rectangular block of mass `M_foot`, translation only (no rotation). It moves with an initial velocity and hits the top of the board. This collision stands in for the "slide".
- Gravity `g` points in −y. The ground is the line y = 0 in the world frame {s}. Every impact is elastic.
- Configuration: `q = [x_A, y_A, theta_A, x_B, y_B]` (5 DOF). `x_A, y_A, theta_A` is the pose of board frame {A} (the board COM) in {s}; `x_B, y_B` is the center of the foot-2 block in {s}.

Your output, `param.csv`, is the only input the later agents receive about the physical setup. They load every value from it by name.

## Model you need

### Parameters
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

`h1` is **derived, not a parameter** (see the COM formula below). Do not write it to `param.csv`.

### Frames (planar SE(3), 4×4)
`T(x,y)` is a pure translation, `R(θ)` a rotation about z.
- `g_sA = T(x_A, y_A) · R(theta_A)`. `g_sB = T(x_B, y_B)`.
- Wheel centers: `g_Aw1 = T(-l1, h1 - h2)` (rear), `g_Aw2 = T(+l1, h1 - h2)` (front).
- Tail tip (upper left): `g_AT1 = T(-l2, h1) · R(theta_T) · T(-l3, 0)`. Nose tip (upper right): `g_AT2 = T(+l2, h1) · R(-theta_T) · T(+l3, 0)`.
- `g_sX = g_sA · g_AX` for any board frame X.
- **VERIFY**: the wheel y-offset sign and the tail/nose transform factor order and signs come from handwritten notes and are uncertain. Plot the frame origins at your initial condition and confirm {T1} sits at the upper-left tail tip, {T2} at the upper-right nose tip, and the wheels below the deck. Under these transforms the tails kick *up* only when `theta_T < 0`. Record what you decided in `notes/param_notes.md`.

### Center of mass (locates {A}; gives h1)
```
M_flat = M_B * l2/(l2+l3)      M_tail = M_B * l3/(l3+l2)
h_b    = [M_tail*((l3/2)*sin(-theta_T) + w/2) + M_flat*(w/2)] / M_B   # tail centroid height; theta_T < 0
ybar   = [M_B*h_b - 2*M_T*(h2/2) - 2*M_w*h2] / (M_B + 2*M_T + 2*M_w)
h1     = -ybar   # ybar is measured up from the deck bottom and is negative (COM below the deck); xbar = 0 by symmetry
```
(The notes counted one truck and one wheel; this project uses two of each.)

### Mass and inertia (for the sanity-check printout)
`M_tot = M_B + 2*M_T + 2*M_w`. `I_zz` about {A} is the sum of:
- Flat deck: `M_flat*(4*l2**2 + w**2)/12 + M_flat*(h1 + w/2)**2`
- Each tail (×2): `(M_tail/2)*(l3**2 + w**2)/12 + (M_tail/2)*[(l2 + (l3/2)*cos(theta_T))**2 + (h1 + w/2 + (l3/2)*sin(-theta_T))**2]` (`M_tail` is the mass of **both** tails together, so each tail is `M_tail/2`)
- Each truck (×2): `M_T*(2*h2**2)/12 + M_T*[l1**2 + (h1 - h2/2)**2]`
- Each wheel (×2): `M_w*d**2/8 + M_w*[l1**2 + (h1 - h2)**2]`

### Contact functions φ (for the initial-condition check)
Each φ is the y-coordinate of a contact point minus its threshold; contact happens at 0, and **every φ must be > 0 at t0**.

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

`g_AB = inv(g_sA)·g_sB` and `x_AB = [1,0,0,0]·g_AB·[0,0,0,1]ᵀ` (same pattern for T1 and T2).

### Forcing (foot 1)
A force at {T1}, straight down in the world frame, magnitude `F(t) ≥ 0`, which must be zero after a finite time `t_push`:
- `F_shape = 0` (half-sine): `F(t) = F_peak*sin(pi*t/t_push)` for `0 ≤ t ≤ t_push`, else 0.
- `F_shape = 1` (rectangular): `F(t) = F_peak` for `0 ≤ t ≤ t_push`, else 0.

## Tasks

1. **Board geometry.** Use a real street skateboard (about 80 cm long, 20 cm wide; the model is planar, so width only matters for mass). Starting points, all adjustable:
   - `2*(l2 + l3) ≈ 0.80 m`, with `l3 ≈ 0.07–0.09 m` and `theta_T ≈ −15° to −20°`, in radians and **negative** so the tail kicks *up* under the transforms above.
   - `w ≈ 0.012 m`, `l1 ≈ 0.20–0.23 m`, `h2 ≈ 0.05–0.06 m`, `d ≈ 0.052–0.056 m`.
2. **Masses.** Deck `M_B ≈ 1.2–1.6 kg`, truck `M_T ≈ 0.3–0.4 kg`, wheel `M_w ≈ 0.1–0.2 kg` (each wheel in the plane stands for a pair). For `M_foot`, use the effective mass of a sliding foot and lower leg, roughly **3–8 kg**. State your assumption.
3. **Foot dimensions.** `w_f ≈ 0.10 m` (the contact patch at the ball of the foot), `h_f ≈ 0.08 m`.
4. **Forcing F(t)** for foot 1:
   - Default: half-sine pulse (`F_shape = 0`).
   - Reasonable starting values: `F_peak ≈ 600–1200 N` (about 1–1.5× body weight) and `t_push ≈ 0.03–0.08 s`.
   - Also record a physical **upper bound** for later optimization: `F_peak_max` (about 2× body weight) and `v_foot_max` (about 3 m/s), as extra rows.
5. **Initial conditions.**
   - The board is level or nearly so (`theta_A0 ≈ 0`) and lifted slightly so that **every ground φ (φ1–φ10) is > 0 at t0**, with a small clearance (about 1–5 mm). Only one contact may happen first (the design avoids simultaneous impacts). Compute `y_A0` from the geometry rather than guessing it: the lowest wheel point must sit just above y = 0.
   - Foot 2 starts above the board near the front truck. It must be clear of the deck (φ11–φ16 above threshold), positioned so the rising nose/deck will meet it after the pop.
   - Initial board velocities are 0. Give foot 2 a velocity directed forward and slightly up or down (e.g. `xdot_B0 ≈ 1.0`, `ydot_B0 ≈ 0`), and justify your choice.
6. **Timing.** `t0 = 0` and `tf ≈ 1.0–1.5 s` (long enough for the board to land). Keep `dt ≤ 1e-3`, and smaller if impacts are missed.
7. **Sanity check** in a short script or notebook cell. With your values:
   - Compute `h1` and confirm it is positive and sensible.
   - Plot the frame origins at t0 and confirm the geometry (see VERIFY above).
   - Evaluate all 16 φ at the initial condition and confirm that none is in penetration.
   - Print `M_tot`, `I_zz`, `h1` and the φ values.

## Output contract: `param.csv`
Two columns with header `name,value`, one row per scalar, SI units (m, kg, s, N, rad). It must include every name in the parameter table plus:
```
F_peak, t_push, F_shape            # F_shape: 0 = half-sine pulse, 1 = rectangular pulse
F_peak_max, v_foot_max             # optimization bounds
t0, tf, dt
x_A0, y_A0, theta_A0, x_B0, y_B0
xdot_A0, ydot_A0, thetadot_A0, xdot_B0, ydot_B0
```
Use exactly these names. Downstream agents look values up by name.

## Deliverables
- `param.csv` in the format above.
- `notes/param_notes.md`: each value with a one-line justification, the sanity-check output, and any geometry/sign decision you made on a VERIFY item.

## Do not
- Rename any parameter or change the `name,value` format.
- Choose initial conditions that start any contact in penetration.
