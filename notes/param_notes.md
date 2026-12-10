# param_notes.md: Subagent 0 (parameters, forcing, initial conditions)

All values in SI (m, kg, s, N, rad). Source of truth: `param.csv`. Sanity check: `python3 param_check.py` (writes `plots/param_geometry_t0.png`).

This is the rerun with the corrected brief formulas (h1 = -ybar, tail centroid height in h_b, M_tail/2 per tail in I_zz, phi13-16 threshold w, theta_T < 0). **No parameter values changed**: every value from the previous run still passes all checks and stays inside its stated range. The derived quantities changed: h1 = 11.82 mm (was 11.16), I_zz = 0.12485 kg m^2, rear-wheel clearance at t0 = 2.70 mm (was 2.04).

## Values and justification

| name | value | justification |
|---|---|---|
| w | 0.012 | 7-ply maple deck is about 11-13 mm thick |
| l1 | 0.21 | axle-to-axle about 0.42 m on a street board |
| l2 | 0.32 | flat half-length; 2(l2+l3) = 0.80 m total length |
| l3 | 0.08 | tail/nose kick length is about 7-9 cm |
| h2 | 0.055 | deck bottom to axle for a mid-height truck |
| d | 0.054 | 54 mm street wheel (diamond corner to corner = diameter) |
| theta_T | -0.30 | 17.2 deg kick. Negative so the tail/nose rise under the given transforms (see VERIFY) |
| M_B | 1.4 | an 8.0 x 32 in deck weighs about 1.3-1.5 kg |
| M_T | 0.35 | one truck with hardware |
| M_w | 0.2 | one planar wheel = a pair of about 0.1 kg wheels (bearings included) |
| M_foot | 5.0 | assumption: effective mass of foot (~1.1 kg) + shank (~3.5 kg) + some thigh coupling; midrange of 3-8 kg |
| h_f | 0.08 | foot block height |
| w_f | 0.10 | ball-of-foot contact patch |
| g | 9.81 | gravity |
| F_peak | 800 | about 1x body weight for an 80 kg rider, low end of 600-1200 N (see impulse caveat) |
| t_push | 0.04 | a pop is a sharp stomp lasting tens of ms |
| F_shape | 0 | half-sine pulse (default) |
| F_peak_max | 1600 | about 2x body weight (80 kg rider) |
| v_foot_max | 3.0 | upper bound on foot-2 speed for optimization |
| t0 | 0.0 | start |
| tf | 1.2 | ollie airtime is about 0.4-0.6 s; margin for landing |
| dt | 0.0005 | below 1e-3 to resolve short impacts; reduce if impacts are missed |
| x_A0 | 0.0 | board centered at the origin |
| y_A0 | 0.0733 | from geometry: y_A0 = clearance - min(phi1..10 at y_A=0). For 2.0 mm the script gives 0.072604; the csv value 0.0733 gives 2.70 mm on the rear-wheel bottom (phi2), within the 1-5 mm target, so it was kept |
| theta_A0 | 0.002 | nearly level; the tiny nose-up tilt makes the rear wheel 0.84 mm lower than the front, so the first ground contact is unique (rear wheel, the pop pivot) |
| x_B0 | 0.18 | foot 2 just behind the front truck (l1 = 0.21), the usual ollie front-foot position |
| y_B0 | 0.16 | foot bottom at 0.12 m, deck top at about 0.0974 m: 22.6 mm gap (phi11/12) |
| xdot_A0, ydot_A0, thetadot_A0 | 0 | board at rest |
| xdot_B0 | 1.0 | forward slide toward the nose; the foot's leading edge (x = 0.23) reaches the nose start (x = 0.32) after about 0.09 s, after the 0.04 s pop, so it meets the rising nose/deck |
| ydot_B0 | 0.0 | no initial vertical speed; gravity closes the 22.6 mm gap in about 68 ms while the nose rises after the pop, so the foot meets the deck/nose rather than missing it |

## VERIFY / sign decisions

1. **theta_T < 0 (-0.30 rad).** Under `g_AT1 = T(-l2,h1)·R(theta_T)·T(-l3,0)` the tip is at `(-l2 - l3 cos θ, h1 - l3 sin θ)` in {A}; under `g_AT2 = T(l2,h1)·R(-theta_T)·T(l3,0)` it is at `(l2 + l3 cos θ, h1 - l3 sin θ)`. Both rise above the deck bottom only for sin θ < 0. With θ = -0.30, {T1} is at the upper-left tail tip (-0.3965, 0.1080) and {T2} at the upper-right nose tip (0.3964, 0.1096), both above the deck and outboard of the wheels (plot and script checks). Transform factor order and signs kept as written.
2. **Wheel offset `h1 - h2`: kept.** The deck bottom is at y = +h1 in {A}; wheel centers are h2 below it. Plot confirms the wheels are below the deck.
3. **h1 = -ybar** (now as in the brief). ybar = -0.011816 (COM below the deck bottom), h1 = +0.011816 m.
4. **Tail terms use sin(-theta_T)** (positive), as in the corrected brief; M_tail (both tails) is split as M_tail/2 per tail in I_zz, so the deck mass in I_zz sums to M_B.
5. **First-contact uniqueness:** phi2 = 2.70 mm < phi4 = 3.54 mm (rear wheel first). The pop rotates the board nose-up, which drives the rear wheel down further.

## Remaining issues / flags

- **r6/r7 and phi13-16 x-ranges.** In the T1 frame the tail's top surface is local y = w, and the top corner at the tip is `[0, w]`. The brief's `r6 = [-w sinθ, w cosθ]` is instead the point w *vertically above* the tip in the deck-aligned direction (R(-θ)·[0,w]), and the active-range bounds `±w sinθ` carry the same rotation. Now that the phi13-16 threshold is `w` (local y), these are slightly inconsistent (differences < 4 mm). Implemented exactly as written; not changed.
- **Forcing vs. contact model:** contacts are elastic impacts only (no sustained normal force). The half-sine impulse 2/π·F_peak·t_push = 20.4 N·s on a 2.5 kg board may drive the tail/rear wheel into repeated rapid impacts (chatter). Downstream may need a smaller F_peak/t_push or smaller dt near the pop.

## Sanity-check output (python3 param_check.py)

```
=== Derived ===
M_flat   =  1.120000
M_tail   =  0.280000
h_b      =  0.008364
ybar     = -0.011816
h1       =  0.011816
M_tot    =  2.500000
I_zz     = 0.124852 kg m^2
h1 > 0: True
y_A0 from geometry (clearance 2.0 mm) = 0.072604  (csv: 0.073300)

=== phi at t0 ===
x_AB=0.18017, x_T1B=0.53581, x_T2B=-0.19156
phi 1 =  0.029642  [active]
phi 2 =  0.002696  [active]
phi 3 =  0.030590  [active]
phi 4 =  0.003536  [active]
phi 5 =  0.084476  [active]
phi 6 =  0.107965  [active]
phi 7 =  0.117882  [active]
phi 8 =  0.085756  [active]
phi 9 =  0.109550  [active]
phi10 =  0.119441  [active]
phi11 =  0.022624  [active]
phi12 =  0.022424  [active]
phi13 =  0.183450  [inactive]
phi14 =  0.154089  [inactive]
phi15 =  0.047456  [inactive]
phi16 =  0.077199  [inactive]
lowest ground phi: phi2 = 0.002696, next phi4 = 0.003536

=== geometry ===
A  : ( 0.0000,  0.0733)
w1 : (-0.2099,  0.0297)
w2 : ( 0.2101,  0.0305)
T1 : (-0.3965,  0.1080)
T2 : ( 0.3964,  0.1096)
B  : ( 0.1800,  0.1600)
T1 left of rear wheel: True
T1 above deck bottom (tail kicks up): True
T2 right of front wheel: True
T2 above deck bottom (nose kicks up): True
wheels below deck: True
foot above deck: True

plot saved: /Users/josephmongane/Documents/GitHub/ME 314/Machine-Dynamics-Final-Project/plots/param_geometry_t0.png
ALL CHECKS PASS
```
