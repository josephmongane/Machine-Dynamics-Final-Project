# param_notes.md — Subagent 0 (parameters, forcing, initial conditions)

All values in SI (m, kg, s, N, rad). Source of truth: `param.csv`. Sanity check: `python3 param_check.py` (writes `plots/param_geometry_t0.png`).

## Values and justification

| name | value | justification |
|---|---|---|
| w | 0.012 | 7-ply maple deck is about 11–13 mm thick |
| l1 | 0.21 | axle-to-axle about 0.42 m on a street board (wheelbase about 14.25 in plus truck offset) |
| l2 | 0.32 | flat half-length; 2(l2+l3) = 0.80 m total length |
| l3 | 0.08 | tail/nose kick length is about 7–9 cm |
| h2 | 0.055 | deck bottom to axle for a mid-height truck |
| d | 0.054 | 54 mm street wheel (diamond corner to corner = diameter) |
| theta_T | -0.30 | 17.2 deg kick. **Negative** so the tail/nose rise under the given transforms (see VERIFY) |
| M_B | 1.4 | an 8.0 x 32 in deck weighs about 1.3–1.5 kg |
| M_T | 0.35 | one truck (with hardware) |
| M_w | 0.2 | one planar wheel = a pair of about 0.1 kg wheels (bearings included) |
| M_foot | 5.0 | effective mass of foot and lower leg (foot about 1.1 kg, shank about 3.5 kg, plus some coupling to the thigh). Midrange of 3–8 kg |
| h_f | 0.08 | foot block height |
| w_f | 0.10 | ball-of-foot contact patch |
| g | 9.81 | gravity |
| F_peak | 800 | about 1x body weight for an 80 kg rider, low end of the 600–1200 N range (see caveat below) |
| t_push | 0.04 | a pop is a sharp stomp of tens of ms |
| F_shape | 0 | half-sine pulse (default) |
| F_peak_max | 1600 | about 2x body weight (80 kg) |
| v_foot_max | 3.0 | upper bound on foot-2 speed for optimization |
| t0 | 0.0 | start |
| tf | 1.2 | ollie airtime is about 0.4–0.6 s; leaves margin for landing |
| dt | 0.0005 | below 1e-3 to resolve short impacts; reduce if impacts are missed |
| x_A0 | 0.0 | board centered at origin |
| y_A0 | 0.0733 | computed: lowest ground point (rear-wheel bottom, phi2) at 2.0 mm clearance for theta_A0 = 0.002 (geometry value 0.073256, rounded up) |
| theta_A0 | 0.002 | nearly level; the tiny nose-up tilt puts the rear wheel 0.84 mm lower than the front wheel, so the first ground contact is unique (rear wheel, which is also the pop pivot) |
| x_B0 | 0.18 | foot 2 just behind the front truck (l1 = 0.21), its usual ollie position |
| y_B0 | 0.16 | foot bottom 0.12 m, deck top about 0.0965 m: 23 mm gap (phi11/12 about 0.023) |
| xdot_A0, ydot_A0, thetadot_A0 | 0 | board at rest |
| xdot_B0 | 1.0 | forward slide toward the nose. The foot reaches the nose start (x = 0.32) after about 0.09 s, after the 0.04 s pop, so it meets the rising nose/deck |
| ydot_B0 | 0.0 | no initial vertical speed. Gravity closes the 23 mm gap in about 70 ms while the nose rises after the pop, so the foot meets the deck/nose and does not miss it |

## VERIFY / sign decisions

1. **theta_T sign: negative (-0.30 rad).** Under `g_AT1 = T(-l2,h1)·R(theta_T)·T(-l3,0)` the tip is at `(-l2 - l3 cos θ, h1 - l3 sin θ)` in {A}. Under `g_AT2 = T(l2,h1)·R(-theta_T)·T(l3,0)` it is at `(l2 + l3 cos θ, h1 - l3 sin θ)`. Both rise above the deck bottom only if sin θ < 0. With θ = -0.30, {T1} is at the upper-left tail tip and {T2} at the upper-right nose tip (checked in the plot). The transform factor order and signs in the brief are kept as written; only the sign of theta_T was chosen.
2. **Wheel offset `h1 - h2`: kept.** With the deck bottom at y = +h1 in {A}, the wheel centers are h2 below the deck bottom. Plot confirms the wheels are below the deck.
3. **h1 = -ybar (sign flip relative to the brief's "h1 = ybar").** The ybar formula measures COM height from the deck bottom, up positive (trucks at -h2/2, wheels at -h2). It gives ybar = -0.01116 (COM below the deck). Every frame and inertia term puts the deck bottom at +h1 *above* {A}, so the consistent value is h1 = -ybar = +0.01116 m. Downstream agents must use h1 = -ybar (positive), not ybar.
4. **theta_T inside the COM/inertia formulas.** The `l3*sin(theta_T)` (h_b) and `(l3/2)*sin(theta_T)` (I_zz) terms are tail *heights*, so with theta_T < 0 they are evaluated with |theta_T| (that is, -sin(theta_T)). Otherwise the tail mass would be placed below the deck.
5. **First-contact uniqueness:** theta_A0 = 0.002 rad gives phi2 = 2.04 mm < phi4 = 2.88 mm. Also, the pop force at T1 rotates the board nose-up, which lowers the rear wheel further.

## Issues found in the brief (not changed, flagged)

- **M_tail double count:** `M_tail = M_B*l3/(l2+l3)` with `M_flat + M_tail = M_B`, so M_tail is the mass of *both* tails. The I_zz expression multiplies it by 2 ("each tail x2"), giving a total deck mass of 1.68 kg instead of 1.4. I_zz by the brief = 0.16117 kg m²; mass-consistent (M_tail/2 per tail) = 0.12485 kg m². The h_b formula also uses M_tail once for the combined tail, which is consistent with M_tail being both tails.
- **Tail COM height in h_b:** uses `l3*sin(theta_T)` (tip height). The tail centroid is at `(l3/2)*sin|θ| + w/2`. Kept as written (h1 = 11.16 mm). Using the centroid would change h1 by about 1.6 mm.
- **phi13–16 thresholds `w*cos(theta_T)`:** in the T1/T2 frames the tail top surface is at local y = w, so the threshold should arguably be `w`. The difference is about 0.5 mm. The x-range `±w*sin(theta_T)` and r6/r7 also mix in a theta_T rotation that looks like it came from expressing the points in a deck-aligned frame. Kept as written.
- **Forcing vs. contact model:** there is no sustained ground normal force (contacts are elastic impacts only). The half-sine impulse ∫F dt = 2/π·F_peak·t_push = 20.4 N·s against a 2.5 kg board will drive the tail/rear wheel into the ground repeatedly, possibly causing rapid impact chatter. Downstream may need a smaller F_peak/t_push or a smaller dt near the pop.

## Sanity-check output (python3 param_check.py)

```
=== Derived ===
M_flat   =  1.120000
M_tail   =  0.280000
h_b      =  0.009528
ybar     = -0.011164
h1       =  0.011164
M_tot    =  2.500000
I_zz (brief formula, M_tail per tail)     = 0.161170 kg m^2
I_zz (M_tail/2 per tail, mass-consistent) = 0.124854 kg m^2
h1 > 0: True
y_A0 from geometry (clearance 2.0 mm) = 0.073256  (csv: 0.073300)

=== phi at t0 ===
x_AB=0.18017, x_T1B=0.53562, x_T2B=-0.19137
phi 1 =  0.028990  [active]
phi 2 =  0.002044  [active]
phi 3 =  0.029938  [active]
phi 4 =  0.002884  [active]
phi 5 =  0.083824  [active]
phi 6 =  0.107313  [active]
phi 7 =  0.117230  [active]
phi 8 =  0.085104  [active]
phi 9 =  0.108899  [active]
phi10 =  0.118789  [active]
phi11 =  0.023276  [active]
phi12 =  0.023076  [active]
phi13 =  0.184609  [inactive]
phi14 =  0.155248  [inactive]
phi15 =  0.048614  [inactive]
phi16 =  0.078358  [inactive]
lowest ground phi: phi2 = 0.002044, next phi4 = 0.002884

=== geometry ===
A  : ( 0.0000,  0.0733)
w1 : (-0.2099,  0.0290)
w2 : ( 0.2101,  0.0299)
T1 : (-0.3965,  0.1073)
T2 : ( 0.3964,  0.1089)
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
