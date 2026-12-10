# Parameter notes (Subagent 0)

All values in `param.csv` (SI). Checked with `python3 param_check.py` (free flight, push + gravity, no contacts, Euler, dt = 5e-4).

| Group | Values |
|---|---|
| Deck | w 0.012, b 0.18, l1 0.21, l2 0.32, l3 0.08, theta_T -0.30 (length ~0.80 m) |
| Trucks/wheels | h2 0.055, d 0.054, M_T 0.35, M_w 0.2 |
| Masses | M_B 1.2 (M_tot 2.30), I_zz 0.1141, h1 0.0136 |
| Foot 2 | M_foot 5.0, w_f 0.10, h_f 0.08 |
| Push | F_peak 1200 N (half-sine, F_shape 0), t_push 0.05 s |
| Time | t0 0, tf 1.2, dt 5e-4 |
| Board IC | x_A0 0, y_A0 0.229, theta_A0 0.20 (tail down), velocities 0 |
| Foot IC | x_B0 -0.15, y_B0 0.60, xdot_B0 0.6, ydot_B0 0 |

Lowest wheel starts 0.12 m above the ground; foot bottom starts ~0.3 m above the deck.

## Check results
- First ground contact: **id 6 (tail tip bottom) at t = 0.0215 s** (rear wheel id 2 is ~1 cm off the ground then). Board at strike: y_A 0.180, theta_A 0.566.
- Foot 2 vs. deck top, literal free flight: t = 0.0525 s, x - x_A = +0.302. This passes but is an artifact: with no contacts the board keeps spinning (~50 rad/s) after the strike and sweeps into the foot.
- Foot 2 vs. deck top with the board held at its strike pose: **t = 0.265 s, x - x_A = +0.027**. This is the more realistic landing estimate.

Plot: `plots/param_geometry.png` (t = 0 and tail strike).
