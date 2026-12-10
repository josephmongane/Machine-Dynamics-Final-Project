# Parameter notes (Subagent 0)

All values in `param.csv` (SI). Checked with `python3 param_check.py`: board (3 DOF) + foot (2 DOF), push + gravity, RK4 at dt = 5e-4; elastic tail strike, plastic foot-deck impact (`E_loss = (J v-)^2 / (2 J M^-1 J^T)`), then run to the board's next ground contact.

| Group | Values |
|---|---|
| Deck | w 0.012, b 0.18, l1 0.21, l2 0.32, l3 0.08, theta_T -0.30 (length ~0.80 m) |
| Trucks/wheels | h2 0.055, d 0.054, M_T 0.35, M_w 0.2 |
| Masses | M_B 1.2 (M_tot 2.30), I_zz 0.1141, h1 0.0136 |
| Foot 2 | M_foot 6.0, w_f 0.10, h_f 0.08 |
| Push | F_peak 30 N (half-sine, F_shape 0), t_push 0.03 s |
| Time | t0 0, tf 1.2, dt 5e-4 |
| Board IC | x_A0 0, y_A0 0.205, theta_A0 0.45 (tail down); xdot 0, ydot 0.4, thetadot 2.0 |
| Foot IC | x_B0 -0.07, y_B0 0.42, xdot_B0 0.5, ydot_B0 0.15 (up and forward) |

Retune: F_peak 60 -> 30, M_foot 5 -> 6, y_B0 0.41 -> 0.42, ydot_B0 0 -> 0.15. Lowest wheel starts 0.052 m up.

## Check results
- Tail strike: **id 6 (tail tip bottom) at t = 0.0535 s**, after the push ends (0.03 s). thetadot_A = +3.85 -> -3.09 rad/s.
- Foot impact: **t = 0.181 s**, board airborne (next ground contact: id 4 at t = 0.2585 s).
- Board at foot impact: y_A = 0.204, ydot_A = -0.62, **theta_A = +0.234 rad**, thetadot_A = -3.09; foot x - x_A = +0.039 m (board frame).
- **W = 0.542 J, E_loss = 0.553 J, (W - E_loss)/W = -0.020.**
- Result unchanged at dt = 1e-4 and 2.5e-4.

All hard targets (a)-(d) and all soft targets pass. Plot: `plots/param_geometry.png` (t = 0, strike, foot impact).

The full simulation adds resting-contact losses after the first foot impact (sliding, later deck contacts); this check covers only the first plastic impact, per the brief.
