# Parameter notes (Subagent 0)

All values in `param.csv` (SI). Checked with `python3 param_check.py`: push + gravity, Euler at dt = 5e-4, one elastic impact at the first ground contact (`v+ = v- - 2 (J v-)/(J M^-1 J^T) M^-1 J^T`), then free flight until foot 2 reaches the deck top.

| Group | Values |
|---|---|
| Deck | w 0.012, b 0.18, l1 0.21, l2 0.32, l3 0.08, theta_T -0.30 (length ~0.80 m) |
| Trucks/wheels | h2 0.055, d 0.054, M_T 0.35, M_w 0.2 |
| Masses | M_B 1.2 (M_tot 2.30), I_zz 0.1141, h1 0.0136 |
| Foot 2 | M_foot 5.0, w_f 0.10, h_f 0.08 |
| Push | F_peak 60 N (half-sine, F_shape 0), t_push 0.03 s |
| Time | t0 0, tf 1.2, dt 5e-4 |
| Board IC | x_A0 0, y_A0 0.205, theta_A0 0.45 (tail down); xdot 0, ydot 0.4, thetadot 2.0 |
| Foot IC | x_B0 -0.07, y_B0 0.41, xdot_B0 0.5, ydot_B0 0 |

Lowest wheel (id 2) starts 0.052 m above the ground. The small upward ydot_A0 and tail-down thetadot_A0 replace most of the force: the tail reaches the ground with a gentle push, and the pop gives enough rise for the board to level out.

## Check results
- First ground contact: **id 6 (tail tip bottom) at t = 0.0405 s**, after the push ends (0.03 s).
- Spin at the strike: thetadot_A = +5.68 rad/s before, **-4.35 rad/s after** (the earlier tuning gave ~50 rad/s).
- Foot 2 reaches the deck top at **t = 0.141 s**, at the top of the board's rise (ydot_A = -0.03 m/s).
- Board at landing: **theta_A = +0.186 rad, thetadot_A = -4.35 rad/s**, y_A = 0.247 m; foot x - x_A = +0.005 m (board frame).

All task 3-5 targets pass. Plot: `plots/param_geometry.png` (t = 0, strike, foot landing).
