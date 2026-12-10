# Parameter notes (Subagent 0): ollie retune

All values in `param.csv` (SI). Checked with `python3 param_check.py`: board (3 DOF) + foot (2 DOF), push + gravity, RK4 at dt = 5e-4; elastic tail strike; plastic foot impacts on the deck/tail/nose tops, re-applied every step (resting, frictionless); run to the board's next ground contact.

| Group | Values |
|---|---|
| Deck | w 0.012, b 0.18, l1 0.21, l2 0.32, l3 0.08, theta_T -0.30 (length ~0.80 m) |
| Trucks/wheels | h2 0.055, d 0.054, M_T 0.35, M_w 0.2 |
| Masses | M_B 1.2 (M_tot 2.30), I_zz 0.1141, h1 0.0136 |
| Foot 2 | M_foot 3.38, w_f 0.10, h_f 0.08 |
| Push | F_peak 140 N (half-sine, F_shape 0), t_push 0.006 s |
| Time | t0 0, tf 1.2, dt 5e-4 |
| Board IC | x_A0 0, y_A0 0.281, theta_A0 0.857 (tail down, lowest wheel 0.075 m up); xdot 0, ydot 0.29, thetadot 2.8 |
| Foot IC | x_B0 -0.1997, y_B0 0.2026 (along deck -0.19 m = -0.59 l2, 1.0 cm gap); xdot_B0 3.05, ydot_B0 3.6 |

## Check results
- Tail strike: **id 6 (tail tip bottom) at t = 0.0070 s** (push ends 0.006 s), theta_A 0.882, thetadot_A +4.14 -> **-0.99 rad/s**.
- Foot contact: **t = 0.0250 s, theta_A = 0.864 rad** (> pi/4), thetadot_A -0.35 after the impact.
- Slide (gap <= 1 mm): x_AB -0.085 -> +0.025, **0.111 m in 0.028 s**, thetadot_A = -0.35 rad/s throughout.
- A second foot impact at t ~ 0.141 s drives the nose further down.
- Next ground contact: tail tip (id 6) at t = 0.1875 s, **theta_A = 0.741 rad** (< pi/4).
- **W = 0.452 J, E_loss = 0.489 J** (8% apart).
- All hard targets (a)-(f) and both soft targets pass at dt = 5e-4, 2.5e-4 and 1e-4 (slide 0.111-0.116 m).

## Contact caveat for (e)
Exact sliding contact cannot last here. In free flight gravity cancels between foot and board, and the foot's normal acceleration relative to the deck is
`N (1/M_foot + 1/M_tot + x^2/I_zz) - 2 thetadot_A xdot_AB + thetadot_A^2 y_AB`.
With thetadot_A < 0 (target f) and xdot_AB > 0 (target e), every term is >= 0, so the foot lifts off right after each plastic impact and the "slide" carries no normal force. The check counts the foot as in contact while its gap is <= TOL = 1 mm (max gap 0.98 mm). Margins are thin: strike only ~1 ms after the push, slide only 0.011 m over 0.1 m.
