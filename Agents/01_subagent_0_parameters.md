# Subagent 0: Parameters, Forcing, Initial Conditions

## Read first
`00_shared_system_spec.md`, especially §2 (parameters), §6 (forcing) and §9 (the `param.csv` contract).

## Goal
Choose a physically realistic set of parameters, a foot-1 forcing function, simulation timing and initial conditions. Write them all to **`param.csv`** in exactly the format of §9.

## Tasks

1. **Board geometry.** Use a real street skateboard (about 80 cm long, 20 cm wide; the model is planar, so width only matters for mass). Starting points, all adjustable:
   - `2*(l2 + l3) ≈ 0.80 m`, with `l3 ≈ 0.07–0.09 m` and `theta_T ≈ 15–20°` (in radians, with the sign that makes the tail kick *up* under the spec's transform convention).
   - `w ≈ 0.012 m`, `l1 ≈ 0.20–0.23 m`, `h2 ≈ 0.05–0.06 m`, `d ≈ 0.052–0.056 m`.
2. **Masses.** Deck `M_B ≈ 1.2–1.6 kg`, truck `M_T ≈ 0.3–0.4 kg`, wheel `M_w ≈ 0.1–0.2 kg` (each wheel in the plane stands for a pair). For `M_foot`, use the effective mass of a sliding foot and lower leg, roughly **3–8 kg**. State your assumption.
3. **Foot dimensions.** `w_f ≈ 0.10 m` (the contact patch at the ball of the foot), `h_f ≈ 0.08 m`.
4. **Forcing F(t)** for foot 1:
   - Default: a half-sine pulse, `F(t) = F_peak*sin(pi*t/t_push)` for `0 ≤ t ≤ t_push`, and 0 afterward (`F_shape = 0`).
   - Reasonable starting values: `F_peak ≈ 600–1200 N` (about 1–1.5× body weight) and `t_push ≈ 0.03–0.08 s`.
   - Also record a physical **upper bound** for use in later optimization: `F_peak_max` (about 2× body weight) and `v_foot_max` (about 3 m/s). Add them as extra rows.
5. **Initial conditions.**
   - The board is level or nearly so (`theta_A0 ≈ 0`) and lifted slightly so that **every ground φ is > 0 at t0**, with a small clearance (about 1–5 mm). Only one contact may happen first, as in the proposal. Compute `y_A0` from the geometry rather than guessing it: the lowest wheel point must sit just above y = 0.
   - Foot 2 starts above the board near the front truck. It must be clear of the deck (φ11–φ16 above threshold), positioned so the rising nose/deck will meet it after the pop.
   - Initial board velocities are 0. Give foot 2 a velocity directed forward and slightly up or down (e.g. `xdot_B0 ≈ 1.0`, `ydot_B0 ≈ 0`), and justify your choice.
6. **Timing.** `t0 = 0` and `tf ≈ 1.0–1.5 s` (long enough for the board to land). Keep `dt ≤ 1e-3`, and smaller if impacts are missed.
7. **Sanity check** in a short script or notebook cell. With your values:
   - Compute `h1` from the COM formula and confirm it is positive and sensible.
   - Evaluate all 16 φ at the initial condition and confirm that none is in penetration.
   - Print `M_tot`, `I_zz`, `h1` and the φ values.

## Deliverables
- `param.csv` in the format of §9, SI units.
- A short `param_notes.md` that lists each value with a one-line justification, together with the output of the sanity check.

## Do not
- Change the names or order of columns that other subagents depend on.
- Choose initial conditions that start any contact in penetration.
