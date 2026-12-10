# Subagent C: Animation and Plots (`animate.ipynb`)

This brief is self-contained. You do not need any other file in `Agents/`.

## Inputs
- `animate.ipynb`: the sample `animate` function. Keep its library (plotly) and its frame-stepping approach.
- `param.csv`
- `traj.csv`: columns `t,x_A,y_A,theta_A,x_B,y_B,xdot_A,ydot_A,thetadot_A,xdot_B,ydot_B,F,impact_id`. `impact_id` is 0 with no impact, otherwise 1–16:
  - 1–4: wheels
  - 5–7: tail
  - 8–10: nose
  - 11–16: foot on the board
- `notes/model_notes.md`: the run status, and any geometry change the simulation made. Use those changes.

## Geometry
`q = [x_A, y_A, theta_A, x_B, y_B]`: the board COM pose {A} and the foot center {B}. Foot 2 is a `w_f × h_f` rectangle with no rotation. `T(x,y)` is a translation and `R(θ)` a rotation (4×4 planar SE(3)).
```
M_flat = M_B*l2/(l2+l3)        M_tail = M_B*l3/(l2+l3)
h_b  = [M_tail*((l3/2)*sin(-theta_T) + w/2) + M_flat*(w/2)] / M_B
h1   = -[M_B*h_b - 2*M_T*(h2/2) - 2*M_w*h2] / (M_B + 2*M_T + 2*M_w)    # deck bottom above {A}

g_sA  = T(x_A, y_A) R(theta_A)
g_Aw1 = T(-l1, h1-h2)    g_Aw2 = T(l1, h1-h2)                                   # wheel centers
g_AT1 = T(-l2, h1) R(theta_T) T(-l3, 0)    g_AT2 = T(l2, h1) R(-theta_T) T(l3, 0)   # tail and nose tips
```
- **Deck:** a rectangle from x = −l2 to l2 and y = h1 to h1 + w, in {A}.
- **Tail and nose:** strips of thickness `w`, running from the tip (local x = 0) to the bend. The bend is at x = l3 in {T1} and at x = −l3 in {T2}.
- **Trucks and wheels:** each truck is a line from the deck bottom to the wheel center. Each wheel is a diamond of width `d`.

## Notebook (`animate.ipynb`)
Keep it short: plain code. Load the CSVs with `np.genfromtxt`.
1. **`animate_skate(param, traj, speed=0.25, fps=60)`** returns a plotly figure.
   - **Draw:**
     - the board outline, transformed by `g_sA`
     - the foot rectangle
     - the ground line
     - a simple downward arrow at {T1} while `F > 0`
   - **Do not draw:** impact markers, flashes, stars or labels.
   - **Layout:**
     - equal aspect ratio
     - a fixed window around the board's motion; let the foot leave the window if it falls far
     - `animate_skate(param, traj, speed=0.25, fps=60)`: 60 frames per second of playback in 0.25× slow motion, so a 1.2 s run plays over about 5 s with about 300 frames
     - Play/Pause buttons
   - Save the figure with `fig.write_html("plots/skate.html")`. Don't rely on `fig.show()`.
2. **`plots/geometry_t0.png`**: a static matplotlib drawing of the board and foot at t = 0, with the frame origins {A}, {w1}, {w2}, {T1}, {T2} and {B} marked.
3. **Trajectory plots** in `plots/`:
   - `traj_config.png`: `x_A, y_A, theta_A, x_B, y_B` against t
   - `traj_velocity.png`: the matching velocities
   - `traj_force.png`: `F(t)`
   - `traj_paths.png`: the board COM, tail-tip and nose-tip paths in the x–y plane

   On the time plots, mark the impacts with thin grey vertical lines only (no labels).
4. **Key numbers:** one short markdown cell with:
   - peak `y_A`
   - hang time (from the first tail impact, id 5–7, to the next ground impact, ids 1–10)
   - the time foot 2 lands on the board (first id 11–16), and how long it stays in contact (foot impacts are plastic, so it rests or slides on the board)
   - the number of impacts

To run the notebook headless, use `python3 run_nb.py animate.ipynb`.

## Do not
- Recompute the dynamics.
- Edit `param.csv`, `traj.csv` or `notes/`.
