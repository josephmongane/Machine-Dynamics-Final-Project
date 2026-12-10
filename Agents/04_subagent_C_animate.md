# Subagent C: Animation and Trajectory Plots (`animate.ipynb`)

## Read first
- `00_shared_system_spec.md` §2, §3 (frames and geometry), §8 (contact point locations) and §9 (file contracts)
- **The existing sample code in `animate.ipynb`.** Read the provided `animate` function, learn how it draws and steps through frames (e.g. plotly or matplotlib animation), and keep that approach.
- `param.csv` and `traj.csv`

## Tasks

1. **Rewrite the animate function** as `animate_skate(param, traj, speed=1.0, save_path=None)`:
   - Compute the geometry **numerically** from `param` (with `h1` from the spec's COM formula). Build the board outline in frame {A}: the flat deck rectangle, both angled tails, two truck blocks and two diamond wheels (corner-to-corner width `d`). At each frame, transform the outline into {s} with `g_sA(x_A, y_A, theta_A)`.
   - Draw the foot as a `w_f × h_f` rectangle centered at `(x_B, y_B)`, with no rotation.
   - Draw the ground line y = 0.
   - Show a downward arrow at the tail tip {T1} while `F > 0`, scaled to `F / F_peak`.
   - Briefly highlight (e.g. color flash) the contact point on any frame where `impact_id ≠ 0`, and label it with the case number.
   - Use an equal aspect ratio and a fixed axis window that contains the full motion.
   - Subsample frames so playback runs close to real time × `speed`.
2. **Before animating**, draw a static frame at t = 0 with every frame origin ({A}, {w1}, {w2}, {T1}, {T2}, {B}) and contact points r1–r9 marked. This lets someone check the geometry by eye. Save it as `plots/geometry_t0.png`.
3. **Animate** the run from `traj.csv`. Save it to `plots/skate.gif` or `.html`, whichever the sample code's library supports.
4. **Trajectory plots**, saved to `plots/traj_*.png`:
   - `x_A, y_A, theta_A` against time, and `x_B, y_B` against time
   - The velocities, the same way
   - Foot-1 force `F(t)`
   - The board COM path `(x_A, y_A)` in the plane, plus the paths of the tail tip and nose tip
   - On every time plot, vertical markers at impact times, labeled with impact_id
5. **Key numbers**, printed and saved as a markdown cell: peak `y_A`, peak height of the lowest board point, hang time (from the pop impact to the next ground contact), board rotation at peak height, and the list of impacts.

## Deliverables
- `animate.ipynb`, which runs top to bottom without errors
- `plots/geometry_t0.png`, `plots/skate.gif` (or `.html`), `plots/traj_*.png`

## Do not
- Recompute the dynamics. Only visualize `traj.csv`.
- Change `param.csv` or `traj.csv`.
