# Subagent C: Animation and Trajectory Plots (`animate.ipynb`)

This brief is self-contained. You do not need any other file in `Agents/`.

## Inputs
- This brief: the geometry you need is below.
- **The existing sample code in `animate.ipynb`.** Read the provided `animate` function, learn how it draws and steps through frames (e.g. plotly or matplotlib animation), and keep that approach.
- `param.csv`: all parameter values, loaded by name.
- `traj.csv`: the simulated trajectory (format below).
- `notes/model_notes.md`: the simulation author's final decisions on uncertain geometry (frame transforms, sign of `theta_T`, nose contact points). Where it differs from this brief, **use `notes/model_notes.md`** so the drawing matches what was simulated. Check its **Run status** line. If the simulation timed out, `traj.csv` ends before `tf`: animate what is there, and note the truncation in the plot titles and the key-numbers cell (the hang time may be undefined).

## Project context
ME 314 final project: a planar (x–y) simulation of a skateboard **pop and slide**.
- **Board**: a rigid body made up of a flat deck, two angled tails (tail and nose), two trucks and two wheels. Draw each wheel as a **diamond**.
- **Foot 1**: not a body. A downward force `F(t)` at the tail tip {T1}, active on `[0, t_push]` (the "pop").
- **Foot 2**: a `w_f × h_f` rectangle, translation only (no rotation), that hits the top of the board (the "slide").
- Gravity points in −y; the ground is y = 0 in the world frame {s}.
- Configuration: `q = [x_A, y_A, theta_A, x_B, y_B]`. `x_A, y_A, theta_A` is the pose of board frame {A} (the board COM) in {s}; `x_B, y_B` is the center of the foot block.

## Geometry

### Parameters (names as in `param.csv`)
| Name | Meaning |
|---|---|
| `w` | deck thickness |
| `l1` | horizontal distance from {A} to each wheel/truck center |
| `l2` | half-length of the flat deck (from {A} to the start of the tail bend) |
| `l3` | length of each angled tail |
| `h2` | truck height (deck bottom to wheel center) |
| `d` | wheel diamond width (corner to corner) |
| `theta_T` | tail/nose kick angle relative to the deck |
| `M_B`, `M_T`, `M_w` | deck, one truck, one wheel mass (needed only for h1) |
| `h_f`, `w_f` | height and width of the foot block |
| `F_peak, t_push` | forcing peak and duration (for the force arrow) |

### h1 (vertical offset from {A} up to the deck bottom)
```
M_flat = M_B * l2/(l2+l3)      M_tail = M_B * l3/(l3+l2)
h_b    = [M_tail*((l3/2)*sin(-theta_T) + w/2) + M_flat*(w/2)] / M_B   # tail centroid height; theta_T < 0
h1     = -[M_B*h_b - 2*M_T*(h2/2) - 2*M_w*h2] / (M_B + 2*M_T + 2*M_w)   # positive: COM lies below the deck bottom
```
So in {A}: the deck bottom is at y = h1, the deck top at y = h1 + w, and it spans x ∈ [−l2, l2].

### Frames (planar SE(3), 4×4)
`T(x,y)` is a pure translation, `R(θ)` a rotation about z.
- `g_sA = T(x_A, y_A) · R(theta_A)`, `g_sB = T(x_B, y_B)`
- Wheel centers: `g_Aw1 = T(-l1, h1 - h2)` (rear), `g_Aw2 = T(+l1, h1 - h2)` (front). Each truck is a block from the deck bottom down to the wheel center.
- Tail tip (upper left): `g_AT1 = T(-l2, h1) · R(theta_T) · T(-l3, 0)`. Nose tip (upper right): `g_AT2 = T(+l2, h1) · R(-theta_T) · T(+l3, 0)`. Each tail is a strip of length `l3` and thickness `w` from the end of the flat deck to its tip.
- `g_sX = g_sA · g_AX`

### Contact points (homogeneous, in local frames)
```
Wheel diamond (frame w_i):  r1 = [0, -d/2, 0, 1] (bottom)  r2 = [-d/2, 0, 0, 1] (left)  r3 = [d/2, 0, 0, 1] (right)
Tail (frame T1):            r4 = [l3, 0, 0, 1]   r5 = [0, 0, 0, 1]
                            r6 = [-w*sin(theta_T), w*cos(theta_T), 0, 1]
                            r7 = [ w*sin(theta_T), w*cos(theta_T), 0, 1]
Foot (frame B):             r8 = [ w_f/2, -h_f/2, 0, 1]   r9 = [-w_f/2, -h_f/2, 0, 1]
```

### Impact IDs (which point to highlight)
| impact_id | Contact point |
|---|---|
| 1 | rear wheel r2 (left corner) on ground |
| 2 | rear wheel r1 (bottom) on ground |
| 3 | front wheel r3 (right corner) on ground |
| 4 | front wheel r1 (bottom) on ground |
| 5, 6, 7 | tail r4, r5, r6 (frame T1) on ground |
| 8, 9, 10 | nose −r4 (mirrored), r5, r7 (frame T2) on ground |
| 11, 12 | foot r9, r8 on deck top |
| 13, 14 | foot r8, r9 on tail top |
| 15, 16 | foot r8, r9 on nose top |

Ground impacts are 1–10; the **pop** is the first tail-ground impact (5–7).

## Input contract: `traj.csv`
```
t,x_A,y_A,theta_A,x_B,y_B,xdot_A,ydot_A,thetadot_A,xdot_B,ydot_B,F,impact_id
```
`F` is the foot-1 force at that step. `impact_id` is 0 with no impact, 1–16 when an impact update was applied on that step.

## Tasks

1. **Rewrite the animate function** as `animate_skate(param, traj, speed=1.0, save_path=None)`:
   - Compute the geometry **numerically** from `param`. Build the board outline in frame {A}: the flat deck rectangle, both angled tails, two truck blocks and two diamond wheels (corner-to-corner width `d`). At each frame, transform the outline into {s} with `g_sA(x_A, y_A, theta_A)`.
   - Draw the foot as a `w_f × h_f` rectangle centered at `(x_B, y_B)`, with no rotation.
   - Draw the ground line y = 0.
   - Show a downward arrow at the tail tip {T1} while `F > 0`, scaled to `F / F_peak`.
   - Briefly highlight (e.g. color flash) the contact point on any frame where `impact_id ≠ 0`, and label it with the case number.
   - Use an equal aspect ratio and a fixed axis window that contains the full motion.
   - Subsample frames so playback runs close to real time × `speed`.
2. **Before animating**, draw a static frame at t = 0 with every frame origin ({A}, {w1}, {w2}, {T1}, {T2}, {B}) and contact points r1–r9 marked, so someone can check the geometry by eye. Save it as `plots/geometry_t0.png`.
3. **Animate** the run from `traj.csv`. Save it to `plots/skate.gif` or `.html`, whichever the sample code's library supports.
4. **Trajectory plots**, saved to `plots/traj_*.png`:
   - `x_A, y_A, theta_A` against time, and `x_B, y_B` against time
   - The velocities, the same way
   - Foot-1 force `F(t)`
   - The board COM path `(x_A, y_A)` in the plane, plus the paths of the tail tip and nose tip
   - On every time plot, vertical markers at impact times, labeled with impact_id
5. **Key numbers**, printed and saved as a markdown cell: peak `y_A`, peak height of the lowest board point, hang time (from the pop impact to the next ground contact, ids 1–10), board rotation at peak height, and the list of impacts.

## Deliverables
- `animate.ipynb`, which runs top to bottom without errors
- `plots/geometry_t0.png`, `plots/skate.gif` (or `.html`), `plots/traj_*.png`

## Do not
- Recompute the dynamics. Only visualize `traj.csv`.
- Change `param.csv`, `traj.csv` or `notes/model_notes.md`.
