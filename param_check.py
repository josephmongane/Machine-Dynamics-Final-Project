# Free-flight check of param.csv: push + gravity, no contacts, Euler steps.
import csv
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

p = {r["name"]: float(r["value"]) for r in csv.DictReader(open("param.csv"))}
globals().update(p)

M_flat = M_B * l2 / (l2 + l3)
M_tail = M_B * l3 / (l2 + l3)
h_b = (M_tail * ((l3 / 2) * np.sin(-theta_T) + w / 2) + M_flat * (w / 2)) / M_B
M_tot = M_B + 2 * M_T + 2 * M_w
h1 = -(M_B * h_b - 2 * M_T * (h2 / 2) - 2 * M_w * h2) / M_tot
c, s = np.cos(theta_T), np.sin(-theta_T)
I_zz = (M_flat * (4 * l2**2 + w**2) / 12 + M_flat * (h1 + w / 2)**2
        + 2 * ((M_tail / 2) * (l3**2 + w**2) / 12
               + (M_tail / 2) * ((l2 + (l3 / 2) * c)**2 + (h1 + w / 2 + (l3 / 2) * s)**2))
        + 2 * (M_T * (2 * h2**2) / 12 + M_T * (l1**2 + (h1 - h2 / 2)**2))
        + 2 * (M_w * d**2 / 8 + M_w * (l1**2 + (h1 - h2)**2)))

def R(t):
    return np.array([[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]])

# T1/T2 frames in {A}: origin and rotation
T1o = np.array([-l2, h1]) + R(theta_T) @ [-l3, 0]
T2o = np.array([l2, h1]) + R(-theta_T) @ [l3, 0]
pts = {1: np.array([-l1 - d / 2, h1 - h2]), 2: np.array([-l1, h1 - h2 - d / 2]),
       3: np.array([l1 + d / 2, h1 - h2]), 4: np.array([l1, h1 - h2 - d / 2]),
       5: T1o + R(theta_T) @ [l3, 0], 6: T1o, 7: T1o + R(theta_T) @ [0, w],
       8: T2o + R(-theta_T) @ [-l3, 0], 9: T2o, 10: T2o + R(-theta_T) @ [0, w]}

def F(t):
    if t < 0 or t > t_push:
        return 0.0
    return F_peak * (np.sin(np.pi * t / t_push) if F_shape == 0 else 1.0)

def outline(xA, yA, th):  # deck outline in world frame
    loc = [T1o + R(theta_T) @ [0, w], np.array([-l2, h1 + w]), np.array([l2, h1 + w]),
           T2o + R(-theta_T) @ [0, w], T2o, np.array([l2, h1]), np.array([-l2, h1]), T1o]
    return np.array([[xA, yA] + R(th) @ v for v in loc])

q = np.array([x_A0, y_A0, theta_A0, x_B0, y_B0])
v = np.array([xdot_A0, ydot_A0, thetadot_A0, xdot_B0, ydot_B0])
t, hit, land, held, snaps = t0, None, None, None, {"t = 0": q.copy()}
while t < tf and (hit is None or land is None or held is None):
    phi = {k: q[1] + (R(q[2]) @ r)[1] for k, r in pts.items()}
    if hit is None and min(phi.values()) <= 0:
        hit = (min(phi, key=phi.get), t)
        qs = q.copy(); snaps[f"tail strike t = {t:.4f}"] = q.copy()
    loc = R(-q[2]) @ (q[3:5] - [0, h_f / 2] - q[:2])  # foot bottom center in {A}
    if land is None and abs(loc[0]) <= l2 and loc[1] <= h1 + w:
        land = (t, loc[0])
    if hit is not None and held is None:  # same check, board held at its strike pose
        loc = R(-qs[2]) @ (q[3:5] - [0, h_f / 2] - qs[:2])
        if abs(loc[0]) <= l2 and loc[1] <= h1 + w:
            held = (t, loc[0])
    rT1 = R(q[2]) @ T1o
    f = F(t)
    a = np.array([0, -f / M_tot - g, rT1[0] * (-f) / I_zz, 0, -g])
    q, v, t = q + dt * v, v + dt * a, t + dt

print(f"h1 = {h1:.4f}, M_tot = {M_tot:.3f}, I_zz = {I_zz:.5f}")
ok1 = hit is not None and 5 <= hit[0] <= 7
print(f"first ground contact: id {hit[0] if hit else None} at t = {hit[1] if hit else None:.4f}  ->", "PASS" if ok1 else "FAIL")
ok2 = land is not None and hit is not None and land[0] > hit[1]
ok3 = land is not None and abs(land[1]) <= l2
if land:
    print(f"foot 2 reaches deck top at t = {land[0]:.4f}, x - x_A (board frame) = {land[1]:+.4f}")
print("landing after tail strike ->", "PASS" if ok2 else "FAIL")
print("landing within +-l2 ->", "PASS" if ok3 else "FAIL")
if hit:
    print(f"board at strike: y_A = {qs[1]:.4f}, theta_A = {qs[2]:.4f}")
if held:  # free flight keeps the board spinning after the strike; this is the more useful number
    print(f"foot 2 on deck held at strike pose: t = {held[0]:.4f}, x - x_A = {held[1]:+.4f}")

fig, ax = plt.subplots(figsize=(8, 4))
for (lab, qs), col in zip(snaps.items(), ["C0", "C1"]):
    o = outline(*qs[:3])
    ax.plot(o[:, 0], o[:, 1], col, label=lab)
    for k, r in pts.items():
        pw = qs[:2] + R(qs[2]) @ r
        ax.plot(*pw, ".", color=col)
    fx, fy = qs[3], qs[4]
    ax.plot([fx - w_f / 2, fx + w_f / 2, fx + w_f / 2, fx - w_f / 2, fx - w_f / 2],
            [fy - h_f / 2, fy - h_f / 2, fy + h_f / 2, fy + h_f / 2, fy - h_f / 2], col + "--")
ax.axhline(0, color="k", lw=1)
ax.set_aspect("equal"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.legend()
fig.savefig("plots/param_geometry.png", dpi=150, bbox_inches="tight")
