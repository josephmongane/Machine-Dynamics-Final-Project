# Check of param.csv: push + gravity, one elastic tail impact, then free flight
# until foot 2 reaches the deck top. Euler steps at dt.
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
Minv = np.diag([1 / M_tot, 1 / M_tot, 1 / I_zz])

def R(t):
    return np.array([[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]])

# contact points in {A}
T1o = np.array([-l2, h1]) + R(theta_T) @ [-l3, 0]
T2o = np.array([l2, h1]) + R(-theta_T) @ [l3, 0]
pts = {1: np.array([-l1 - d / 2, h1 - h2]), 2: np.array([-l1, h1 - h2 - d / 2]),
       3: np.array([l1 + d / 2, h1 - h2]), 4: np.array([l1, h1 - h2 - d / 2]),
       5: T1o + R(theta_T) @ [l3, 0], 6: T1o, 7: T1o + R(theta_T) @ [0, w],
       8: T2o + R(-theta_T) @ [-l3, 0], 9: T2o, 10: T2o + R(-theta_T) @ [0, w]}

def phi(k, qA):  # height of contact point k above the ground
    return qA[1] + (R(qA[2]) @ pts[k])[1]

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
t, hit, land, snaps = t0, None, None, {"t = 0": q.copy()}
while t < tf and land is None:
    if hit is None:
        ph = {k: phi(k, q[:3]) for k in pts}
        k = min(ph, key=ph.get)
        if ph[k] <= 0:  # one elastic impact at the first ground contact
            J = np.array([(phi(k, q[:3] + e) - phi(k, q[:3] - e)) / 2e-7 for e in 1e-7 * np.eye(3)])
            vm = v[:3].copy()
            v[:3] = vm - 2 * (J @ vm) / (J @ Minv @ J) * (Minv @ J)
            hit = (k, t, vm[2], v[2])
            snaps[f"strike t = {t:.3f}"] = q.copy()
    loc = R(-q[2]) @ (q[3:5] - [0, h_f / 2] - q[:2])  # foot bottom center in {A}
    if hit is not None and abs(loc[0]) <= l2 and loc[1] <= h1 + w:
        land = (t, loc[0], q[2], v[2], q[1], v[1])
        snaps[f"foot lands t = {t:.3f}"] = q.copy()
        break
    f = F(t)
    a = np.array([0, -f / M_tot - g, (R(q[2]) @ T1o)[0] * (-f) / I_zz, 0, -g])
    q, v, t = q + dt * v, v + dt * a, t + dt

lowest_wheel = min(phi(k, [x_A0, y_A0, theta_A0]) for k in (1, 2, 3, 4))
print(f"h1 = {h1:.4f}, M_tot = {M_tot:.3f}, I_zz = {I_zz:.5f}, lowest wheel at t=0: {lowest_wheel:.3f} m")
checks = {"lowest wheel 5-15 cm up": 0.05 <= lowest_wheel <= 0.15,
          "0 < theta_A0 <= 0.5": 0 < theta_A0 <= 0.5}
if hit:
    print(f"first ground contact: id {hit[0]} at t = {hit[1]:.4f}, thetadot_A = {hit[2]:+.2f} -> {hit[3]:+.2f} rad/s, "
          f"push ended: {hit[1] >= t_push}")
    checks["first contact is tail (5-7)"] = 5 <= hit[0] <= 7
    checks["|thetadot_A| at strike <= 10"] = abs(hit[2]) <= 10 and abs(hit[3]) <= 10
    checks["push ended by strike"] = hit[1] >= t_push
if land:
    print(f"foot 2 reaches deck top at t = {land[0]:.4f}, x - x_A = {land[1]:+.4f}, "
          f"theta_A = {land[2]:+.3f}, thetadot_A = {land[3]:+.2f}, y_A = {land[4]:.3f}, ydot_A = {land[5]:+.2f}")
    checks["landing |theta_A| <= 0.3"] = abs(land[2]) <= 0.3
    checks["landing |thetadot_A| <= 5"] = abs(land[3]) <= 5
    checks["landing |x - x_A| <= 0.6 l2"] = abs(land[1]) <= 0.6 * l2
    checks["tf covers landing"] = tf > land[0]
checks["strike and landing found"] = hit is not None and land is not None
for name, ok in checks.items():
    print(f"  {'PASS' if ok else 'FAIL'}  {name}")

fig, ax = plt.subplots(figsize=(8, 4))
for (lab, qs), col in zip(snaps.items(), ["C0", "C1", "C2"]):
    o = outline(*qs[:3])
    ax.plot(o[:, 0], o[:, 1], col, label=lab)
    for r in pts.values():
        ax.plot(*(qs[:2] + R(qs[2]) @ r), ".", color=col)
    fx, fy = qs[3], qs[4]
    ax.plot([fx - w_f / 2, fx + w_f / 2, fx + w_f / 2, fx - w_f / 2, fx - w_f / 2],
            [fy - h_f / 2, fy - h_f / 2, fy + h_f / 2, fy + h_f / 2, fy - h_f / 2], col + "--")
ax.axhline(0, color="k", lw=1)
ax.set_aspect("equal"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.legend()
fig.savefig("plots/param_geometry.png", dpi=150, bbox_inches="tight")
