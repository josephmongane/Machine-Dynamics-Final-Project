# Check of param.csv for the ollie: board (3 DOF) + foot (2 DOF), push + gravity, RK4.
# Elastic tail strike, plastic foot impacts on the deck/tail/nose tops (re-applied every
# step as resting, frictionless sliding contact), run until the board's next ground contact.
import csv
import numpy as np

# The foot counts as "in contact" while its lowest corner is within TOL of a top surface.
# Exact contact cannot last: on a flat deck rotating nose-down (thetadot_A < 0) a frictionless
# foot sliding toward the nose has relative normal acceleration -2*thd*xdot_AB + thd^2*y_AB > 0
# (Coriolis + centrifugal; gravity cancels in free flight), so it lifts off unless pushed.
TOL = 1e-3


def R(t):
    return np.array([[np.cos(t), -np.sin(t)], [np.sin(t), np.cos(t)]])


def setup(p):
    w, l1, l2, l3, h2, d, thT = (p[k] for k in ("w", "l1", "l2", "l3", "h2", "d", "theta_T"))
    M_B, M_T, M_w = p["M_B"], p["M_T"], p["M_w"]
    M_flat, M_tail = M_B * l2 / (l2 + l3), M_B * l3 / (l2 + l3)
    h_b = (M_tail * ((l3 / 2) * np.sin(-thT) + w / 2) + M_flat * (w / 2)) / M_B
    M_tot = M_B + 2 * M_T + 2 * M_w
    h1 = -(M_B * h_b - 2 * M_T * (h2 / 2) - 2 * M_w * h2) / M_tot
    c, s = np.cos(thT), np.sin(-thT)
    I_zz = (M_flat * (4 * l2**2 + w**2) / 12 + M_flat * (h1 + w / 2)**2
            + 2 * ((M_tail / 2) * (l3**2 + w**2) / 12
                   + (M_tail / 2) * ((l2 + (l3 / 2) * c)**2 + (h1 + w / 2 + (l3 / 2) * s)**2))
            + 2 * (M_T * (2 * h2**2) / 12 + M_T * (l1**2 + (h1 - h2 / 2)**2))
            + 2 * (M_w * d**2 / 8 + M_w * (l1**2 + (h1 - h2)**2)))
    T1 = np.array([-l2, h1]) + R(thT) @ [-l3, 0]
    T2 = np.array([l2, h1]) + R(-thT) @ [l3, 0]
    pts = {1: np.array([-l1 - d / 2, h1 - h2]), 2: np.array([-l1, h1 - h2 - d / 2]),
           3: np.array([l1 + d / 2, h1 - h2]), 4: np.array([l1, h1 - h2 - d / 2]),
           5: T1 + R(thT) @ [l3, 0], 6: T1, 7: T1 + R(thT) @ [0, w],
           8: T2 + R(-thT) @ [-l3, 0], 9: T2, 10: T2 + R(-thT) @ [0, w]}
    # foot surfaces: (origin in {A}, angle in {A}, x range); the top is local y = w (deck: y = h1 + w)
    surf = [(np.array([0, h1]), 0.0, (-l2, l2)), (T1, thT, (0, l3)), (T2, -thT, (-l3, 0))]
    return dict(M_tot=M_tot, h1=h1, I_zz=I_zz, T1=T1, T2=T2, pts=pts, surf=surf,
                M=np.diag([M_tot, M_tot, I_zz, p["M_foot"], p["M_foot"]]))


def simulate(p):
    s = setup(p)
    M, Minv, pts, T1, h1 = s["M"], np.linalg.inv(s["M"]), s["pts"], s["T1"], s["h1"]
    a, b, w = p["w_f"] / 2, p["h_f"] / 2, p["w"]
    corners = [np.array([sx * a, sy * b]) for sx in (-1, 1) for sy in (-1, 1)]

    def phi_g(k, q):  # ground height of board point k
        return q[1] + (R(q[2]) @ pts[k])[1]

    def phi_f(c, srf, q):  # height of foot corner c above a top surface; returns (phi, in range)
        o, ang, (lo, hi) = srf
        loc = R(-q[2] - ang) @ (q[3:5] + c - q[:2] - R(q[2]) @ o)
        return loc[1] - w, lo < loc[0] < hi and loc[1] > -0.03

    def jac(f, q):
        return np.array([(f(q + e) - f(q - e)) / 2e-7 for e in 1e-7 * np.eye(5)])

    def F(t):
        if t > p["t_push"]:
            return 0.0
        return p["F_peak"] * (np.sin(np.pi * t / p["t_push"]) if p["F_shape"] == 0 else 1.0)

    def deriv(t, x):  # x = [q, qdot, W]
        q, v = x[:5], x[5:10]
        f = F(t)
        rT = R(q[2]) @ T1
        acc = np.array([0, -f / s["M_tot"] - p["g"], rT[0] * (-f) / s["I_zz"], 0, -p["g"]])
        return np.concatenate([v, acc, [f * -(v[1] + v[2] * rT[0])]])

    keys = ("x_A0", "y_A0", "theta_A0", "x_B0", "y_B0", "xdot_A0", "ydot_A0", "thetadot_A0", "xdot_B0", "ydot_B0")
    x = np.array([p[k] for k in keys] + [0.0])
    t, dt = p["t0"], p["dt"]
    o = dict(snaps=[("t = 0", x[:5].copy())], strike=None, foot=None, next=None, early_foot=False,
             E_loss=0.0, slide=[], slide_open=True)
    while t < p["tf"]:
        q, v = x[:5], x[5:10]
        for k in pts:  # ground contacts (approaching only)
            if phi_g(k, q) <= 0:
                J = jac(lambda qq: phi_g(k, qq), q)
                if J @ v < 0:
                    if o["strike"] is None:
                        vm = v.copy()
                        x[5:10] = vm - 2 * (J @ vm) / (J @ Minv @ J) * (Minv @ J)
                        o["strike"] = dict(id=k, t=t, thd_m=vm[2], thd_p=x[7], th=q[2])
                        o["snaps"].append((f"strike t={t:.3f}", q.copy()))
                    else:
                        o["next"] = dict(id=k, t=t, th=q[2])
                    break
        if o["next"] is not None:
            o["snaps"].append((f"next ground t={t:.3f}", q.copy()))
            break
        gap = np.inf
        for c in corners:  # foot corners vs deck / tail / nose tops (plastic, resting)
            for srf in s["surf"]:
                ph, inr = phi_f(c, srf, q)
                if inr:
                    gap = min(gap, ph)
                if inr and ph <= 0:
                    J = jac(lambda qq: phi_f(c, srf, qq)[0], q)
                    v = x[5:10].copy()
                    if J @ v < 0:
                        if o["strike"] is None:
                            o["early_foot"] = True
                        x[5:10] = v - (J @ v) / (J @ Minv @ J) * (Minv @ J)
                        o["E_loss"] += (J @ v)**2 / (2 * J @ Minv @ J)
                        if o["foot"] is None and o["strike"] is not None:
                            o["foot"] = dict(t=t, th=q[2], thd=x[7])
                            o["snaps"].append((f"foot contact t={t:.3f}", q.copy()))
        if o["foot"] is not None and o["slide_open"]:
            if gap <= TOL:
                o["slide"].append((t, (R(-q[2]) @ (q[3:5] - q[:2]))[0], q[2], x[7], max(gap, 0), *q))
            else:
                o["slide_open"] = False
        k1 = deriv(t, x); k2 = deriv(t + dt / 2, x + dt / 2 * k1)
        k3 = deriv(t + dt / 2, x + dt / 2 * k2); k4 = deriv(t + dt, x + dt * k3)
        x, t = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4), t + dt
    o["W"], o["s"] = x[10], s
    q0 = np.array([p[k] for k in keys[:5]])
    o["lowest_wheel"] = min(phi_g(k, q0) for k in (1, 2, 3, 4))
    if o["slide"]:
        m = o["slide"][len(o["slide"]) // 2]
        o["snaps"].insert(-1 if o["next"] else len(o["snaps"]), (f"mid-slide t={m[0]:.3f}", np.array(m[5:])))
    return o


def checks(p, o):
    st, ft, nx, sl, W, EL = o["strike"], o["foot"], o["next"], np.array(o["slide"]), o["W"], o["E_loss"]
    dx = sl[-1, 1] - sl[0, 1] if len(sl) else 0.0
    return {
        "(a) first ground contact is tail (5-7), t_strike >= t_push": bool(st) and 5 <= st["id"] <= 7 and st["t"] >= p["t_push"],
        "(b) xdot_B0 > 0 and ydot_B0 > 0": p["xdot_B0"] > 0 and p["ydot_B0"] > 0,
        "(c) foot hits board after strike, before next ground contact": bool(ft) and not o["early_foot"] and (nx is None or nx["t"] > ft["t"]),
        "(d) pi/4 < theta_A < pi/2 at foot contact": bool(ft) and np.pi / 4 < ft["th"] < np.pi / 2,
        "(e) foot slides >= 0.1 m toward the nose while in contact (gap <= TOL)": dx >= 0.1,
        "(f) thetadot_A < 0 during slide, theta_A < pi/4 at next ground contact": len(sl) > 0 and bool(np.all(sl[:, 3] < 0)) and bool(nx) and nx["th"] < np.pi / 4,
        "soft: |W - E_loss| <= 0.1 W": W > 0 and abs(W - EL) <= 0.1 * W,
        "soft: |thetadot_A| at strike <= 15": bool(st) and max(abs(st["thd_m"]), abs(st["thd_p"])) <= 15,
    }


def plot(p, o, fname):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    s, w, l2, thT = o["s"], p["w"], p["l2"], p["theta_T"]
    h1, T1, T2 = s["h1"], s["T1"], s["T2"]
    loc = [T1 + R(thT) @ [0, w], np.array([-l2, h1 + w]), np.array([l2, h1 + w]),
           T2 + R(-thT) @ [0, w], T2, np.array([l2, h1]), np.array([-l2, h1]), T1]
    fig, ax = plt.subplots(figsize=(9, 5))
    for i, (lab, qs) in enumerate(o["snaps"]):
        col = f"C{i}"
        ol = np.array([qs[:2] + R(qs[2]) @ v for v in loc])
        ax.plot(ol[:, 0], ol[:, 1], col, label=lab)
        for r in s["pts"].values():
            ax.plot(*(qs[:2] + R(qs[2]) @ r), ".", color=col)
        fx, fy, a, b = qs[3], qs[4], p["w_f"] / 2, p["h_f"] / 2
        ax.plot([fx - a, fx + a, fx + a, fx - a, fx - a], [fy - b, fy - b, fy + b, fy + b, fy - b], col + "--")
    ax.axhline(0, color="k", lw=1)
    ax.set_aspect("equal"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.legend(fontsize=8)
    fig.savefig(fname, dpi=150, bbox_inches="tight")


if __name__ == "__main__":
    p = {r["name"]: float(r["value"]) for r in csv.DictReader(open("param.csv"))}
    o = simulate(p)
    s, st, ft, nx, sl = o["s"], o["strike"], o["foot"], o["next"], np.array(o["slide"])
    print(f"h1 = {s['h1']:.4f}, M_tot = {s['M_tot']:.3f}, I_zz = {s['I_zz']:.5f}, lowest wheel at t=0: {o['lowest_wheel']:.3f} m")
    if st:
        print(f"strike: id {st['id']} at t = {st['t']:.4f}, theta_A = {st['th']:.3f}, thetadot_A = {st['thd_m']:+.2f} -> {st['thd_p']:+.2f} rad/s")
    if ft:
        print(f"foot contact: t = {ft['t']:.4f}, theta_A = {ft['th']:.3f} rad, thetadot_A after = {ft['thd']:+.2f}")
    if len(sl):
        print("slide (t, x_AB, theta_A, thetadot_A):")
        for r in sl[::max(1, len(sl) // 8)].tolist() + [sl[-1].tolist()]:
            print(f"  {r[0]:.4f}  {r[1]:+.4f}  {r[2]:.3f}  {r[3]:+.2f}")
        print(f"slide distance = {sl[-1, 1] - sl[0, 1]:.4f} m over {sl[-1, 0] - sl[0, 0]:.3f} s, "
              f"thetadot_A in [{sl[:, 3].min():+.2f}, {sl[:, 3].max():+.2f}], max gap {1e3 * sl[:, 4].max():.2f} mm, "
              f"contact kept to next ground contact: {o['slide_open']}")
    print(f"next ground contact: {nx}")
    print(f"W = {o['W']:.4f} J, E_loss = {o['E_loss']:.4f} J")
    for name, ok in checks(p, o).items():
        print(f"  {'PASS' if ok else 'FAIL'}  {name}")
    plot(p, o, "plots/param_geometry.png")
