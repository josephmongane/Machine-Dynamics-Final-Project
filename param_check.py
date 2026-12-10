# Check of param.csv: board (3 DOF) + foot (2 DOF), push + gravity, RK4 at dt.
# One elastic tail strike, one plastic foot-deck impact, then run until the
# board's next ground contact (or tf).
import csv
import numpy as np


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
    return dict(M_tot=M_tot, h1=h1, I_zz=I_zz, T1=T1, T2=T2, pts=pts,
                M=np.diag([M_tot, M_tot, I_zz, p["M_foot"], p["M_foot"]]))


def simulate(p):
    s = setup(p)
    M, Minv, pts, T1, h1 = s["M"], np.linalg.inv(s["M"]), s["pts"], s["T1"], s["h1"]

    def phi_g(k, q):  # ground height of board point k
        return q[1] + (R(q[2]) @ pts[k])[1]

    def phi_f(sx, q):  # foot bottom corner (sx = -1/+1) height above deck top, in {A}
        c = q[3:5] + [sx * p["w_f"] / 2, -p["h_f"] / 2] - q[:2]
        loc = R(-q[2]) @ c
        return loc[1] - (h1 + p["w"]), loc[0]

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
        a = np.array([0, -f / s["M_tot"] - p["g"], rT[0] * (-f) / s["I_zz"], 0, -p["g"]])
        vT1y = v[1] + v[2] * rT[0]  # y-velocity of T1
        return np.concatenate([v, a, [f * -vT1y]])

    keys = ("x_A0", "y_A0", "theta_A0", "x_B0", "y_B0", "xdot_A0", "ydot_A0", "thetadot_A0", "xdot_B0", "ydot_B0")
    x = np.array([p[k] for k in keys] + [0.0])
    t, dt, out = p["t0"], p["dt"], {"snaps": {"t = 0": x[:5].copy()}, "strike": None, "foot": None, "next": None}
    E = lambda x: 0.5 * x[5:10] @ M @ x[5:10] + p["g"] * (s["M_tot"] * x[1] + p["M_foot"] * x[4])
    out["E0"] = E(x)
    while t < p["tf"]:
        q, v = x[:5], x[5:10]
        # ground contacts (approaching only)
        for k in pts:
            J = jac(lambda qq: phi_g(k, qq), q)
            if phi_g(k, q) <= 0 and J @ v < 0:
                if out["strike"] is None:
                    vm = v.copy()
                    x[5:10] = vm - 2 * (J @ vm) / (J @ Minv @ J) * (Minv @ J)
                    out["strike"] = dict(id=k, t=t, thd_m=vm[2], thd_p=x[7], E=E(x))
                    out["snaps"][f"strike t = {t:.3f}"] = q.copy()
                elif out["next"] is None:
                    out["next"] = dict(id=k, t=t)
                break
        if out["next"] is not None:
            break
        # first foot-deck contact (plastic)
        if out["strike"] is not None and out["foot"] is None:
            for sx in (-1, 1):
                ph, xl = phi_f(sx, q)
                if ph <= 0 and abs(xl) <= p["l2"]:
                    J = jac(lambda qq: phi_f(sx, qq)[0], q)
                    vm = v.copy()
                    x[5:10] = vm - (J @ vm) / (J @ Minv @ J) * (Minv @ J)
                    xc = R(-q[2]) @ (q[3:5] - q[:2])
                    out["foot"] = dict(t=t, E_loss=(J @ vm)**2 / (2 * J @ Minv @ J), x_rel=xc[0],
                                       th=q[2], thd=vm[2], yA=q[1], ydA=vm[1], W=x[10])
                    out["snaps"][f"foot impact t = {t:.3f}"] = q.copy()
                    break
        k1 = deriv(t, x); k2 = deriv(t + dt / 2, x + dt / 2 * k1)
        k3 = deriv(t + dt / 2, x + dt / 2 * k2); k4 = deriv(t + dt, x + dt * k3)
        x, t = x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4), t + dt
    out["W"], out["t_end"], out["s"] = x[10], t, s
    q0 = np.array([p[k] for k in keys[:5]])
    out["lowest_wheel"] = min(phi_g(k, q0) for k in (1, 2, 3, 4))
    return out


def checks(p, o):
    st, ft, nx = o["strike"], o["foot"], o["next"]
    W, EL = o["W"], (ft["E_loss"] if ft else 0.0)
    return {
        "(a) first contact is tail (5-7) and t_strike >= t_push": bool(st) and 5 <= st["id"] <= 7 and st["t"] >= p["t_push"],
        "(b) xdot_B0 > 0 and ydot_B0 > 0": p["xdot_B0"] > 0 and p["ydot_B0"] > 0,
        "(c) foot hits board after strike, before next ground contact": bool(ft) and bool(st) and (nx is None or nx["t"] > ft["t"]),
        "(d) |W - E_loss| <= 0.1 W": W > 0 and abs(W - EL) <= 0.1 * W,
        "soft: |thetadot_A| at strike <= 10": bool(st) and max(abs(st["thd_m"]), abs(st["thd_p"])) <= 10,
        "soft: foot lands within 0.6 l2 of x_A": bool(ft) and abs(ft["x_rel"]) <= 0.6 * p["l2"],
        "soft: |theta_A| at foot impact <= 0.3": bool(ft) and abs(ft["th"]) <= 0.3,
        "setup: lowest wheel 5-15 cm up": 0.05 <= o["lowest_wheel"] <= 0.15,
        "setup: 0 < theta_A0 <= 0.5": 0 < p["theta_A0"] <= 0.5,
    }


def plot(p, o, fname):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    s, w, l2, thT = o["s"], p["w"], p["l2"], p["theta_T"]
    h1, T1, T2 = s["h1"], s["T1"], s["T2"]
    loc = [T1 + R(thT) @ [0, w], np.array([-l2, h1 + w]), np.array([l2, h1 + w]),
           T2 + R(-thT) @ [0, w], T2, np.array([l2, h1]), np.array([-l2, h1]), T1]
    fig, ax = plt.subplots(figsize=(8, 4))
    for (lab, qs), col in zip(o["snaps"].items(), ["C0", "C1", "C2"]):
        ol = np.array([qs[:2] + R(qs[2]) @ v for v in loc])
        ax.plot(ol[:, 0], ol[:, 1], col, label=lab)
        for r in s["pts"].values():
            ax.plot(*(qs[:2] + R(qs[2]) @ r), ".", color=col)
        fx, fy, a, b = qs[3], qs[4], p["w_f"] / 2, p["h_f"] / 2
        ax.plot([fx - a, fx + a, fx + a, fx - a, fx - a], [fy - b, fy - b, fy + b, fy + b, fy - b], col + "--")
    ax.axhline(0, color="k", lw=1)
    ax.set_aspect("equal"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.legend()
    fig.savefig(fname, dpi=150, bbox_inches="tight")


if __name__ == "__main__":
    p = {r["name"]: float(r["value"]) for r in csv.DictReader(open("param.csv"))}
    o = simulate(p)
    s, st, ft, nx = o["s"], o["strike"], o["foot"], o["next"]
    print(f"h1 = {s['h1']:.4f}, M_tot = {s['M_tot']:.3f}, I_zz = {s['I_zz']:.5f}, lowest wheel at t=0: {o['lowest_wheel']:.3f} m")
    if st:
        print(f"tail strike: id {st['id']} at t = {st['t']:.4f}, thetadot_A = {st['thd_m']:+.2f} -> {st['thd_p']:+.2f} rad/s, "
              f"push ended: {st['t'] >= p['t_push']}")
    if ft:
        air = nx is None or nx["t"] > ft["t"]
        print(f"foot impact: t = {ft['t']:.4f}, board airborne: {air}")
        print(f"  board: y_A = {ft['yA']:.3f}, ydot_A = {ft['ydA']:+.2f}, theta_A = {ft['th']:+.3f}, "
              f"thetadot_A = {ft['thd']:+.2f}, foot x - x_A (board frame) = {ft['x_rel']:+.4f}")
        print(f"W = {o['W']:.4f} J, E_loss = {ft['E_loss']:.4f} J, (W - E_loss)/W = {(o['W'] - ft['E_loss']) / o['W']:+.3f}")
    print(f"next ground contact: {nx if nx else 'none before tf'}")
    for name, ok in checks(p, o).items():
        print(f"  {'PASS' if ok else 'FAIL'}  {name}")
    plot(p, o, "plots/param_geometry.png")
