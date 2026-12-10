"""Sanity check for param.csv (Subagent 0).

Reads param.csv, derives h1, M_tot, I_zz, evaluates all 16 contact functions
phi at the initial condition, checks the frame geometry and saves a plot to
plots/param_geometry_t0.png.  Rerun with:  python3 param_check.py
"""
import csv
import os
import sys

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
CLEARANCE_TARGET = 0.002  # m, desired gap between lowest ground point and y=0


def load_params(path):
    p = {}
    with open(path) as f:
        for row in csv.DictReader(f):
            p[row["name"].strip()] = float(row["value"])
    return p


def Tm(x, y):
    g = np.eye(4)
    g[0, 3], g[1, 3] = x, y
    return g


def Rm(th):
    g = np.eye(4)
    c, s = np.cos(th), np.sin(th)
    g[:2, :2] = [[c, -s], [s, c]]
    return g


def derived(p):
    l2, l3, w, h2, th = p["l2"], p["l3"], p["w"], p["h2"], p["theta_T"]
    M_B, M_T, M_w = p["M_B"], p["M_T"], p["M_w"]
    M_flat = M_B * l2 / (l2 + l3)
    M_tail = M_B * l3 / (l3 + l2)
    # Brief formula uses l3*sin(theta_T). theta_T < 0 in this convention (see
    # notes), so the tail rise is l3*sin(|theta_T|) = -l3*sin(theta_T).
    rise = l3 * np.sin(abs(th))
    h_b = (M_tail * rise + M_flat * (w / 2)) / M_B
    M_tot = M_B + 2 * M_T + 2 * M_w
    ybar = (M_B * h_b - 2 * M_T * (h2 / 2) - 2 * M_w * h2) / M_tot
    # ybar is the COM height measured from the deck bottom (up positive); it is
    # negative (COM below the deck).  The frames put the deck bottom at +h1
    # above {A}, so h1 = -ybar.
    h1 = -ybar
    return dict(M_flat=M_flat, M_tail=M_tail, h_b=h_b, ybar=ybar, h1=h1, M_tot=M_tot)


def inertia(p, h1, M_flat, M_tail_each):
    l1, l2, l3, w, h2, d, th = (p[k] for k in ("l1", "l2", "l3", "w", "h2", "d", "theta_T"))
    s, c = np.sin(abs(th)), np.cos(th)
    I = M_flat * (4 * l2**2 + w**2) / 12 + M_flat * (h1 + w / 2) ** 2
    I += 2 * (M_tail_each * (l3**2 + w**2) / 12
              + M_tail_each * ((l2 + (l3 / 2) * c) ** 2 + (h1 + w / 2 + (l3 / 2) * s) ** 2))
    I += 2 * (p["M_T"] * (2 * h2**2) / 12 + p["M_T"] * (l1**2 + (h1 - h2 / 2) ** 2))
    I += 2 * (p["M_w"] * d**2 / 8 + p["M_w"] * (l1**2 + (h1 - h2) ** 2))
    return I


def frames(p, h1, xA, yA, thA, xB, yB):
    l1, l2, l3, h2, th = p["l1"], p["l2"], p["l3"], p["h2"], p["theta_T"]
    g_sA = Tm(xA, yA) @ Rm(thA)
    g_sB = Tm(xB, yB)
    g_A = {
        "w1": Tm(-l1, h1 - h2),
        "w2": Tm(+l1, h1 - h2),
        "T1": Tm(-l2, h1) @ Rm(th) @ Tm(-l3, 0),
        "T2": Tm(+l2, h1) @ Rm(-th) @ Tm(+l3, 0),
    }
    g_s = {k: g_sA @ v for k, v in g_A.items()}
    g_s["A"], g_s["B"] = g_sA, g_sB
    return g_s


def phis(p, h1, g_s):
    l2, l3, w, d, th = p["l2"], p["l3"], p["w"], p["d"], p["theta_T"]
    wf, hf = p["w_f"], p["h_f"]
    ey = np.array([0, 1, 0, 0.0])
    ex = np.array([1, 0, 0, 0.0])
    o = np.array([0, 0, 0, 1.0])
    r1 = np.array([0, -d / 2, 0, 1]); r2 = np.array([-d / 2, 0, 0, 1]); r3 = np.array([d / 2, 0, 0, 1])
    r4 = np.array([l3, 0, 0, 1]); r5 = np.array([0, 0, 0, 1.0])
    r6 = np.array([-w * np.sin(th), w * np.cos(th), 0, 1])
    r7 = np.array([w * np.sin(th), w * np.cos(th), 0, 1])
    r4n = np.array([-l3, 0, 0, 1])
    r8 = np.array([wf / 2, -hf / 2, 0, 1]); r9 = np.array([-wf / 2, -hf / 2, 0, 1])
    gsw1, gsw2, gsT1, gsT2, gsA, gsB = (g_s[k] for k in ("w1", "w2", "T1", "T2", "A", "B"))
    g_AB = np.linalg.inv(gsA) @ gsB
    g_T1B = np.linalg.inv(gsT1) @ gsB
    g_T2B = np.linalg.inv(gsT2) @ gsB
    x_AB, x_T1B, x_T2B = ex @ g_AB @ o, ex @ g_T1B @ o, ex @ g_T2B @ o
    act11 = -l2 - wf / 2 < x_AB < l2 + wf / 2
    act13 = -w * np.sin(th) < x_T1B < l3 - w * np.sin(th)
    act15 = -l3 + w * np.sin(th) < x_T2B < w * np.sin(th)
    ph = {
        1: (ey @ gsw1 @ r2, True), 2: (ey @ gsw1 @ r1, True),
        3: (ey @ gsw2 @ r3, True), 4: (ey @ gsw2 @ r1, True),
        5: (ey @ gsT1 @ r4, True), 6: (ey @ gsT1 @ r5, True), 7: (ey @ gsT1 @ r6, True),
        8: (ey @ gsT2 @ r4n, True), 9: (ey @ gsT2 @ r5, True), 10: (ey @ gsT2 @ r7, True),
        11: (ey @ g_AB @ r9 - (h1 + w), act11), 12: (ey @ g_AB @ r8 - (h1 + w), act11),
        13: (ey @ g_T1B @ r8 - w * np.cos(th), act13), 14: (ey @ g_T1B @ r9 - w * np.cos(th), act13),
        15: (ey @ g_T2B @ r8 - w * np.cos(th), act15), 16: (ey @ g_T2B @ r9 - w * np.cos(th), act15),
    }
    return ph, dict(x_AB=x_AB, x_T1B=x_T1B, x_T2B=x_T2B)


def main():
    p = load_params(os.path.join(HERE, "param.csv"))
    D = derived(p)
    h1 = D["h1"]
    print("=== Derived ===")
    for k in ("M_flat", "M_tail", "h_b", "ybar", "h1", "M_tot"):
        print(f"{k:8s} = {D[k]: .6f}")
    I_brief = inertia(p, h1, D["M_flat"], D["M_tail"])          # brief: M_tail for each tail
    I_split = inertia(p, h1, D["M_flat"], D["M_tail"] / 2)      # mass-consistent alternative
    print(f"I_zz (brief formula, M_tail per tail)     = {I_brief:.6f} kg m^2")
    print(f"I_zz (M_tail/2 per tail, mass-consistent) = {I_split:.6f} kg m^2")
    ok = h1 > 0
    print(f"h1 > 0: {ok}")

    # geometry-derived y_A0 for the given theta_A0 (lowest ground point at CLEARANCE_TARGET)
    xA, yA, thA, xB, yB = (p[k] for k in ("x_A0", "y_A0", "theta_A0", "x_B0", "y_B0"))
    g0 = frames(p, h1, xA, 0.0, thA, xB, yB)
    ph0, _ = phis(p, h1, g0)
    y_req = CLEARANCE_TARGET - min(ph0[i][0] for i in range(1, 11))
    print(f"y_A0 from geometry (clearance {CLEARANCE_TARGET*1e3:.1f} mm) = {y_req:.6f}  (csv: {yA:.6f})")

    g_s = frames(p, h1, xA, yA, thA, xB, yB)
    ph, xs = phis(p, h1, g_s)
    print("\n=== phi at t0 ===")
    print(", ".join(f"{k}={v:.5f}" for k, v in xs.items()))
    for i in range(1, 17):
        v, act = ph[i]
        tag = "active" if act else "inactive"
        bad = (v <= 0) and act
        ok &= not bad
        print(f"phi{i:2d} = {v: .6f}  [{tag}]{'  <-- PENETRATION' if bad else ''}")
    ground = sorted(range(1, 11), key=lambda i: ph[i][0])
    print(f"lowest ground phi: phi{ground[0]} = {ph[ground[0]][0]:.6f}, next phi{ground[1]} = {ph[ground[1]][0]:.6f}")
    ok &= ph[ground[0]][0] < ph[ground[1]][0] - 1e-6

    # geometry checks
    o = np.array([0, 0, 0, 1.0])
    P = {k: (g_s[k] @ o)[:2] for k in ("A", "w1", "w2", "T1", "T2", "B")}
    deck_bottom_y = (g_s["A"] @ np.array([0, h1, 0, 1]))[1]
    checks = {
        "T1 left of rear wheel": P["T1"][0] < P["w1"][0],
        "T1 above deck bottom (tail kicks up)": P["T1"][1] > deck_bottom_y,
        "T2 right of front wheel": P["T2"][0] > P["w2"][0],
        "T2 above deck bottom (nose kicks up)": P["T2"][1] > deck_bottom_y,
        "wheels below deck": max(P["w1"][1], P["w2"][1]) < deck_bottom_y,
        "foot above deck": ph[11][0] > 0 and ph[12][0] > 0,
    }
    print("\n=== geometry ===")
    for k, v in P.items():
        print(f"{k:3s}: ({v[0]: .4f}, {v[1]: .4f})")
    for k, v in checks.items():
        print(f"{k}: {v}")
        ok &= v

    # plot
    fig, ax = plt.subplots(figsize=(10, 4))
    gA = g_s["A"]
    l2, l3, w, d, th = p["l2"], p["l3"], p["w"], p["d"], p["theta_T"]
    def A2s(pts):
        pts = np.asarray(pts, float)
        h = np.c_[pts, np.zeros(len(pts)), np.ones(len(pts))]
        return (gA @ h.T)[:2].T
    deck = A2s([[-l2, h1], [l2, h1], [l2, h1 + w], [-l2, h1 + w], [-l2, h1]])
    ax.plot(*deck.T, "k-", lw=1.5, label="deck")
    for key in ("T1", "T2"):
        g = g_s[key]
        sgn = 1 if key == "T1" else -1
        pts = np.array([[0, 0, 0, 1], [sgn * l3, 0, 0, 1], [sgn * l3, w, 0, 1], [0, w, 0, 1], [0, 0, 0, 1.0]])
        q = (g @ pts.T)[:2]
        ax.plot(*q, "b-", lw=1.5)
    for key in ("w1", "w2"):
        g = g_s[key]
        dia = np.array([[0, -d / 2], [d / 2, 0], [0, d / 2], [-d / 2, 0], [0, -d / 2]])
        q = (g @ np.c_[dia, np.zeros(5), np.ones(5)].T)[:2]
        ax.plot(*q, "g-")
        c = (g @ o)[:2]; top = A2s([[(np.linalg.inv(gA) @ g @ o)[0], h1]])[0]
        ax.plot([c[0], top[0]], [c[1], top[1]], color="gray", lw=3, alpha=0.6)
    wf, hf = p["w_f"], p["h_f"]
    ax.add_patch(plt.Rectangle((xB - wf / 2, yB - hf / 2), wf, hf, fc="orange", alpha=0.5, ec="k", label="foot 2"))
    for k, v in P.items():
        ax.plot(*v, "ro", ms=4)
        ax.annotate("{" + k + "}", v, textcoords="offset points", xytext=(4, 4), fontsize=9)
    ax.arrow(P["T1"][0], P["T1"][1] + 0.06, 0, -0.045, head_width=0.01, color="r")
    ax.text(P["T1"][0] + 0.01, P["T1"][1] + 0.05, "F(t)", color="r")
    ax.axhline(0, color="brown", lw=1)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    ax.set_title(f"t0 geometry: theta_T={th:.3f} rad, h1={h1*1e3:.2f} mm, lowest ground phi{ground[0]}={ph[ground[0]][0]*1e3:.2f} mm")
    ax.legend(loc="upper center")
    os.makedirs(os.path.join(HERE, "plots"), exist_ok=True)
    out = os.path.join(HERE, "plots", "param_geometry_t0.png")
    fig.savefig(out, dpi=150, bbox_inches="tight")
    print(f"\nplot saved: {out}")
    print("ALL CHECKS PASS" if ok else "SOME CHECKS FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
