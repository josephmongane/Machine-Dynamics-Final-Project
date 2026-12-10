"""Back-calculate foot 2's initial state so its slide on the deck ends just before the board's apex.
Board-only ballistic motion (push + elastic tail strike) gives the deck pose at the contact time t_c;
the foot's ballistic flight is then run backwards from the chosen contact state to t = 0.
A shooting loop on the along-deck slide speed u then matches the slide end to the apex of the
full board+foot simulation (same contact model as param_check.py), with history recorded."""
import sys, csv, numpy as np
sys.path.insert(0, "/Users/josephmongane/Documents/GitHub/ME 314/Machine-Dynamics-Final-Project")
import param_check as pc
PROJ = sys.path[0]
base = {r["name"]: float(r["value"]) for r in csv.DictReader(open(PROJ + "/param.csv"))}
R = pc.R

def sim(p, foot=True, tmax=None):
    """Board+foot sim like param_check.simulate (elastic ground strike, plastic resting foot contact),
    recording history; ground contacts after the strike end the run."""
    s = pc.setup(p); M = s["M"]; Mi = np.linalg.inv(M); pts = s["pts"]; T1 = s["T1"]
    a, b, w = p["w_f"]/2, p["h_f"]/2, p["w"]
    corners = [np.array([sx*a, sy*b]) for sx in (-1, 1) for sy in (-1, 1)]
    phig = lambda k, q: q[1] + (R(q[2]) @ pts[k])[1]
    def phif(c, srf, q):
        o, ang, (lo, hi) = srf
        loc = R(-q[2]-ang) @ (q[3:5] + c - q[:2] - R(q[2]) @ o)
        return loc[1] - w, lo < loc[0] < hi and loc[1] > -0.03
    jac = lambda f, q: np.array([(f(q+e) - f(q-e))/2e-7 for e in 1e-7*np.eye(5)])
    F = lambda t: p["F_peak"]*np.sin(np.pi*t/p["t_push"]) if t <= p["t_push"] else 0.0
    def der(t, x):
        f = F(t); rT = R(x[2]) @ T1
        return np.concatenate([x[5:10], [0, -f/s["M_tot"]-p["g"], -rT[0]*f/s["I_zz"], 0, -p["g"]]])
    keys = ("x_A0","y_A0","theta_A0","x_B0","y_B0","xdot_A0","ydot_A0","thetadot_A0","xdot_B0","ydot_B0")
    x = np.array([p[k] for k in keys]); t = 0.0; dt = p["dt"]; tmax = tmax or p["tf"]
    H = []; strike = None; contact = []; nxt = None
    while t < tmax:
        q = x[:5]
        for k in pts:
            if phig(k, q) <= 0:
                J = jac(lambda qq: phig(k, qq), q)
                if J @ x[5:] < 0:
                    if strike is None:
                        x[5:] = x[5:] - 2*(J @ x[5:])/(J @ Mi @ J)*(Mi @ J); strike = (t, k)
                    else: nxt = (t, k)
                    break
        if nxt: break
        touching = False
        if foot:
            for c in corners:
                for srf in s["surf"]:
                    ph, inr = phif(c, srf, q)
                    if inr and ph <= 1e-3: touching = True
                    if inr and ph <= 0:
                        J = jac(lambda qq: phif(c, srf, qq)[0], q)
                        if J @ x[5:] < 0: x[5:] = x[5:] - (J @ x[5:])/(J @ Mi @ J)*(Mi @ J)
        c_, s_ = np.cos(q[2]), np.sin(q[2]); d = q[3:5] - q[:2]
        H.append((t, *x, c_*d[0] + s_*d[1], touching))
        k1 = der(t, x); k2 = der(t+dt/2, x+dt/2*k1); k3 = der(t+dt/2, x+dt/2*k2); k4 = der(t+dt, x+dt*k3)
        x = x + dt/6*(k1 + 2*k2 + 2*k3 + k4); t += dt
    return np.array(H, float), strike, nxt, s

def foot_ic(p, s, Hb, tc, xc, u, vn):
    """Foot state at t=0 whose ballistic path puts its front-bottom corner on the deck at x_AB = xc
    at time tc, moving u along the deck and vn into it (relative to the deck point)."""
    k = int(round(tc/p["dt"])); _, xA, yA, th, _, _, vxA, vyA, thd = Hb[k][:9]
    tdir, ndir = np.array([np.cos(th), np.sin(th)]), np.array([-np.sin(th), np.cos(th)])
    r = R(th) @ np.array([xc, s["h1"] + p["w"]])          # deck-top point from the COM
    P = np.array([xA, yA]) + r
    vP = np.array([vxA, vyA]) + thd*np.array([-r[1], r[0]])
    vc = vP + u*tdir - vn*ndir                              # foot velocity at contact
    C = P + np.array([-p["w_f"]/2, p["h_f"]/2])             # foot centre (front-bottom corner on the deck)
    v0 = vc + np.array([0, p["g"]*tc])
    x0 = C - v0*tc + np.array([0, 0.5*p["g"]*tc**2])
    return x0, v0

def evaluate(p, tc, xc, u, vn):
    Hb, *_ , s = sim(p, foot=False, tmax=0.3)
    x0, v0 = foot_ic(p, s, Hb, tc, xc, u, vn)
    q = dict(p); q.update(x_B0=x0[0], y_B0=x0[1], xdot_B0=v0[0], ydot_B0=v0[1])
    H, strike, nxt, _ = sim(q, tmax=0.4)
    t, yA, touch, xAB = H[:, 0], H[:, 2], H[:, -1].astype(bool), H[:, -2]
    ka = np.argmax(yA); on = np.nonzero(touch)[0]
    t_on, t_off = (t[on[0]], t[on[-1]]) if len(on) else (None, None)
    return q, dict(t_apex=t[ka], y_apex=yA[ka], th_apex=H[ka, 3], t_on=t_on, t_off=t_off,
                   x_on=xAB[on[0]] if len(on) else None, x_off=xAB[on[-1]] if len(on) else None,
                   th_on=H[on[0], 3] if len(on) else None, strike=strike, nxt=nxt, H=H)

if __name__ == "__main__":
    p = dict(base)
    Hb, strike, nxt, s = sim(p, foot=False, tmax=0.4)
    ka = np.argmax(Hb[:, 2])
    print(f"board only: strike {strike}, apex t={Hb[ka,0]:.4f} y_A={Hb[ka,2]:.4f} theta={Hb[ka,3]:.3f}, vy after strike={Hb[int(strike[0]/p['dt'])+2,7]:.3f}")
