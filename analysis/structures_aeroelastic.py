"""Wing torsion stiffness, divergence, aileron reversal and flutter (modal FE beam + Theodorsen strips,
k-method), NACA TN-4197 cross-check, aileron flutter/mass-balance check.
Writes analysis/out_structures_aeroelastic.json and plots/structures_flutter_*.png.

Run:  python3 analysis/structures_aeroelastic.py
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from scipy.linalg import eig
import structures_common as sc
import structures_wing as sw

A0 = 2 * np.pi                 # 2-D lift slope used for strips (conservative for flutter/divergence)
CL_DELTA = 2 * (np.pi - np.arccos(0.5) + np.sin(np.arccos(0.5))) * 0.8      # 25 % flap, 0.8 viscous factor
CM_DELTA = -0.5 * np.sin(np.arccos(0.5)) * (1 - 0.5) * 0.8


def model(cfg, layup, foam, xea_override=None, nacelle=True, n=40):
    rows = sw.build_wing(cfg, layup, foam, n=n)
    rows = [r for r in rows if r["y"] >= sc.Y_FUS - 1e-9 and not r["inside"]]
    y = sw.arr(rows, "y") / 1000.0
    c = sw.arr(rows, "c") / 1000.0
    xea = sw.arr(rows, "xsc") / 1000.0 if xea_override is None else xea_override * c
    xcg = sw.arr(rows, "xcg") / 1000.0
    m = sw.arr(rows, "m")
    EI = sw.arr(rows, "EI") * 1e-6
    GJ = sw.arr(rows, "GJ") * 1e-6
    S = m * (xcg - xea)
    Ia = sw.arr(rows, "Ia_cg") + m * (xcg - xea) ** 2
    pts = []
    if nacelle:
        i = int(np.argmin(abs(y - sc.Y_NAC / 1000)))
        d = sw.X_NAC_CG / 1000 - xea[i]
        pts.append((i, sw.M_NAC, sw.M_NAC * d, sw.I_NAC_PITCH + sw.M_NAC * d ** 2))
    i = int(np.argmin(abs(y - sw.Y_AIL_SERVO / 1000)))
    d = 0.45 * c[i] - xea[i]
    pts.append((i, sw.M_AIL_SERVO, sw.M_AIL_SERVO * d, sw.M_AIL_SERVO * d ** 2))
    K, M, free = sc.fe_beam(y, EI, GJ, m, S, Ia, pts, clamp=0)
    return dict(rows=rows, y=y, c=c, xea=xea, xcg=xcg, m=m, EI=EI, GJ=GJ, K=K, M=M, free=free, pts=pts)


def assemble_density(y, dens):
    """Assemble sum_e int N^T D(y) N dy for a 2x2 density D(y) acting on (w, phi) DOFs."""
    n = len(y); nd = 3 * n
    A = np.zeros((nd, nd), complex)
    gp, gw = np.polynomial.legendre.leggauss(4)
    for e in range(n - 1):
        L = y[e + 1] - y[e]
        iw = [3 * e, 3 * e + 1, 3 * e + 3, 3 * e + 4]; it = [3 * e + 2, 3 * e + 5]
        for xi, wgt in zip(gp, gw):
            s = 0.5 * (xi + 1)
            Nw = np.array([1 - 3 * s ** 2 + 2 * s ** 3, L * (s - 2 * s ** 2 + s ** 3), 3 * s ** 2 - 2 * s ** 3, L * (-s ** 2 + s ** 3)])
            Nt = np.array([1 - s, s])
            D = dens(e, s)
            dl = wgt * L / 2
            A[np.ix_(iw, iw)] += D[0, 0] * np.outer(Nw, Nw) * dl
            A[np.ix_(iw, it)] += D[0, 1] * np.outer(Nw, Nt) * dl
            A[np.ix_(it, iw)] += D[1, 0] * np.outer(Nt, Nw) * dl
            A[np.ix_(it, it)] += D[1, 1] * np.outer(Nt, Nt) * dl
    return A


def interp(arr, e, s):
    return arr[e] * (1 - s) + arr[e + 1] * s


def static_aero(md, kind="alpha"):
    """Aero stiffness per unit q: forces = q * Ka x (alpha), or q * f (aileron, delta=1)."""
    y, c, xea = md["y"], md["c"], md["xea"]
    e_arm = xea - 0.25 * c
    ail = np.array([sw.in_aileron(v * 1000) for v in y], float)
    if kind == "alpha":
        return assemble_density(y, lambda e, s: np.array([[0, -interp(c, e, s) * A0],
                                                          [0, interp(c, e, s) * A0 * interp(e_arm, e, s)]])).real
    # aileron: generalised force vector from unit deflection
    nd = 3 * len(y)
    ones = np.zeros(nd); ones[0::3] = 1; ones[2::3] = 1
    D = assemble_density(y, lambda e, s: interp(ail, e, s) * np.array(
        [[-interp(c, e, s) * CL_DELTA, 0],
         [0, interp(c, e, s) * CL_DELTA * interp(e_arm, e, s) + interp(c, e, s) ** 2 * CM_DELTA]])).real
    # D applied to a vector of ones on (w, phi) gives the consistent load vector
    return D @ ones


def divergence_reversal(md):
    K, free, y = md["K"], md["free"], md["y"]
    Ka = static_aero(md, "alpha")
    tw = [i for i in free if i % 3 == 2]
    w, _ = eig(K[np.ix_(tw, tw)], Ka[np.ix_(tw, tw)])
    w = w.real[(w.real > 0) & np.isfinite(w.real)]
    qD = w.min() if len(w) else np.inf
    VD = np.sqrt(2 * qD / sc.RHO)
    # aileron reversal: rolling moment of (twist-induced + direct) lift vs q
    fdel = static_aero(md, "delta")
    Kf = K[np.ix_(free, free)]; Kaf = Ka[np.ix_(free, free)]
    c = md["c"]; ail = np.array([sw.in_aileron(v * 1000) for v in y], float)

    def roll(q):
        x = np.linalg.solve(Kf - q * Kaf, q * fdel[free])
        full = np.zeros(K.shape[0]); full[free] = x
        phi = full[2::3]
        L = q * c * (A0 * phi + CL_DELTA * ail)
        return np.trapezoid(L * y, y) / q
    qs = np.linspace(10, 0.95 * min(qD, 2e5), 400)
    R = np.array([roll(q) for q in qs])
    s = np.where(np.diff(np.sign(R)) != 0)[0]
    Vrev = np.sqrt(2 * qs[s[0]] / sc.RHO) if len(s) else np.inf
    eff = lambda V: roll(0.5 * sc.RHO * V ** 2) / roll(1.0)
    return dict(q_div=qD, V_div=VD, V_reversal=Vrev, aileron_effectiveness_at_36=eff(36.0), aileron_effectiveness_at_42=eff(42.0))


def flutter(md, nmodes=8, kmax=3.0, kmin=0.01, nk=160):
    K, M, free, y, c, xea = md["K"], md["M"], md["free"], md["y"], md["c"], md["xea"]
    f, V = sc.modes(K, M, free, nmodes)
    Phi = V
    Kr = Phi.T @ K[np.ix_(free, free)] @ Phi
    Mr = Phi.T @ M[np.ix_(free, free)] @ Phi
    b = c / 2; a = (xea / c - 0.5) * 2
    bref = float(np.interp(0.75 * y[-1] + 0.25 * y[0], y, b))

    # modal shape values at Gauss points (vectorised strip aero)
    full = np.zeros((K.shape[0], nmodes)); full[free] = Phi
    gp, gw = np.polynomial.legendre.leggauss(4)
    Hw, Ht, dl, bp, ap = [], [], [], [], []
    for e in range(len(y) - 1):
        L = y[e + 1] - y[e]
        for xi, wgt in zip(gp, gw):
            s = 0.5 * (xi + 1)
            Nw = np.array([1 - 3 * s ** 2 + 2 * s ** 3, L * (s - 2 * s ** 2 + s ** 3), 3 * s ** 2 - 2 * s ** 3, L * (-s ** 2 + s ** 3)])
            Nt = np.array([1 - s, s])
            Hw.append(Nw @ full[[3 * e, 3 * e + 1, 3 * e + 3, 3 * e + 4]])
            Ht.append(Nt @ full[[3 * e + 2, 3 * e + 5]])
            dl.append(wgt * L / 2); bp.append(interp(b, e, s)); ap.append(interp(a, e, s))
    Hw, Ht, dl, bp, ap = map(np.array, (Hw, Ht, dl, bp, ap))

    def Ak(k):
        D = sc.strip_aero(k * bp / bref, bp, ap)          # (2,2,npts)
        return (np.einsum("p,pi,pj->ij", dl * D[0, 0], Hw, Hw) + np.einsum("p,pi,pj->ij", dl * D[0, 1], Hw, Ht)
                + np.einsum("p,pi,pj->ij", dl * D[1, 0], Ht, Hw) + np.einsum("p,pi,pj->ij", dl * D[1, 1], Ht, Ht))
    kv = np.geomspace(kmax, kmin, nk)
    Vv, Fv, Gv = sc.k_method(Kr, Mr, Ak, bref, kv)
    vf, mode = sc.flutter_from_vg(Vv, Gv, 0.0)
    vf3, _ = sc.flutter_from_vg(Vv, Gv, 0.03)
    ff = np.nan
    if np.isfinite(vf):
        j = mode; o = np.argsort(Vv[:, j]); ff = float(np.interp(vf, Vv[o, j], Fv[o, j]))
    # mode character: twist vs bending energy
    char = []
    for j in range(nmodes):
        full = np.zeros(K.shape[0]); full[free] = Phi[:, j]
        wtip, ptip = full[-3], full[-1] * md["c"][-1]
        char.append("torsion" if abs(ptip) > abs(wtip) else "bending")
    return dict(freqs_Hz=f, mode_type=char, V_flutter=vf, f_flutter=ff, V_flutter_g003=vf3, mode=mode,
                V=Vv, F=Fv, G=Gv)


def tn4197(md):
    """NACA TN 4197 flutter boundary using an equivalent G that reproduces the computed GJ at 70 % semispan."""
    y = md["y"]; i = int(np.argmin(abs(y - (y[0] + 0.7 * (y[-1] - y[0])))))
    c = md["c"][i]; tcr = float(sc.tc(y[i] * 1000)); t = tcr * c
    G_e = 3 * md["GJ"][i] / (c * t ** 3)          # Pa
    G_psi = G_e / 6894.76
    semi = y[-1] - y[0]; cr, ct = md["c"][0], md["c"][-1]
    AR = semi ** 2 / (semi * (cr + ct) / 2)
    lam = ct / cr
    denom = 39.3 * AR ** 3 / (tcr ** 3 * (AR + 2)) * (lam + 1) / 2
    return dict(G_equiv_MPa=G_e / 1e6, AR_panel=AR, taper=lam, V_flutter=340.3 * np.sqrt(G_psi / denom))


def aileron_check(layup="80(0/90)+49(45)", foam="XPS_33", k_link=3.0):
    """Aileron (25 % chord, y=380..720) mass properties about the hinge and rotation frequency."""
    a = sc.W["aileron"]
    ys = np.linspace(a["y_start"], a["y_end"], 30)
    sk = sw.skin_at(layup, foam, 500, False)
    rho_f = sc.FOAM[foam]["rho"]
    I = S = m = 0.0
    for i in range(len(ys) - 1):
        yy = 0.5 * (ys[i] + ys[i + 1]); dy = (ys[i + 1] - ys[i]) / 1000
        c = float(sc.chord(yy)); x, zu, zl = sc.airfoil(c, float(sc.tc(yy)))
        xh = 0.75 * c; sel = x >= xh
        xx = (x[sel] - xh) / 1000; th = (zu - zl)[sel] / 1000
        dm_f = rho_f * th * np.gradient(xx) * dy
        perim = 2 * np.gradient(xx) * dy * sk["areal"] / 1000
        web = float(np.interp(xh, x, zu - zl)) / 1000 * dy * sk["areal"] / 1000
        dm = dm_f + perim
        m += dm.sum() + web; S += (dm * xx).sum(); I += (dm * xx ** 2).sum()
    horn_pushrod = 0.004
    m += horn_pushrod
    fb = np.sqrt(k_link / I) / (2 * np.pi)
    return dict(mass_g=1000 * m, static_unbalance_kgm=S, cg_aft_of_hinge_frac_of_aileron_chord=S / m / (0.25 * 0.16),
                I_hinge_kgm2=I, k_link_Nm_per_rad=k_link, f_rotation_Hz=fb,
                balance_mass_for_full_static_balance_g=1000 * S / 0.015,
                note="balance mass at 15 mm ahead of hinge (inside the wing)")


def main():
    REC_CFG = sw.REC if hasattr(sw, "REC") else "A2: 12x10 joiner in 14x12 socket to y=340, 8x6 outer"
    out = {"self_test_typical_section_UF_over_b_wtheta": sc.selftest_typical_section(),
           "self_test_reference": "Hodges & Pierce typical section, 2.17", "requirement_V": sc.V_REQ}
    cases = {}
    combos = [(REC_CFG, lay, "XPS_33") for lay in sw.LAYUPS] + \
             [(REC_CFG, lay, "EPS_22") for lay in ("1x49(45)", "80(0/90)+49(45)")] + \
             [("CAD-mod: 12x10 to 450, 10x8 outer 360-700", "80(0/90)+49(45)", "XPS_33")]
    store = {}
    for cfg, lay, foam in combos:
        md = model(cfg, lay, foam)
        dv = divergence_reversal(md)
        fl = flutter(md)
        tn = tn4197(md)
        key = f"{cfg.split(':')[0]} | {foam} | {lay}"
        cases[key] = dict(GJ_root_Nm2=md["GJ"][0], GJ_tip_Nm2=md["GJ"][-1], GJ_70pct=md["GJ"][int(0.7 * len(md["GJ"]))],
                          xea_frac=float(np.mean(md["xea"] / md["c"])), xcg_frac=float(np.mean(md["xcg"] / md["c"])),
                          modes_Hz=fl["freqs_Hz"][:5], mode_type=fl["mode_type"][:5],
                          V_flutter=fl["V_flutter"], f_flutter_Hz=fl["f_flutter"], V_flutter_g003=fl["V_flutter_g003"],
                          V_divergence=dv["V_div"], V_aileron_reversal=dv["V_reversal"],
                          aileron_eff_42=dv["aileron_effectiveness_at_42"], V_tn4197=tn["V_flutter"],
                          tn4197=tn, margin_flutter_vs_VD=fl["V_flutter"] / sc.V_DIVE)
        store[key] = fl
        print(f"{key:60s} GJ70 {cases[key]['GJ_70pct']:6.1f} f {np.round(fl['freqs_Hz'][:3],1)} Vf {fl['V_flutter']:.0f} "
              f"Vdiv {dv['V_div']:.0f} Vrev {dv['V_reversal']:.0f} TN4197 {tn['V_flutter']:.0f}")
    out["cases"] = cases
    # sensitivity on the recommended configuration (XPS, 1x80(45) assumed default for the sensitivity)
    sens = {}
    for lay in ("80(0/90)+49(45)", "1x49(45)"):
        for lab, kw in {"EA 0.25c": dict(xea_override=0.25), "EA 0.40c": dict(xea_override=0.40),
                        "EA 0.45c": dict(xea_override=0.45), "no nacelle mass": dict(nacelle=False)}.items():
            md = model(REC_CFG, lay, "XPS_33", **kw)
            fl = flutter(md); dv = divergence_reversal(md)
            sens[f"{lay} | {lab}"] = dict(V_flutter=fl["V_flutter"], V_div=dv["V_div"], modes_Hz=fl["freqs_Hz"][:3])
            print("  sens", lay, lab, round(fl["V_flutter"], 1), round(dv["V_div"], 1), np.round(fl["freqs_Hz"][:3], 1))
    out["sensitivity"] = sens
    out["aileron"] = {f"k_link={k}": aileron_check(k_link=k) for k in (0.5, 1.0, 3.0, 8.0)}
    sc.save_json("out_structures_aeroelastic.json", sc.rnd(out))

    # V-g plots for the main candidates
    keys = [k for k in store if "XPS_33" in k and ("80(0/90)+49(45)" in k or "1x49(45)" in k or "1x80(45)" in k)][:3]
    fig, ax = plt.subplots(2, len(keys), figsize=(5 * len(keys), 7), squeeze=False)
    for j, k in enumerate(keys):
        fl = store[k]
        for i in range(fl["V"].shape[1]):
            o = np.argsort(fl["V"][:, i]); v = fl["V"][o, i]; sel = v < 200
            ax[0, j].plot(v[sel], fl["G"][o, i][sel]); ax[1, j].plot(v[sel], fl["F"][o, i][sel])
        ax[0, j].axhline(0, c="k", lw=.6); ax[0, j].axvline(sc.V_REQ, c="r", ls="--", label="1.2 V_D")
        ax[0, j].set_ylim(-0.6, 0.3); ax[0, j].set_title(k, fontsize=8); ax[0, j].set_ylabel("g required")
        ax[1, j].set_xlabel("V [m/s]"); ax[1, j].set_ylabel("f [Hz]"); ax[0, j].legend(); ax[1, j].set_ylim(0, 150)
        for a in ax[:, j]: a.grid(alpha=.3); a.set_xlim(0, 200)
    fig.tight_layout(); fig.savefig(os.path.join(sc.PLOTS, "structures_flutter_vg.png"), dpi=110); plt.close(fig)
    return out


if __name__ == "__main__":
    o = main()
    print("self-test", o["self_test_typical_section_UF_over_b_wtheta"])
    for k, v in o["aileron"].items():
        print(k, sc.rnd(v))
