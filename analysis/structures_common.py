"""Shared structural models for the VTOL tilt-tricopter (structures_*.py).

Units inside this module: mm, N, MPa (N/mm^2), g/m^2 for fabrics, unless a name says otherwise
(SI helpers are suffixed _si).  Axes follow design/params.json: +X aft from wing-root LE, +Y right, +Z up.

Contents
  * params / geometry helpers (chord, t/c along span)
  * RG15 section (scaled to local t/c), laminate CLT for glass fabrics
  * wing section properties (EI with skin+foam+spar, GJ Bredt, shear centre, mass, CG, I_alpha)
  * 1-D FE beam (bending + torsion with bending-torsion inertial coupling) for modes
  * Theodorsen strip aero + k-method flutter solver (self-tested against Hodges & Pierce typical section)
"""
import json, os
import numpy as np
from scipy.special import hankel2
from scipy.linalg import eig, eigh

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
PLOTS = os.path.join(HERE, "plots")
os.makedirs(PLOTS, exist_ok=True)
P = json.load(open(os.path.join(ROOT, "design", "params.json")))

G0 = 9.81
RHO = 1.225
MASS = P["design_mass_g"] / 1000.0          # kg
MASS_MAX = P["max_mass_g"] / 1000.0
V_MAX, V_DIVE = 50.0, 58.0                   # level top speed ~50 m/s (propulsion); design dive 58 m/s
V_REQ = 1.2 * V_DIVE                          # aeroelastic requirement, m/s
# largest static thrust the motors can actually make (analysis/out_propulsion.json, full pack, current-limited):
# front XRotor 2812 + APC 10x8E 2.50 kgf, rear + 12x6E ~2.7 kgf.  Limit loads; x1.5 for ultimate.
T_FRONT_MAX = 2.50 * G0
T_REAR_MAX = 2.70 * G0
RPM_FRONT_MAX = 12220.0

W = P["wing"]
SEMI = W["span"] / 2.0                        # 750 mm
Y_FUS = P["fuselage"]["max_width"] / 2.0      # 46 mm, wing-root rib / fuselage side
X_SPAR_FRAC = 0.28
Y_NAC = P["front_motors"]["y"]
X_PIVOT = P["front_motors"]["pivot_x"]

# ----------------------------------------------------------------------------------------------
# Materials (MPa, kg/m^3).  Conservative hobby-grade values; allowables are *ultimate* design values.
MAT = {
    # pultruded UD carbon tube / strip (typical hobby pultrusion, Vf~0.6)
    "cf_pultruded": dict(E=115e3, G=4.5e3, rho=1550, sig_allow=800.0,
                         note="pultruded UD; compression ~1200 MPa, 800 MPa used for defects/ovalisation"),
    # roll-wrapped tube with +-45 plies (specify 'with 45 deg layers' when buying)
    "cf_rollwrapped": dict(E=75e3, G=15e3, rho=1550, sig_allow=500.0,
                           note="roll-wrapped 0/+-45; much better torsion, lower E"),
    "cf_strip": dict(E=125e3, G=4.5e3, rho=1550, sig_allow=800.0),
    "steel_8.8": dict(sig_u=800.0, tau_u=480.0),
    "nylon66": dict(sig_u=75.0, tau_u=45.0),
    "pa_cf_print": dict(E=4.0e3, sig_u=60.0, sig_bearing=50.0, note="PA-CF printed, z-direction ~50%"),
    "pet_cf_print": dict(E=5.0e3, sig_u=60.0, sig_bearing=50.0, note="PET-CF printed (the tilt heads, horns, root blocks), z-direction ~50%"),
    "abs_print": dict(E=2.2e3, sig_u=38.0, sig_bearing=32.0, note="ABS printed (pods, covers, pylon, tail mount)"),
    "petg_print": dict(E=2.0e3, sig_u=40.0, sig_bearing=35.0),
    "asa_print": dict(E=2.0e3, sig_u=38.0, sig_bearing=32.0),
    "birch_ply": dict(E=8.0e3, sig_u=40.0, tau_u=8.0, rho=680),
    "epoxy_bond": dict(tau_u=8.0, note="lap shear on sanded CF/PA-CF, knocked down from ~15-20 MPa"),
}
FOAM = {
    # E/G compressive-shear moduli, crush and shear strength, resin surface pickup g/m^2 per bagged face
    "XPS_33": dict(rho=33.0, E=15.0, G=7.0, sig_c=0.25, tau=0.20, pickup=30.0),
    "EPS_22": dict(rho=22.0, E=5.5, G=3.5, sig_c=0.12, tau=0.10, pickup=45.0),
}
# E-glass UD lamina at bagged Vf=0.42 (rule of mixtures/Halpin-Tsai), resin 1150 kg/m^3
GLASS = dict(E1=32.5e3, E2=8.0e3, G12=3.0e3, nu12=0.28, rho_f=2560.0, vf=0.42, rho_r=1150.0, crimp=0.9)


def chord(y):
    y = np.abs(np.asarray(y, float))
    return W["root_chord"] + (W["tip_chord"] - W["root_chord"]) * np.clip(y / SEMI, 0, 1)


def tc(y):
    y = np.abs(np.asarray(y, float))
    return 0.10 + (0.089 - 0.10) * np.clip(y / SEMI, 0, 1)


# ----------------------------------------------------------------------------------------------
_AF = None


def rg15(n=121):
    """Unit-chord RG15 on cosine spacing: x, camber, thickness (thickness max = 0.0892)."""
    global _AF
    if _AF is None:
        import aerosandbox as asb
        xy = asb.Airfoil("rg15").coordinates
        i = np.argmin(xy[:, 0])
        up, lo = xy[: i + 1][::-1], xy[i:]
        x = 0.5 * (1 - np.cos(np.linspace(0, np.pi, n)))
        yu, yl = np.interp(x, up[:, 0], up[:, 1]), np.interp(x, lo[:, 0], lo[:, 1])
        _AF = (x, (yu + yl) / 2, yu - yl)
    return _AF


def airfoil(c, t_c):
    """Return x, z_upper, z_lower in mm for chord c and thickness ratio t_c (camber kept)."""
    x, cam, th = rg15()
    th = th * t_c / th.max()
    return x * c, (cam + th / 2) * c, (cam - th / 2) * c


# ----------------------------------------------------------------------------------------------
# Classical lamination theory (membrane only)
def _Q(E1, E2, G12, nu12):
    nu21 = nu12 * E2 / E1
    d = 1 - nu12 * nu21
    return np.array([[E1 / d, nu12 * E2 / d, 0], [nu12 * E2 / d, E2 / d, 0], [0, 0, G12]])


def _Qbar(Q, deg):
    m, n = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    T = np.array([[m * m, n * n, 2 * m * n], [n * n, m * m, -2 * m * n], [-m * n, m * n, m * m - n * n]])
    R = np.diag([1, 1, 2])
    return np.linalg.inv(T) @ Q @ R @ T @ np.linalg.inv(R)


def fabric_t(gsm):
    return gsm / (GLASS["rho_f"] * GLASS["vf"])           # mm


def laminate(layers, foam=None):
    """layers: list of (gsm, orientation) with orientation '0/90' or '45'.  Woven fabric is modelled as
    two UD plies of half thickness.  Returns dict with t (mm), Ex, Gxy (MPa), Et, Gt (N/mm), areal (g/m^2)."""
    Q = _Q(GLASS["E1"] * GLASS["crimp"], GLASS["E2"], GLASS["G12"], GLASS["nu12"])
    A = np.zeros((3, 3)); t = 0.0; areal = 0.0
    for gsm, ori in layers:
        tl = fabric_t(gsm)
        angs = (0, 90) if ori == "0/90" else (45, -45)
        for a in angs:
            A += _Qbar(Q, a) * tl / 2
        t += tl
        areal += gsm + tl * (1 - GLASS["vf"]) * GLASS["rho_r"]
    if foam is not None and layers:
        areal += FOAM[foam]["pickup"]
    if t == 0:
        return dict(t=0, Ex=0, Gxy=0, Et=0, Gt=0, areal=0)
    a = np.linalg.inv(A)
    Ex, Gxy = 1 / (a[0, 0] * t), 1 / (a[2, 2] * t)
    return dict(t=t, Ex=Ex, Gxy=Gxy, Et=Ex * t, Gt=Gxy * t, areal=areal)


def wrinkle_stress(Ef, foam):
    """Hoff-Mautner face wrinkling on a foam core, 0.5 lower-bound coefficient."""
    f = FOAM[foam]
    return 0.5 * (Ef * f["E"] * f["G"]) ** (1 / 3)


# ----------------------------------------------------------------------------------------------
def tube(od, id_, mat="cf_pultruded"):
    m = MAT[mat]
    A = np.pi / 4 * (od ** 2 - id_ ** 2)
    I = np.pi / 64 * (od ** 4 - id_ ** 4)
    return dict(kind="tube", od=od, id=id_, A=A, I=I, J=2 * I, E=m["E"], G=m["G"], rho=m["rho"],
                sig_allow=m["sig_allow"], mat=mat, name=f"{od:g}x{id_:g}")


def caps(w, t, mat="cf_strip"):
    m = MAT[mat]
    return dict(kind="caps", w=w, t=t, A=2 * w * t, E=m["E"], G=m["G"], rho=m["rho"],
                sig_allow=m["sig_allow"], mat=mat, name=f"caps {w:g}x{t:g}")


def wing_section(c, t_c, skin, spars, foam="XPS_33", x_spar=X_SPAR_FRAC, hinge_frac=None, n=121):
    """Section properties of a foam-core glass-skinned section with spar(s) at x_spar*c.
    skin: laminate dict; spars: list of tube()/caps() dicts present at this station.
    hinge_frac: if set, the torsion cell is closed by a web at that chord fraction (aileron bay) and
                the aft part counts only as mass.
    Returns mm/N/MPa properties + mass per length (kg/m), CG x (mm), I_alpha about CG (kg m^2/m)."""
    x, zu, zl = airfoil(c, t_c)
    fo = FOAM[foam]
    xs = x_spar * c
    zc_s = np.interp(xs, x, (zu + zl) / 2)
    h_s = np.interp(xs, x, zu - zl)
    # skin panels (upper LE->TE and lower LE->TE)
    pan = []
    for z in (zu, zl):
        dx, dz = np.diff(x), np.diff(z)
        ds = np.hypot(dx, dz)
        pan.append((0.5 * (x[1:] + x[:-1]), 0.5 * (z[1:] + z[:-1]), ds))
    px = np.concatenate([p[0] for p in pan]); pz = np.concatenate([p[1] for p in pan])
    pds = np.concatenate([p[2] for p in pan])
    # foam strips
    dxs = np.gradient(x)
    th = zu - zl
    zf = (zu + zl) / 2
    # EA-weighted neutral axis
    items = []  # (EA, z, EI_own, A_for_mass, rho, x)
    items.append(("skin", skin["Et"] * pds, pz, 0 * pds))
    items.append(("foam", fo["E"] * th * dxs, zf, fo["E"] * th ** 3 / 12 * dxs))
    spar_pts = []
    for s in spars:
        if s["kind"] == "tube":
            items.append(("spar", np.array([s["E"] * s["A"]]), np.array([zc_s]), np.array([s["E"] * s["I"]])))
            spar_pts.append((zc_s + s["od"] / 2, zc_s - s["od"] / 2, s))
        else:   # caps flush under the skin, top and bottom
            zt = np.interp(xs, x, zu) - skin["t"] - s["t"] / 2
            zb = np.interp(xs, x, zl) + skin["t"] + s["t"] / 2
            EA1 = s["E"] * s["w"] * s["t"]
            items.append(("spar", np.array([EA1, EA1]), np.array([zt, zb]), np.zeros(2)))
            spar_pts.append((zt + s["t"] / 2, zb - s["t"] / 2, s))
    EA = sum(i[1].sum() for i in items)
    zna = sum((i[1] * i[2]).sum() for i in items) / EA
    EI = {k: 0.0 for k in ("skin", "foam", "spar")}
    for k, ea, z, eio in items:
        EI[k] += (ea * (z - zna) ** 2).sum() + eio.sum()
    EIt = sum(EI.values())
    zmax_u = (zu - zna).max(); zmax_l = (zna - zl).max()
    spar_z = max([max(a - zna, zna - b) for a, b, _ in spar_pts]) if spar_pts else 0.0

    # mass (kg/m) and CG
    A_foam = (th * dxs).sum()
    A_spar_hole = sum(np.pi / 4 * s["od"] ** 2 if s["kind"] == "tube" else s["A"] for s in spars)
    m_foam = (A_foam - A_spar_hole) * 1e-6 * fo["rho"]
    x_foam = (x * th * dxs).sum() / A_foam
    m_skin = pds.sum() * 1e-3 * skin["areal"] * 1e-3
    x_skin = (px * pds).sum() / pds.sum()
    m_spar = sum(s["A"] * 1e-6 * s["rho"] for s in spars)
    m = m_foam + m_skin + m_spar
    xcg = (m_foam * x_foam + m_skin * x_skin + m_spar * xs) / m if m > 0 else xs
    # I about CG (pitch), kg m^2/m
    Ia = ((fo["rho"] * 1e-6 * th * dxs) * ((x - xcg) ** 2 + th ** 2 / 12)).sum() \
        + ((skin["areal"] * 1e-6 * pds) * ((px - xcg) ** 2 + (pz - zf.mean()) ** 2)).sum() \
        + m_spar * (xs - xcg) ** 2
    Ia *= 1e-6
    # torsion: closed skin cell (optionally closed at hinge web), + tube St Venant + foam
    if hinge_frac is None:
        mask = np.ones_like(px, bool); A_enc = (th * dxs).sum(); web = 0.0
    else:
        xh = hinge_frac * c
        mask = px <= xh
        sel = x <= xh
        A_enc = (th[sel] * dxs[sel]).sum(); web = np.interp(xh, x, th)
    loop = (pds[mask] / skin["Gt"]).sum() + (web / skin["Gt"] if web else 0.0)
    GJ_skin = 4 * A_enc ** 2 / loop if skin["Gt"] > 0 else 0.0
    GJ_spar = sum(s["G"] * s["J"] for s in spars if s["kind"] == "tube")
    GJ_foam = fo["G"] * (th ** 3 * dxs).sum() / 3
    xsc = shear_centre(x, zu, zl, skin, hinge_frac * c if hinge_frac else None)
    return dict(c=c, t_c=t_c, h_spar=h_s, EI=EIt, EI_parts=EI, zna=zna, zmax_u=zmax_u, zmax_l=zmax_l,
                spar_zmax=spar_z, GJ=GJ_skin + GJ_spar + GJ_foam,
                GJ_parts=dict(skin=GJ_skin, spar=GJ_spar, foam=GJ_foam), A_enc=A_enc,
                m=m, m_parts=dict(foam=m_foam, skin=m_skin, spar=m_spar), xcg=xcg, Ia_cg=Ia, xsc=xsc,
                x_spar=xs, zc_spar=zc_s, perimeter=pds.sum())


def shear_centre(x, zu, zl, skin, x_close=None):
    """x of the shear centre of the single-cell glass skin (spar tube floats in foam -> ignored)."""
    # build closed loop: TE(upper) -> LE along upper -> TE along lower; optional closing web at x_close
    if x_close is not None:
        sel = x <= x_close
        xu, zuu, zll = x[sel], zu[sel], zl[sel]
    else:
        xu, zuu, zll = x, zu, zl
    lx = np.concatenate([xu[::-1], xu[1:]]); lz = np.concatenate([zuu[::-1], zll[1:]])
    if x_close is not None:
        lx = np.append(lx, lx[0]); lz = np.append(lz, lz[0])
    dx, dz = np.diff(lx), np.diff(lz); ds = np.hypot(dx, dz)
    xm, zm = 0.5 * (lx[1:] + lx[:-1]), 0.5 * (lz[1:] + lz[:-1])
    Et = skin["Et"]
    zna = (zm * ds).sum() / ds.sum()
    I = (Et * ds * (zm - zna) ** 2).sum()
    qb = -np.cumsum(Et * ds * (zm - zna)) / I
    qb = qb - 0.5 * Et * ds * (zm - zna) / I          # panel-average
    q0 = -(qb * ds).sum() / ds.sum()                  # uniform Gt -> simple average
    q = qb + q0
    Fz = (q * dz).sum()
    Mo = (xm * q * dz - zm * q * dx).sum()
    return Mo / Fz


# ----------------------------------------------------------------------------------------------
# 1-D FE beam: DOF per node [w, dw/dy, phi]; w is plunge (sign set by caller), phi twist.
def fe_beam(y, EI, GJ, m, S, Ia, point=(), clamp=0):
    """y nodes (m); EI, GJ (N m^2), m (kg/m), S = m*x_cg_aft_of_EA (kg), Ia about EA (kg m) given at
    nodes, linearly interpolated.  point: list of (node, mass, S, Ia) point masses.
    Returns K, M (full) and list of free DOFs (root node clamped)."""
    n = len(y); nd = 3 * n
    K = np.zeros((nd, nd)); M = np.zeros((nd, nd))
    gp, gw = np.polynomial.legendre.leggauss(4)
    for e in range(n - 1):
        L = y[e + 1] - y[e]
        idx = [3 * e, 3 * e + 1, 3 * e + 3, 3 * e + 4]; it = [3 * e + 2, 3 * e + 5]
        for xi, wgt in zip(gp, gw):
            s = 0.5 * (xi + 1)
            f = lambda arr: arr[e] * (1 - s) + arr[e + 1] * s
            Nw = np.array([1 - 3 * s ** 2 + 2 * s ** 3, L * (s - 2 * s ** 2 + s ** 3), 3 * s ** 2 - 2 * s ** 3, L * (-s ** 2 + s ** 3)])
            B = np.array([-6 + 12 * s, L * (-4 + 6 * s), 6 - 12 * s, L * (-2 + 6 * s)]) / L ** 2
            Nt = np.array([1 - s, s]); Bt = np.array([-1, 1]) / L
            dl = wgt * L / 2
            K[np.ix_(idx, idx)] += f(EI) * np.outer(B, B) * dl
            K[np.ix_(it, it)] += f(GJ) * np.outer(Bt, Bt) * dl
            M[np.ix_(idx, idx)] += f(m) * np.outer(Nw, Nw) * dl
            M[np.ix_(it, it)] += f(Ia) * np.outer(Nt, Nt) * dl
            M[np.ix_(idx, it)] += f(S) * np.outer(Nw, Nt) * dl
            M[np.ix_(it, idx)] += f(S) * np.outer(Nt, Nw) * dl
    for node, mp, Sp, Ip in point:
        M[3 * node, 3 * node] += mp
        M[3 * node + 2, 3 * node + 2] += Ip
        M[3 * node, 3 * node + 2] += Sp; M[3 * node + 2, 3 * node] += Sp
    free = list(range(3 * (clamp + 1), nd))
    return K, M, free


def modes(K, M, free, nmodes=8):
    Kf, Mf = K[np.ix_(free, free)], M[np.ix_(free, free)]
    w2, V = eigh(Kf, Mf)
    w2 = np.clip(w2, 0, None)
    return np.sqrt(w2[:nmodes]) / (2 * np.pi), V[:, :nmodes]


# ----------------------------------------------------------------------------------------------
# Theodorsen aero (Hodges & Pierce convention: h down, alpha nose-up, L up, M nose-up about EA)
def theodorsen_C(k):
    k = np.maximum(k, 1e-6)
    H1, H0 = hankel2(1, k), hankel2(0, k)
    return H1 / (H1 + 1j * H0)


def strip_aero(k, b, a, rho=RHO):
    """Per-unit-span aero 'mass' matrix A (2x2 complex) such that generalised forces = omega^2 A q,
    q = [h, alpha].  b semichord (m), a = EA position aft of midchord in semichords."""
    C = theodorsen_C(k)
    # Theodorsen in the time domain, evaluated for harmonic motion with omega = 1, V = b/k:
    #   L = pi rho b^2 (h'' + V a' - b a a'') + 2 pi rho V b C [V a + h' + b(1/2 - a) a']
    #   M = pi rho b^2 [b a h'' - V b (1/2 - a) a' - b^2 (1/8 + a^2) a''] + 2 pi rho V b^2 (a + 1/2) C [...]
    w, V, i = 1.0, b / k, 1j
    Lh = np.pi * rho * b ** 2 * (-w ** 2) + 2 * np.pi * rho * V * b * C * i * w
    La = np.pi * rho * b ** 2 * (V * i * w + b * a * w ** 2) + 2 * np.pi * rho * V * b * C * (V + b * (0.5 - a) * i * w)
    Mh = np.pi * rho * b ** 2 * (b * a * (-w ** 2)) + 2 * np.pi * rho * V * b ** 2 * (a + 0.5) * C * i * w
    Ma = np.pi * rho * b ** 2 * (-V * b * (0.5 - a) * i * w + b ** 2 * (1 / 8 + a ** 2) * w ** 2) \
        + 2 * np.pi * rho * V * b ** 2 * (a + 0.5) * C * (V + b * (0.5 - a) * i * w)
    # EOM generalised forces: F_h = -L (h positive down), F_alpha = M   ->   F = omega^2 A q
    Ahh, Aha, Aah, Aaa = -Lh, -La, Mh, Ma
    return np.array([[Ahh, Aha], [Aah, Aaa]])


def k_method(Kr, Mr, Aofk, bref, kvals):
    """Return arrays V[k,mode], f[k,mode], g[k,mode] (mode-tracked by eigenvector correlation)."""
    nm = Kr.shape[0]
    Kinv = np.linalg.inv(Kr)
    Vs, Fs, Gs = [], [], []
    prev = None
    for k in kvals:
        lam, vec = eig(Kinv @ (Mr + Aofk(k)))
        good = lam.real > 0
        om = np.where(good, 1 / np.sqrt(np.abs(lam.real)), np.nan)
        g = lam.imag / lam.real
        if prev is None:
            order = np.argsort(om)
        else:
            corr = np.abs(prev.conj().T @ vec)
            order = []
            for i in range(nm):
                c = corr[i].copy(); c[order] = -1
                order.append(int(np.argmax(c)))
            order = np.array(order)
        vec = vec[:, order]; vec /= np.linalg.norm(vec, axis=0)
        prev = vec
        om, g = om[order], g[order]
        Vs.append(om * bref / k); Fs.append(om / 2 / np.pi); Gs.append(g)
    return np.array(Vs), np.array(Fs), np.array(Gs)


def flutter_from_vg(V, G, g_s=0.0):
    """Lowest speed where any branch's required damping g crosses g_s upward (V increasing)."""
    best = (np.inf, None)
    for j in range(V.shape[1]):
        v, g = V[:, j], G[:, j]
        o = np.argsort(v); v, g = v[o], g[o]
        ok = np.isfinite(v) & np.isfinite(g)
        v, g = v[ok], g[ok]
        for i in range(len(v) - 1):
            if g[i] < g_s <= g[i + 1]:
                vf = v[i] + (g_s - g[i]) * (v[i + 1] - v[i]) / (g[i + 1] - g[i])
                if vf < best[0]:
                    best = (vf, j)
                break
    return best


def selftest_typical_section():
    """Hodges & Pierce Sec. 5.x example: mu=20, r^2=6/25, sigma=2/5, a=-1/5, x_theta=1/10 -> U_F/(b w_th) ~ 2.17."""
    b, rho, wth = 1.0, 1.0, 1.0
    mu, r2, sig, a, xth = 20.0, 6 / 25, 0.4, -0.2, 0.1
    m = mu * np.pi * rho * b ** 2
    M = np.array([[m, m * b * xth], [m * b * xth, m * r2 * b ** 2]])
    K = np.diag([m * (sig * wth) ** 2, m * r2 * b ** 2 * wth ** 2])
    kv = np.linspace(2.0, 0.05, 800)
    V, F, G = k_method(K, M, lambda k: strip_aero(k, b, a, rho), b, kv)
    vf, _ = flutter_from_vg(V, G)
    return vf / (b * wth)


def save_json(name, d):
    def conv(o):
        if isinstance(o, (np.floating,)): return float(o)
        if isinstance(o, (np.integer,)): return int(o)
        if isinstance(o, np.ndarray): return o.tolist()
        raise TypeError(type(o))
    with open(os.path.join(HERE, name), "w") as f:
        json.dump(d, f, indent=1, default=conv)


def rnd(d, n=3):
    """Round floats in nested dict/list for compact JSON."""
    if isinstance(d, dict): return {k: rnd(v, n) for k, v in d.items()}
    if isinstance(d, (list, tuple)): return [rnd(v, n) for v in d]
    if isinstance(d, (float, np.floating)):
        if not np.isfinite(d): return None
        return float(f"{d:.{n + 1}g}") if d != 0 else 0.0
    if isinstance(d, np.integer): return int(d)
    if isinstance(d, np.ndarray): return rnd(d.tolist(), n)
    return d


if __name__ == "__main__":
    print("typical-section flutter self-test U/(b w_theta) =", round(selftest_typical_section(), 3), "(H&P: ~2.17)")
    for lay in ([(49, "45")], [(80, "0/90"), (49, "45")], [(80, "0/90"), (80, "45")]):
        print(lay, {k: round(v, 4) for k, v in laminate(lay, "XPS_33").items()})
    s = wing_section(230, 0.10, laminate([(80, "0/90"), (49, "45")], "XPS_33"), [tube(12, 10)])
    print({k: (round(v, 4) if isinstance(v, float) else v) for k, v in s.items() if not isinstance(v, dict)})
