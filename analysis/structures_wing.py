"""Wing structures: load cases (a,b,c,e + nacelle share of d), spar options, skin/foam/spar section model,
deflection, layup and wing-mass estimate, XPS vs EPS.  Writes analysis/out_structures_wing.json and plots.

Run:  python3 analysis/structures_wing.py
"""
import os, json
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import structures_common as sc
from structures_common import tube, caps, laminate, chord, tc, G0, MASS, MASS_MAX, SEMI, Y_FUS, Y_NAC

# ----------------------------------------------------------------------------------------------
# Point masses carried by each half-wing
import sys as _sys
_sys.path.insert(0, os.path.join(sc.ROOT, "design"))
import mass_cg as _mc  # noqa: E402
_NAC = [(g, x) for n, g, x, y, z in _mc.ITEMS if n.startswith(("front motors", "front props", "front ESCs", "tilt servos",
                                                               "tilt pods", "ESC + servo covers", "tilt heads", "tilt shafts"))]
M_NAC = sum(g for g, _ in _NAC) / 2000.0       # per side, kg (mass_cg.py)
X_NAC_CG = sum(g * x for g, x in _NAC) / sum(g for g, _ in _NAC)   # mm
I_NAC_PITCH = M_NAC * 0.040 ** 2               # kg m^2 about own CG (pitch), rough
M_AIL_SERVO = 0.015
Y_AIL_SERVO = 420.0

# Fabrics
LAYUPS = {
    "1x49(45)": [(49, "45")],
    "1x80(45)": [(80, "45")],
    "1x105(45)": [(105, "45")],
    "49(45)+25(0/90)": [(49, "45"), (25, "0/90")],
    "80(0/90)+49(45)": [(80, "0/90"), (49, "45")],
    "80(0/90)+80(45)": [(80, "0/90"), (80, "45")],
    "2x49(0/90,45)": [(49, "0/90"), (49, "45")],
}
REINF = {   # local extra plies (both surfaces) over y-ranges, on top of the base layup
    "root": dict(y0=Y_FUS, y1=200.0, layers=[(80, "0/90")]),
    "nacelle": dict(y0=Y_NAC - 60, y1=Y_NAC + 60, layers=[(80, "45")]),
}

# Spar configurations per half-wing: list of (y0, y1, spar) with y from the centreline (mm).
JOIN_E = 175.0     # joiner engagement into each panel beyond the root rib
SPAR_CONFIGS = {
    # BASELINE (coordinator, after review): 12x10 |y|<=450 through the fuselage, 14x12 glass/CF sleeve bonded in each
    # panel slot (46..450) that slides onto it, 10x8 outer |y| 360..700 snug in the 12x10 bore (90 mm overlap)
    "BASE: 12x10 to 450 + 14x12 panel sleeve + 10x8 outer 360-700": [(0, 450, tube(12, 10)),
                                                                     (Y_FUS, 450, tube(14, 12, "cf_rollwrapped")),
                                                                     (360, 700, tube(10, 8))],
    # coordinator/CAD baseline 2026-12-06: continuous 12x10 |y|<=450 through fuselage (panels slide on),
    # 8x6 outer |y| 380..680 sleeved into the 12x10 bore, 4 mm CF pin at x=165 |y|<130, dihedral 0
    "CAD: 12x10 continuous to 450, 8x6 outer 380-680": [(0, 450, tube(12, 10)), (380, 680, tube(8, 6))],
    "CAD-mod: 12x10 to 450, 10x8 outer 360-700": [(0, 450, tube(12, 10)), (360, 700, tube(10, 8))],
    "CAD+socket: 12x10 to 450 in 14x12 socket 46-450, 8x6 outer": [(0, 450, tube(12, 10)), (Y_FUS, 450, tube(14, 12)),
                                                                     (380, 680, tube(8, 6))],
    "baseline_12x10_8x6": [(0, 600, tube(12, 10)), (560, 735, tube(8, 6))],
    "A: 12x10 joiner in 14x12 socket, 10x8 outer": [(0, Y_FUS + JOIN_E, tube(12, 10)), (Y_FUS, 400, tube(14, 12)),
                                                      (360, 700, tube(10, 8))],
    "A2: 12x10 joiner in 14x12 socket to y=340, 8x6 outer": [(0, Y_FUS + JOIN_E, tube(12, 10)), (Y_FUS, 340, tube(14, 12)),
                                                              (300, 690, tube(8, 6))],
    "B: 10x8 joiner in 12x10 socket, 8x6 outer": [(0, Y_FUS + JOIN_E, tube(10, 8)), (Y_FUS, 450, tube(12, 10)),
                                                    (410, 720, tube(8, 6))],
    "C: 14x12 joiner in 16x14 socket, 10x8 outer": [(0, Y_FUS + JOIN_E, tube(14, 12)), (Y_FUS, 380, tube(16, 14)),
                                                     (340, 700, tube(10, 8))],
    "D: CF strip caps 8x0.6->4x0.6 + balsa web, 12x10 joiner in 14x12 socket":
        [(0, Y_FUS + JOIN_E, tube(12, 10)), (Y_FUS, 260, tube(14, 12)), ("caps", 8.0, 4.0, 0.6, Y_FUS, 700)],
}
REC = "BASE: 12x10 to 450 + 14x12 panel sleeve + 10x8 outer 360-700"
REC_LAYUP = "1x80(45)"
BALSA_WEB = dict(t=2.0, rho=150.0)     # vertical-grain balsa web behind the caps (config D)


def spars_at(cfg, y):
    out = []
    for item in SPAR_CONFIGS[cfg]:
        if item[0] == "caps":
            _, w0, w1, t, y0, y1 = item
            if y0 <= y <= y1:
                w = w0 + (w1 - w0) * (y - y0) / (y1 - y0)
                out.append(caps(w, t))
        else:
            y0, y1, s = item
            if y0 <= y <= y1:
                out.append(s)
    return out


def skin_at(layup, foam, y, reinf=True):
    layers = list(LAYUPS[layup])
    if reinf:
        for r in REINF.values():
            if r["y0"] <= y <= r["y1"]:
                layers = layers + r["layers"]
    return laminate(layers, foam)


def in_aileron(y):
    a = sc.W["aileron"]
    return a["y_start"] <= y <= a["y_end"]


# ----------------------------------------------------------------------------------------------
def build_wing(cfg, layup="80(0/90)+49(45)", foam="XPS_33", n=151, reinf=True):
    """Spanwise arrays of section properties for one half wing (y in mm from centreline)."""
    y = np.unique(np.concatenate([np.linspace(0, SEMI, n), [Y_FUS, Y_NAC, Y_AIL_SERVO]]))
    rows = []
    for yy in y:
        sp = spars_at(cfg, yy)
        if yy < Y_FUS:      # inside fuselage: joiner tube(s) only
            EI = sum(s["E"] * s["I"] for s in sp)
            zmax = max(s["od"] / 2 for s in sp)
            rows.append(dict(y=yy, EI=EI, GJ=sum(s["G"] * s["J"] for s in sp), m=0.0, xcg=0, Ia_cg=0, xsc=0,
                             zmax_u=zmax, zmax_l=zmax, zna=0, sp=sp, spar_sig=[(s["name"], s["E"], s["od"] / 2) for s in sp],
                             Ex=1.0, c=float(chord(yy)), m_parts=dict(foam=0, skin=0, spar=sum(s["A"] * 1e-6 * s["rho"] for s in sp)),
                             web=0, inside=True))
            continue
        sk = skin_at(layup, foam, yy, reinf)
        s = sc.wing_section(float(chord(yy)), float(tc(yy)), sk, sp, foam,
                            hinge_frac=0.75 if in_aileron(yy) else None)
        sig = []
        for p in sp:
            if p["kind"] == "tube":
                sig.append((p["name"], p["E"], abs(s["zc_spar"] - s["zna"]) + p["od"] / 2))
            else:
                sig.append((p["name"], p["E"], max(s["zmax_u"], s["zmax_l"]) - sk["t"]))
        web = 0.0
        if any(p["kind"] == "caps" for p in sp):
            web = BALSA_WEB["t"] * s["h_spar"] * 1e-6 * BALSA_WEB["rho"]
        s.update(y=yy, sp=sp, spar_sig=sig, Ex=sk["Ex"], inside=False, web=web)
        s["m"] += web
        rows.append(s)
    return rows


def arr(rows, k):
    return np.array([r[k] for r in rows], float)


# ----------------------------------------------------------------------------------------------
def schrenk(y):
    """Normalised spanwise lift per unit span (integrates to 1 over the full span), y in mm."""
    yy = np.linspace(-SEMI, SEMI, 4001)
    c = chord(yy); cm = np.trapezoid(c, yy) / (2 * SEMI)
    f = 0.5 * (c / cm + 4 / np.pi * np.sqrt(np.clip(1 - (yy / SEMI) ** 2, 0, 1)))
    f /= np.trapezoid(f, yy)
    return np.interp(np.abs(y), yy[yy >= 0], f[yy >= 0])


def load_aero_file():
    p = os.path.join(sc.HERE, "out_wing_loads.json")
    if os.path.exists(p):
        try:
            return json.load(open(p))
        except Exception:
            return None
    return None


def integrate_loads(y, q, pts=()):
    """Shear V(y) and bending M(y) (outboard loads), q distributed (N/mm, + up), pts [(y, F up N)]."""
    V = np.zeros_like(y); M = np.zeros_like(y)
    for i in range(len(y)):
        sel = y >= y[i]
        V[i] = np.trapezoid(q[sel], y[sel]) + sum(F for yp, F in pts if yp >= y[i])
        M[i] = np.trapezoid(q[sel] * (y[sel] - y[i]), y[sel]) + sum(F * (yp - y[i]) for yp, F in pts if yp >= y[i])
    return V, M / 1000.0   # N, N m


def integrate_torque(y, t, pts=()):
    """Torque T(y) (N m, + nose-up) from distributed t (N m/mm) and points [(y, T)]."""
    T = np.zeros_like(y)
    for i in range(len(y)):
        sel = y >= y[i]
        T[i] = np.trapezoid(t[sel], y[sel]) + sum(Tp for yp, Tp in pts if yp >= y[i])
    return T


def load_cases(rows, mass=MASS):
    """Ultimate load cases for a half wing.  Returns dict case -> dict(V, M, T, desc)."""
    y = arr(rows, "y"); c = arr(rows, "c"); m = arr(rows, "m") / 1000.0      # kg/mm
    xea = np.array([r["xsc"] if not r["inside"] else 0.25 * r["c"] for r in rows])
    xcg = np.array([r["xcg"] if not r["inside"] else 0.25 * r["c"] for r in rows])
    Wt = mass * G0
    lift_shape = schrenk(y)
    aero = load_aero_file()
    if aero is not None and "y_mm" in aero and "lift_per_span_norm" in aero:
        lift_shape = np.interp(y, aero["y_mm"], aero["lift_per_span_norm"])
    i_nac = int(np.argmin(abs(y - Y_NAC)))
    x_ea_nac = xea[i_nac]
    cases = {}
    cm0, cm_d = -0.065, -0.2165 * 0.8           # RG15 Cm0, thin-airfoil dCm/d(delta) for 25 % aileron
    qd = 0.5 * sc.RHO * sc.V_DIVE ** 2

    def flight(n, mass_, V_kts=None, desc=""):
        Wt_ = mass_ * G0
        q = n * Wt_ * lift_shape - n * m * G0                       # N/mm
        pts = [(Y_NAC, -n * M_NAC * G0), (Y_AIL_SERVO, -n * M_AIL_SERVO * G0)]
        Vv, Mm = integrate_loads(y, q, pts)
        # torsion about EA: lift at c/4, inertia at local CG, nacelle inertia ahead of EA, aero Cm at speed
        Vspd = V_kts
        qdyn = 0.5 * sc.RHO * Vspd ** 2
        tq = (n * Wt_ * lift_shape) * (xea - 0.25 * c) / 1000.0 / 1000.0 \
            - n * m * G0 * (xea - xcg) / 1000.0 / 1000.0 \
            + qdyn * cm0 * (c / 1000.0) ** 2 / 1000.0
        tq[y < Y_FUS] = 0
        Tn = -n * M_NAC * G0 * (x_ea_nac - X_NAC_CG) / 1000.0
        T = integrate_torque(y, tq, [(Y_NAC, Tn)])
        return dict(V=Vv, M=Mm, T=T, desc=desc)

    # (a) +6 g ultimate at 2.6 kg, at manoeuvre speed (CLmax~1.2) and at dive (+6 g pull-out at V_D)
    VA = np.sqrt(6 * Wt / (0.5 * sc.RHO * 0.28125 * 1.2))
    cases["a_6g_VA"] = flight(6.0, mass, VA, f"+6 g ult (4 g x1.5) at {mass} kg, V_A={VA:.1f} m/s, Schrenk")
    cases["a_6g_VD"] = flight(6.0, mass, sc.V_DIVE, "+6 g ult pull-out at V_D=42 m/s (max Cm torsion)")
    cases["a_6g_3kg"] = flight(6.0, MASS_MAX, VA, "+6 g ult at max mass 3.0 kg (off-design check)")
    cases["neg_3g"] = flight(-3.0, mass, sc.V_DIVE, "-3 g ult (-2 g x1.5) at V_D")
    # full aileron at V_D (adds torsion only, 15 deg)
    d = cases["a_6g_VD"]
    ta = np.where([in_aileron(v) for v in y], qd * cm_d * np.radians(15) * (c / 1000.0) ** 2 / 1000.0, 0)
    cases["a_6g_VD"]["T"] = d["T"] + integrate_torque(y, ta)
    cases["a_6g_VD"]["desc"] += " + 15 deg aileron"

    # (b) hover, dynamic factor 2, ultimate x1.5: thrust W/3 per front motor at the nacelle
    f = 2.0 * 1.5
    T_front = Wt / 3.0
    q = -f * m * G0
    pts = [(Y_NAC, f * (T_front - M_NAC * G0))]
    Vv, Mm = integrate_loads(y, q, pts)
    # thrust acts at the pivot (x=-110), vertical: nose-up torque about EA
    Tn = f * T_front * (x_ea_nac - sc.X_PIVOT) / 1000.0 - f * M_NAC * G0 * (x_ea_nac - X_NAC_CG) / 1000.0
    cases["b_hover_2x"] = dict(V=Vv, M=Mm, T=integrate_torque(y, np.zeros_like(y), [(Y_NAC, Tn)]),
                               desc="hover: front thrust W/3 at y=270 vs fuselage at root, x2 dynamic, x1.5 ult")
    # (b2) single motor at its max static thrust 2.5 kg (full pack, full throttle), x1.5
    Tmax = sc.T_FRONT_MAX
    pts = [(Y_NAC, 1.5 * (Tmax - M_NAC * G0))]
    Vv, Mm = integrate_loads(y, -1.5 * m * G0, pts)
    Tn = 1.5 * Tmax * (x_ea_nac - sc.X_PIVOT) / 1000.0
    cases["b_hover_maxthrust"] = dict(V=Vv, M=Mm, T=integrate_torque(y, 0 * y, [(Y_NAC, Tn)]),
                                      desc="one front motor at 2.5 kg max static thrust, x1.5 ult")

    # (c) 8 g landing on fuselage skids: wing/nacelle inertia downward
    def inertia(n, desc, pts_extra=()):
        q = -n * m * G0
        pts = [(Y_NAC, -n * M_NAC * G0), (Y_AIL_SERVO, -n * M_AIL_SERVO * G0)] + list(pts_extra)
        Vv, Mm = integrate_loads(y, q, pts)
        tq = -n * m * G0 * (xea - xcg) / 1e6
        tq[y < Y_FUS] = 0
        Tn = -n * M_NAC * G0 * (x_ea_nac - X_NAC_CG) / 1000.0
        T = integrate_torque(y, tq, [(Y_NAC, Tn)])
        return dict(V=Vv, M=Mm, T=T, desc=desc)
    cases["c_land_8g_fuselage_skids"] = inertia(8.0, "8 g hard VTOL landing, skids on fuselage (ultimate)")
    # (c2) 8 g landing with front legs under the nacelles (alternative layout): fuselage mass hangs on wing
    m_wings = 2 * np.trapezoid(m, y) + 2 * (M_NAC + M_AIL_SERVO)
    m_fus = mass - m_wings
    share_front = 2 / 3      # tricycle-ish: 2/3 of fuselage mass to the two nacelle legs (CG ahead of rear skid)
    R_leg = 8.0 * (m_fus * share_front / 2 + M_NAC) * G0
    q = -8.0 * m * G0
    pts = [(Y_NAC, R_leg - 8.0 * M_NAC * G0), (Y_AIL_SERVO, -8.0 * M_AIL_SERVO * G0)]
    Vv, Mm = integrate_loads(y, q, pts)
    Tn = R_leg * (x_ea_nac - (-60.0)) / 1000.0
    cases["c_land_8g_nacelle_legs"] = dict(V=Vv, M=Mm, T=integrate_torque(y, 0 * y, [(Y_NAC, Tn)]),
                                           desc="8 g landing on legs under nacelles (NOT recommended), leg at x=-60")
    # (e) 10 g crash / belly landing
    cases["e_crash_10g"] = inertia(10.0, "10 g crash / belly landing (wing inertia, fuselage stops)")
    return cases, dict(VA=VA, m_half_wing_dist=np.trapezoid(m, y), m_fus=m_fus, R_leg=R_leg)


# ----------------------------------------------------------------------------------------------
def check_config(cfg, layup="80(0/90)+49(45)", foam="XPS_33", reinf=True, rows=None):
    rows = rows or build_wing(cfg, layup, foam, reinf=reinf)
    cases, info = load_cases(rows)
    y = arr(rows, "y"); EI = arr(rows, "EI") * 1e-6        # N m^2
    out = dict(cases={})
    eps_allow = []
    for r in rows:
        if r["inside"]:
            eps_allow.append(np.inf)
        else:
            sk = skin_at(layup, foam, r["y"], reinf)
            eps_allow.append(sc.wrinkle_stress(sk["Ex"], foam) / sk["Ex"])
    eps_allow = np.array(eps_allow)
    worst = dict(spar_MS=np.inf, skin_MS=np.inf)
    for name, cs in cases.items():
        M = cs["M"]
        kappa = M / EI                                            # 1/m
        zu = arr(rows, "zmax_u") / 1000; zl = arr(rows, "zmax_l") / 1000
        eps_skin = np.where(kappa > 0, kappa * zu, -kappa * zl)   # compressive strain magnitude in skin
        eps_skin[[r["inside"] for r in rows]] = 0
        sig_spar = np.zeros_like(y); ms_spar = np.full_like(y, np.inf)
        for i, r in enumerate(rows):
            for (nm, E, z), p in zip(r["spar_sig"], r["sp"]):
                s = E * abs(kappa[i]) * z / 1000.0               # MPa
                sig_spar[i] = max(sig_spar[i], s)
                ms_spar[i] = min(ms_spar[i], p["sig_allow"] / max(s, 1e-9) - 1)
        ms_skin = eps_allow / np.maximum(eps_skin, 1e-12) - 1
        # deflection: clamp at centreline (slope 0 by symmetry)
        th = np.concatenate([[0], np.cumsum(0.5 * (kappa[1:] + kappa[:-1]) * np.diff(y / 1000))])
        w = np.concatenate([[0], np.cumsum(0.5 * (th[1:] + th[:-1]) * np.diff(y / 1000))])
        i_ms = int(np.argmin(ms_spar)); i_sk = int(np.argmin(ms_skin))
        out["cases"][name] = dict(desc=cs["desc"], M_centre_Nm=M[0], M_root_rib_Nm=float(np.interp(Y_FUS, y, M)),
                                  V_root_N=float(np.interp(Y_FUS, y, cs["V"])), T_root_Nm=float(np.interp(Y_FUS, y, cs["T"])),
                                  spar_sig_max_MPa=sig_spar.max(), spar_MS_min=ms_spar[i_ms], spar_MS_at_y=y[i_ms],
                                  skin_comp_strain_max_pct=100 * eps_skin.max(), skin_wrinkle_MS_min=ms_skin[i_sk],
                                  skin_MS_at_y=y[i_sk], tip_defl_mm=1000 * w[-1])
        worst["spar_MS"] = min(worst["spar_MS"], ms_spar[i_ms])
        if name == "a_6g_VA":
            out["n_fail_at_2.6kg"] = 6.0 * (1 + min(ms_spar.min(), ms_skin.min()))
            out["n_fail_mode"] = "spar" if ms_spar.min() < ms_skin.min() else "skin wrinkling"
        worst["skin_MS"] = min(worst["skin_MS"], ms_skin[i_sk])
        cs.update(sig_spar=sig_spar, eps_skin=eps_skin, w=w, ms_skin=ms_skin, ms_spar=ms_spar)
    # 1 g deflection
    out["tip_defl_1g_mm"] = out["cases"]["a_6g_VA"]["tip_defl_mm"] / 6
    out["tip_defl_4g_limit_mm"] = out["cases"]["a_6g_VA"]["tip_defl_mm"] / 1.5
    out["worst"] = worst
    out["eps_wrinkle_allow_pct_base"] = 100 * float(np.median(eps_allow[np.isfinite(eps_allow)]))
    # spar mass (both halves; joiner counted once through the fuselage)
    ms = 0.0; parts = []
    for item in SPAR_CONFIGS[cfg]:
        if item[0] == "caps":
            _, w0, w1, t, y0, y1 = item
            mm = 2 * 2 * (w0 + w1) / 2 * t * (y1 - y0) * 1e-9 * sc.MAT["cf_strip"]["rho"] * 1000
            web = 2 * np.trapezoid(arr(rows, "web"), y / 1000) * 1000
            parts.append((f"caps {w0}->{w1}x{t} + balsa web", mm + web)); ms += mm + web
        else:
            y0, y1, s = item
            L = (y1 - y0) * 2 if y0 > 0 else 2 * y1
            mm = s["A"] * L * 1e-9 * s["rho"] * 1000
            parts.append((f"{s['name']} {L:.0f} mm", mm)); ms += mm
    out["spar_mass_g"] = ms; out["spar_parts"] = parts
    out["EI_root_Nm2"] = float(np.interp(Y_FUS + 1, y, EI))
    out["EI_root_parts"] = {k: v * 1e-6 for k, v in rows[int(np.argmin(abs(y - (Y_FUS + 1))))]["EI_parts"].items()} \
        if "EI_parts" in rows[int(np.argmin(abs(y - (Y_FUS + 1))))] else {}
    return out, rows, cases, info


def wing_mass(rows, layup, foam, reinf=True):
    y = arr(rows, "y"); sel = y >= Y_FUS
    parts = {}
    for k in ("foam", "skin", "spar"):
        parts[k] = 2 * np.trapezoid([r["m_parts"][k] for r in np.array(rows)[sel]], y[sel] / 1000) * 1000
    parts["web"] = 2 * np.trapezoid(arr(rows, "web")[sel], y[sel] / 1000) * 1000
    parts["joiner_in_fuselage"] = sum(s["A"] * 2 * Y_FUS * 1e-9 * s["rho"] * 1000 for s in rows[0]["sp"])
    # extras: root ribs (1.5 mm ply 2x), nacelle saddles/ribs, aileron hinge webs (49 g glass + resin),
    # aileron horns, bonding resin for spar, LE/TE protection
    parts["root_ribs_ply"] = 2 * (0.0035 * 1.5e-3 * 680 * 1000)     # rib area ~35 cm^2 each
    parts["nacelle_hardpoints"] = 2 * 22.0                         # see structures_nacelle.py
    parts["aileron_hinge_webs"] = 2 * 0.34 * 0.016 * 140           # web ~16 mm high, ~140 g/m^2 laminate both faces
    parts["spar_bond_resin_misc"] = 12.0
    parts["total"] = sum(v for k, v in parts.items())
    return parts


# ----------------------------------------------------------------------------------------------
def main():
    res = {"assumptions": dict(
        mass_kg=MASS, nacelle_mass_kg=M_NAC, nacelle_cg_x_mm=X_NAC_CG, lift_distribution="Schrenk (aero file if present)",
        ultimate_factor=1.5, spar_materials={k: sc.MAT[k] for k in ("cf_pultruded", "cf_rollwrapped", "cf_strip")},
        foams=sc.FOAM, glass_lamina=sc.GLASS, wrinkling="Hoff sigma=0.5(Ef Ec Gc)^(1/3)",
        joiner_engagement_mm=JOIN_E, reinforcements=REINF)}
    aero = load_aero_file()
    res["aero_loads_file_used"] = aero is not None
    # 1. spar options, base layup, XPS
    opts = {}
    store = {}
    for cfg in SPAR_CONFIGS:
        o, rows, cases, info = check_config(cfg)
        opts[cfg] = o; store[cfg] = (rows, cases)
    res["spar_options_XPS_80+49"] = opts
    res["load_info"] = info
    # 2. foam & layup matrix for the recommended spar
    mat = {}
    for foam in sc.FOAM:
        for lay in LAYUPS:
            o, rows, cases, _ = check_config(REC, lay, foam)
            wm = wing_mass(rows, lay, foam)
            mat[f"{foam} | {lay}"] = dict(spar_MS=o["worst"]["spar_MS"], skin_wrinkle_MS=o["worst"]["skin_MS"],
                                          wrinkle_strain_allow_pct=o["eps_wrinkle_allow_pct_base"],
                                          tip_defl_6g_mm=o["cases"]["a_6g_VA"]["tip_defl_mm"],
                                          wing_mass_g=wm["total"], mass_breakdown_g=wm)
    res["foam_layup_matrix_specA"] = mat
    res["recommended_spar"] = REC
    # load summary for recommended
    o, rows, cases, info = check_config(REC, REC_LAYUP)
    res["recommended"] = o
    rec_rows, rec_cases = rows, cases
    # speed envelope: lift-limited load factor vs structural failure load factor
    Wt = sc.MASS * G0
    nf = o["n_fail_at_2.6kg"]
    res["speed_envelope"] = dict(
        n_fail_2p6kg=nf, n_fail_3kg=nf * sc.MASS / MASS_MAX,
        n_lift_limited={str(v): 1.25 * 0.5 * sc.RHO * v ** 2 * 0.28125 / Wt for v in (36, 42, 50, 58)},
        V_where_full_stick_pull_breaks_wing_2p6kg=float(np.sqrt(2 * nf * Wt / (sc.RHO * 0.28125 * 1.25))),
        T_root_6g_VD_Nm=o["cases"]["a_6g_VD"]["T_root_Nm"],
        pin_load_6g_VD_N=abs(o["cases"]["a_6g_VD"]["T_root_Nm"]) * 1000 / 101.0,
        skin_shear_flow_root_N_per_mm=abs(o["cases"]["a_6g_VD"]["T_root_Nm"]) * 1000 / (2 * rows[[r["y"] for r in rows].index(Y_FUS)]["A_enc"]),
        note="V_D=58 m/s in a_6g_VD/neg_3g (Cm0 + 15 deg aileron torsion scale with q). Bending cases are n-limited: "
             "above the V where full-stick pull reaches n_fail the FC must limit g (pitch rate/stick shaping), not THR_MAX.")
    res["recommended_layup"] = REC_LAYUP
    res["recommended_mass_g"] = wing_mass(rows, REC_LAYUP, "XPS_33")
    # joiner bearing / transfer
    Mroot = max(abs(c["M_root_rib_Nm"]) for c in o["cases"].values())
    Mc = max(abs(c["M_centre_Nm"]) for c in o["cases"].values())
    d = 12.0
    j = {}
    for Le in (100, 125, 150, 175, 200):
        p = 6 * Mroot * 1000 / (d * Le ** 2)   # MPa, rigid plug in socket, triangular bearing
        j[str(Le)] = p
    t12 = tube(12, 10)
    res["joiner"] = dict(tube="12x10 pultruded, continuous 900 mm (|y|<=450), panels slide on", M_centre_ult_Nm=Mc,
                         sigma_centre_MPa=Mc * 1000 * 6 / t12["I"], MS=t12["sig_allow"] / (Mc * 1000 * 6 / t12["I"]) - 1,
                         M_root_rib_ult_Nm=Mroot, bearing_pressure_vs_engagement_MPa=j,
                         fuselage_bearing=dict(note="joiner bears in printed PA-CF saddles in both fuselage side walls",
                                               shear_per_side_N=max(abs(c["V_root_N"]) for c in o["cases"].values()),
                                               saddle_bearing_MPa=max(abs(c["V_root_N"]) for c in o["cases"].values()) / (12 * 12)),
                         rear_pin=dict(T_root_ult_Nm=max(abs(c["T_root_Nm"]) for c in o["cases"].values() if "under nacelles" not in c["desc"]),
                                       arm_mm=101.0))
    rp = res["joiner"]["rear_pin"]
    rp["pin_shear_N"] = rp["T_root_ult_Nm"] * 1000 / rp["arm_mm"]
    rp["recommend"] = "4 mm CF pin at x=165 (CAD) carries the root torque couple; bearing in printed/ply root-rib bush"
    rp["pin_4mm_bearing_MPa_in_10mm_rib"] = rp["pin_shear_N"] / (4 * 10)
    rp["pin_4mm_bending_MPa_10mm_lever"] = rp["pin_shear_N"] * 10 / (np.pi * 4 ** 3 / 32)
    rp["M4_nylon_shear_N"] = sc.MAT["nylon66"]["tau_u"] * 8.78 * 1.0
    # 8x6 outer tube inside the 12x10 bore (CAD): moment at the end of the main tube must transfer over the overlap
    o2, r2, c2, _ = check_config(REC, REC_LAYUP)
    y2 = arr(r2, "y")
    sl = {}
    for nm_, (yo0, yo1, d_) in {"8x6 in 10 bore, overlap 380-450": (380, 450, 8.0),
                                "10x8 in 10 bore, overlap 360-450": (360, 450, 10.0)}.items():
        Mx = max(abs(float(np.interp(450, y2, c_["M"]))) for c_ in c2.values())
        Le = 450 - yo0
        sl[nm_] = dict(M_at_tube_end_Nm=Mx, overlap_mm=Le, bearing_MPa=6 * Mx * 1000 / (d_ * Le ** 2),
                       radial_gap_mm=(10.0 - d_) / 2)
    res["outer_tube_sleeve"] = sl
    sc.save_json("out_structures_wing.json", sc.rnd(res))

    # ---------------------------------------------------------------- plots
    rows, cases = rec_rows, rec_cases
    y = arr(rows, "y")
    fig, ax = plt.subplots(2, 2, figsize=(12, 8))
    for name, cs in cases.items():
        ls = "--" if ("legs" in name or "3kg" in name) else "-"
        ax[0, 0].plot(y, cs["V"], ls, label=name); ax[0, 1].plot(y, cs["M"], ls, label=name)
        ax[1, 0].plot(y, cs["T"], ls, label=name)
    ax[0, 0].set_ylabel("shear V [N]"); ax[0, 1].set_ylabel("bending M [N m]"); ax[1, 0].set_ylabel("torque T [N m] (+nose up)")
    for a in ax.flat[:3]:
        a.axvline(Y_FUS, c="k", lw=.5); a.axvline(Y_NAC, c="gray", lw=.5, ls=":"); a.grid(alpha=.3); a.set_xlabel("y [mm]")
    ax[0, 1].legend(fontsize=7)
    ax[1, 1].plot(y, arr(rows, "EI") * 1e-6, label="EI total")
    ax[1, 1].plot(y, [r.get("EI_parts", {}).get("spar", r["EI"]) * 1e-6 for r in rows], label="EI spar only")
    ax[1, 1].plot(y, [r.get("EI_parts", {}).get("skin", 0) * 1e-6 for r in rows], label="EI glass skin")
    ax[1, 1].plot(y, arr(rows, "GJ") * 1e-6, label="GJ total")
    ax[1, 1].set_ylabel("N m^2"); ax[1, 1].legend(); ax[1, 1].grid(alpha=.3); ax[1, 1].set_xlabel("y [mm]")
    fig.suptitle(f"Half-wing ultimate loads & stiffness — {REC}, XPS, {REC_LAYUP} + root/nacelle patches")
    fig.tight_layout(); fig.savefig(os.path.join(sc.PLOTS, "structures_wing_loads.png"), dpi=110); plt.close(fig)

    fig, ax = plt.subplots(1, 3, figsize=(15, 4.5))
    for cfg in SPAR_CONFIGS:
        r_, c_ = store[cfg]
        yy = arr(r_, "y"); cs = c_["a_6g_VA"]
        ax[0].plot(yy, cs["sig_spar"], label=cfg[:40]); ax[1].plot(yy, 100 * cs["eps_skin"], label=cfg[:40])
        ax[2].plot(yy, 1000 * cs["w"], label=cfg[:40])
    for foam in sc.FOAM:
        sk = skin_at("80(0/90)+49(45)", foam, 500, False)
        ax[1].axhline(100 * sc.wrinkle_stress(sk["Ex"], foam) / sk["Ex"], ls="--", c="r" if "EPS" in foam else "g",
                      label=f"wrinkle allow {foam}")
    ax[0].set_ylabel("max spar stress, +6 g ult [MPa]"); ax[1].set_ylabel("upper skin comp. strain [%]")
    ax[2].set_ylabel("deflection +6 g ult [mm]")
    for a in ax: a.grid(alpha=.3); a.set_xlabel("y [mm]"); a.legend(fontsize=6)
    fig.tight_layout(); fig.savefig(os.path.join(sc.PLOTS, "structures_spar_options.png"), dpi=110); plt.close(fig)
    return res


if __name__ == "__main__":
    r = main()
    for k, v in r["spar_options_XPS_80+49"].items():
        print(f"{k[:55]:55s} spar MS {v['worst']['spar_MS']:.2f}  skin MS {v['worst']['skin_MS']:.2f}  "
              f"tip6g {v['cases']['a_6g_VA']['tip_defl_mm']:.0f} mm  spar {v['spar_mass_g']:.0f} g  EIroot {v['EI_root_Nm2']:.0f} "
              f"n_fail {v['n_fail_at_2.6kg']:.1f} ({v['n_fail_mode']}) EIparts {sc.rnd(v['EI_root_parts'],2)}")
    for k, v in r["foam_layup_matrix_specA"].items():
        print(f"{k:32s} spar MS {v['spar_MS']:.2f} skin MS {v['skin_wrinkle_MS']:.2f} eps_allow {v['wrinkle_strain_allow_pct']:.3f}% "
              f"tip {v['tip_defl_6g_mm']:.0f} mm  wing {v['wing_mass_g']:.0f} g")
    for k, v in r["recommended"]["cases"].items():
        print(k, {kk: (round(vv, 2) if isinstance(vv, float) else vv) for kk, vv in v.items() if kk != "desc"})
    print(json.dumps(sc.rnd(r["joiner"]), indent=1))
    print(sc.rnd(r["recommended_mass_g"]))
