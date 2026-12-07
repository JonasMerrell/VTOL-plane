"""
Reusable aerodynamic model of the VTOL tilt-tricopter plane.

    import aero_model as am
    P   = am.load_params()                       # design/params.json
    ap  = am.build_airplane(P)                   # asb.Airplane (wing, H-tail, fin, pod, boom, nacelles)
    r   = am.aero(P, V=25, alpha=2.0, de=-1.0)   # AeroBuildup + VLM downwash + drag build-up extras
    t   = am.trim(P, V=25, mass_kg=2.6)           # alpha, elevator, CL, CD, D, P_aero

Conventions
    params.json is in mm, deg; everything returned here is SI (m, N, W) unless named *_mm / *_deg.
    Geometry axes: +X aft from wing-root LE, +Y right, +Z up (same as params.json).
    Control deflections in degrees, asb convention: positive = trailing edge down
    (elevator +  -> nose down; aileron + -> right aileron TE down -> roll left; rudder sign see
    out_aero.json "conventions").

Modelling notes / assumptions (things not in params.json)
    * Wing: straight taper root->tip, 1/4-chord unswept, dihedral from params (0 deg per CAD), linear twist
      (root incidence 1.5 deg, tip 0 deg), RG15 thickened about its camber line to 10 % at root,
      linearly blended to stock 8.9 % at tip.  Wing passes through the pod (gross area as S_ref).
    * H-tail and fin: straight hinge line (elevator/rudder 35 % chord), NACA0009, boom z=-5, H-tail
      z=+4, fin on top of the stab, 66 mm ventral fin x=770..875 (CAD, 2026-12-06).  `htail_incidence_deg` (default 0) is an extra knob.
    * Fuselage pod: rounded-rectangle (superellipse n=2.5) 92 x 100 mm, nose x=-360, full section
      x=-200..+200, tapering to a 30 mm tail cone at x=440; centreline z=-22 mm (wing chord plane z=0).
      Wing-body vertical-position dihedral effect added to Cl_beta (DATCOM), see wing_body_Clb().
    * Boom: 16 mm tube x=440..900 (the part inside the pod is not wetted).
    * Nacelles: 40 mm x 150 mm bodies of revolution at y=+-270, x=-170..-20, z=0.
    * AeroBuildup has no wing->tail downwash.  It is added here from a wing-only VLM
      (epsilon = eps0 + deps/dalpha * alpha, averaged over the H-tail span) by re-twisting the
      H-tail, so AeroBuildup trim/NP results include downwash.
    * Extra drag not in AeroBuildup (q * CdA, m^2): stopped rear motor + prop, rear motor mount,
      misc. (GPS mast, camera, pitot, antennas, servo horns), plus an allowance (default 12 %) of
      all parasite drag for interference / excrescence / cooling.
"""
from __future__ import annotations

import copy
import functools
import json
import os

import aerosandbox as asb
import aerosandbox.numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PARAMS_PATH = os.path.join(HERE, "..", "design", "params.json")

G = 9.80665
RHO = 1.225
NU = 1.46e-5

# --------------------------------------------------------------------------------------
# Assumptions that are not (yet) in params.json.  Override by passing P["aero_assumptions"].
DEFAULT_ASSUMPTIONS = {
    "fuse_zc_mm": -22.0,          # pod centreline height (CAD 2026-12: 92x100 pod centred z=-22, wing chord plane z=0)
    "boom_z_mm": -5.0,            # boom axis (CAD)
    "htail_z_mm": 4.0,            # H-stab on top of boom (CAD)
    "fin_root_z_mm": 8.0,         # fin sits on top of the stab
    "ventral_fin": {"x0_mm": 770.0, "x1_mm": 875.0, "height_mm": 66.0},  # ventral fin / skid under the boom (CAD)
    "rear_prop_z_mm": 90.0,       # rear prop disc height (CAD): stopped-prop drag acts here (pitch-up moment)
    "nacelle_x0_mm": -170.0, "nacelle_x1_mm": -20.0, "nacelle_dia_mm": 40.0,
    "htail_incidence_deg": 0.0,   # relative to wing-root chord line (x axis)
    "allowance_frac": 0.12,       # interference / excrescence / cooling on parasite drag
    # --- stopped rear motor + prop, CdA in m^2 (see estimate_rear_prop_cda) ---
    "rear_prop_stop": "random",
    "cg_z_mm": -14.0,             # from mass_properties() point-mass model   # "aligned" | "random" | "worst"
    "misc_cda_m2": 0.00025,       # GPS mast, FPV cam, pitot, antennas, servo horns, skids
    "model_size": "large",
    "tail_trip_xtr": None,        # e.g. 0.15 -> force transition on H-tail/fin (turbulator) in NeuralFoil
}


# CAD-model updates not yet in params.json (coordinator, 2026-12-06).  Applied in memory only.
CAD_UPDATE = {"wing.dihedral_deg": 0.0}


def load_params(path: str = PARAMS_PATH, apply_cad_update: bool = True) -> dict:
    with open(path) as f:
        P = json.load(f)
    if apply_cad_update:
        for k, v in CAD_UPDATE.items():
            a, b_ = k.split(".")
            P[a][b_] = v
    P.setdefault("aero_assumptions", {})
    for k, v in DEFAULT_ASSUMPTIONS.items():
        P["aero_assumptions"].setdefault(k, v)
    return P


def A(P, k):
    return P.get("aero_assumptions", {}).get(k, DEFAULT_ASSUMPTIONS[k])


# --------------------------------------------------------------------------------------
# Airfoils
@functools.lru_cache(maxsize=64)
def rg15_thickness(t_over_c: float) -> asb.KulfanAirfoil:
    """RG15 with thickness scaled about its camber line to t_over_c (stock 8.92 %)."""
    base = asb.Airfoil("rg15").normalize()
    x = (1 - np.cos(np.linspace(0, np.pi, 121))) / 2
    up = base.upper_coordinates()[::-1]  # LE->TE
    lo = base.lower_coordinates()
    yu = np.interp(x, up[:, 0], up[:, 1])
    yl = np.interp(x, lo[:, 0], lo[:, 1])
    cam, th = (yu + yl) / 2, (yu - yl)
    k = t_over_c / th.max()
    yu2, yl2 = cam + k * th / 2, cam - k * th / 2
    coords = np.concatenate([np.stack([x[::-1], yu2[::-1]], 1), np.stack([x[1:], yl2[1:]], 1)])
    return asb.Airfoil(name=f"rg15_t{t_over_c:.4f}", coordinates=coords).to_kulfan_airfoil()


class _TrippedKulfan(asb.KulfanAirfoil):
    xtr = 1.0

    def get_aero_from_neuralfoil(self, *args, **kwargs):
        kwargs.setdefault("xtr_upper", self.xtr)
        kwargs.setdefault("xtr_lower", self.xtr)
        return super().get_aero_from_neuralfoil(*args, **kwargs)


@functools.lru_cache(maxsize=8)
def naca(name: str, xtr: float | None = None) -> asb.KulfanAirfoil:
    k = asb.Airfoil(name).to_kulfan_airfoil()
    if xtr is None:
        return k
    t = _TrippedKulfan(name=name + "_tripped", lower_weights=k.lower_weights, upper_weights=k.upper_weights,
                       leading_edge_weight=k.leading_edge_weight, TE_thickness=k.TE_thickness)
    t.xtr = xtr
    return t


# --------------------------------------------------------------------------------------
# Geometry helpers
def wing_geom(P) -> dict:
    w = P["wing"]
    b, cr, ct = w["span"] / 1e3, w["root_chord"] / 1e3, w["tip_chord"] / 1e3
    lam = ct / cr
    S = b * (cr + ct) / 2
    mac = 2 / 3 * cr * (1 + lam + lam ** 2) / (1 + lam)
    y_mac = b / 6 * (1 + 2 * lam) / (1 + lam)
    sweep_c4 = np.radians(w.get("quarter_chord_sweep_deg", 0.0))
    x_le = lambda y: 0.25 * (cr - ct) * abs(y) / (b / 2) + abs(y) * np.tan(sweep_c4)
    x_le_mac = x_le(y_mac)
    return dict(b=b, cr=cr, ct=ct, lam=lam, S=S, AR=b ** 2 / S, mac=mac, y_mac=y_mac,
                x_le_mac=x_le_mac, x_ac_mac=x_le_mac + 0.25 * mac,
                chord=lambda y: cr - (cr - ct) * abs(y) / (b / 2), x_le=x_le)


def tail_geom(P) -> dict:
    h, v = P["htail"], P["vtail"]
    Sh = h["span"] / 1e3 * (h["root_chord"] + h["tip_chord"]) / 2e3
    Sv = v["height"] / 1e3 * (v["root_chord"] + v["tip_chord"]) / 2e3
    lam_h = h["tip_chord"] / h["root_chord"]
    mac_h = 2 / 3 * h["root_chord"] / 1e3 * (1 + lam_h + lam_h ** 2) / (1 + lam_h)
    yh = h["span"] / 2e3 / 3 * (1 + 2 * lam_h) / (1 + lam_h)
    hinge_h = 1 - h["elevator_chord_frac"]
    ch = lambda y: h["root_chord"] - (h["root_chord"] - h["tip_chord"]) * y * 1e3 / (h["span"] / 2)
    x_le_h = lambda y: (h["x_le"] + hinge_h * (h["root_chord"] - ch(y))) / 1e3
    x_ac_h = x_le_h(yh) + 0.25 * mac_h
    lam_v = v["tip_chord"] / v["root_chord"]
    mac_v = 2 / 3 * v["root_chord"] / 1e3 * (1 + lam_v + lam_v ** 2) / (1 + lam_v)
    zv = v["height"] / 1e3 / 3 * (1 + 2 * lam_v) / (1 + lam_v)
    hinge_v = 1 - v["rudder_chord_frac"]
    cv = lambda z: v["root_chord"] - (v["root_chord"] - v["tip_chord"]) * z * 1e3 / v["height"]
    x_le_v = lambda z: (v["x_le"] + hinge_v * (v["root_chord"] - cv(z))) / 1e3
    x_ac_v = x_le_v(zv) + 0.25 * mac_v
    return dict(Sh=Sh, Sv=Sv, mac_h=mac_h, x_ac_h=x_ac_h, mac_v=mac_v, x_ac_v=x_ac_v, z_mac_v=zv,
                bh=h["span"] / 1e3, hv=v["height"] / 1e3)


def tail_volumes(P, cg_x_mm=None) -> dict:
    wg, tg = wing_geom(P), tail_geom(P)
    x_ref = wg["x_ac_mac"] if cg_x_mm is None else cg_x_mm / 1e3
    lh, lv = tg["x_ac_h"] - x_ref, tg["x_ac_v"] - x_ref
    return dict(Vh=tg["Sh"] * lh / (wg["S"] * wg["mac"]), Vv=tg["Sv"] * lv / (wg["S"] * wg["b"]),
                lh_m=lh, lv_m=lv, Sh_m2=tg["Sh"], Sv_m2=tg["Sv"], Sh_over_S=tg["Sh"] / wg["S"],
                Sv_over_S=tg["Sv"] / wg["S"])


# --------------------------------------------------------------------------------------
def build_airplane(P: dict, de: float = 0.0, da: float = 0.0, dr: float = 0.0,
                   htail_extra_twist_deg: float = 0.0, cg_x_mm: float | None = None,
                   include_bodies: bool = True, include_tails: bool = True) -> asb.Airplane:
    """Build the asb.Airplane from params.json (mm) -> SI.

    de/da/dr: elevator, aileron, rudder deflection [deg] (asb sign: +TE down / +TE to +Y for rudder).
    htail_extra_twist_deg: added to the H-tail incidence (used to inject wing downwash).
    """
    w = P["wing"]
    wg = wing_geom(P)
    b2 = wg["b"] / 2
    dih = np.radians(w["dihedral_deg"])
    i_r, wash = w["incidence_root_deg"], w["washout_deg"]
    t_root, t_tip = 0.10, 0.0892
    ail = w["aileron"]
    ys = sorted({0.0, P["front_motors"]["y"] / 1e3, ail["y_start"] / 1e3, ail["y_end"] / 1e3, b2})

    xsecs = []
    for y in ys:
        eta = y / b2
        c = wg["chord"](y)
        cs = []
        if abs(y - ail["y_start"] / 1e3) < 1e-9:
            cs = [asb.ControlSurface(name="aileron", symmetric=False, deflection=da,
                                     hinge_point=1 - ail["chord_frac"])]
        xsecs.append(asb.WingXSec(
            xyz_le=[wg["x_le"](y), y, y * np.tan(dih)], chord=c,
            twist=i_r - wash * eta,
            airfoil=rg15_thickness(round(t_root + (t_tip - t_root) * eta, 4)),
            control_surfaces=cs))
    wing = asb.Wing(name="wing", symmetric=True, xsecs=xsecs)
    wings = [wing]

    if include_tails:
        h, v = P["htail"], P["vtail"]
        zb = A(P, "boom_z_mm") / 1e3
        zh = A(P, "htail_z_mm") / 1e3
        hh = 1 - h["elevator_chord_frac"]
        i_h = A(P, "htail_incidence_deg") + htail_extra_twist_deg
        hx = []
        for y, c in [(0.0, h["root_chord"]), (h["span"] / 2, h["tip_chord"])]:
            hx.append(asb.WingXSec(
                xyz_le=[(h["x_le"] + hh * (h["root_chord"] - c)) / 1e3, y / 1e3, zh], chord=c / 1e3,
                twist=i_h, airfoil=naca(h["airfoil"], A(P, "tail_trip_xtr")),
                control_surfaces=[asb.ControlSurface(name="elevator", symmetric=True, deflection=de,
                                                     hinge_point=hh)] if y == 0 else []))
        wings.append(asb.Wing(name="htail", symmetric=True, xsecs=hx))
        hv = 1 - v["rudder_chord_frac"]
        vx = []
        for z, c in [(0.0, v["root_chord"]), (v["height"], v["tip_chord"])]:
            vx.append(asb.WingXSec(
                xyz_le=[(v["x_le"] + hv * (v["root_chord"] - c)) / 1e3, 0.0, A(P, "fin_root_z_mm") / 1e3 + z / 1e3],
                chord=c / 1e3, twist=0, airfoil=naca(v["airfoil"], A(P, "tail_trip_xtr")),
                control_surfaces=[asb.ControlSurface(name="rudder", symmetric=True, deflection=dr,
                                                     hinge_point=hv)] if z == 0 else []))
        wings.append(asb.Wing(name="fin", symmetric=False, xsecs=vx))
        vf = A(P, "ventral_fin")
        if vf:
            ch = (vf["x1_mm"] - vf["x0_mm"]) / 1e3
            z0 = zb - P["tail_boom"]["od"] / 2e3
            wings.append(asb.Wing(name="ventral_fin", symmetric=False, xsecs=[
                asb.WingXSec(xyz_le=[vf["x0_mm"] / 1e3, 0, z0], chord=ch, airfoil=naca("naca0009", A(P, "tail_trip_xtr"))),
                asb.WingXSec(xyz_le=[vf["x0_mm"] / 1e3 + 0.3 * ch, 0, z0 - vf["height_mm"] / 1e3], chord=0.7 * ch,
                             airfoil=naca("naca0009", A(P, "tail_trip_xtr")))]))

    fuses = []
    if include_bodies:
        f = P["fuselage"]
        zc = A(P, "fuse_zc_mm") / 1e3
        W, H = f["max_width"] / 1e3, f["max_height"] / 1e3
        x0, x1 = f["nose_x"] / 1e3, f["pod_end_x"] / 1e3
        # profile: elliptic nose over 160 mm, constant to x=+0.20, then taper to 30 mm at x1
        prof = []
        for xn in np.linspace(0, 1, 9):
            xx = x0 + 0.16 * xn
            s = np.sqrt(max(1 - (1 - xn) ** 2, 0.0))
            prof.append((xx, max(s, 0.02)))
        prof += [(-0.05, 1.0), (0.20, 1.0)]
        zb = A(P, "boom_z_mm") / 1e3
        for xn in np.linspace(0, 1, 7)[1:]:
            xx = 0.20 + (x1 - 0.20) * xn
            s = 1 - (1 - 0.30 / 0.96) * (1 - np.cos(np.pi * xn)) / 2  # cosine taper to ~30 mm
            prof.append((xx, s))
        pod_x = []
        for xx, s in prof:
            # tail cone centreline blends up towards boom height
            frac = max(0.0, (xx - 0.20) / (x1 - 0.20))
            z = zc + (zb - zc) * frac
            pod_x.append(asb.FuselageXSec(xyz_c=[xx, 0, z], width=W * s, height=H * s, shape=2.5))
        fuses.append(asb.Fuselage(name="pod", xsecs=pod_x))
        tb = P["tail_boom"]
        r = tb["od"] / 2e3
        boom_x = [asb.FuselageXSec(xyz_c=[x1, 0, zb], radius=r),
                  asb.FuselageXSec(xyz_c=[tb["x1"] / 1e3, 0, zb], radius=r)]
        fuses.append(asb.Fuselage(name="boom", xsecs=boom_x))
        n0, n1, nd = A(P, "nacelle_x0_mm") / 1e3, A(P, "nacelle_x1_mm") / 1e3, A(P, "nacelle_dia_mm") / 1e3
        for sgn in (+1, -1):
            yy = sgn * P["front_motors"]["y"] / 1e3
            zz = abs(yy) * np.tan(dih)
            nx = []
            for xn, s in [(0, 0.55), (0.06, 0.85), (0.15, 1.0), (0.75, 1.0), (0.9, 0.8), (1.0, 0.45)]:
                nx.append(asb.FuselageXSec(xyz_c=[n0 + (n1 - n0) * xn, yy, zz], radius=nd / 2 * s))
            fuses.append(asb.Fuselage(name=f"nacelle_{'R' if sgn > 0 else 'L'}", xsecs=nx))

    x_cg = (P["cg_target_x"] if cg_x_mm is None else cg_x_mm) / 1e3
    return asb.Airplane(name="VTOL tricopter", xyz_ref=[x_cg, 0, 0], wings=wings, fuselages=fuses,
                        s_ref=wg["S"], c_ref=wg["mac"], b_ref=wg["b"])


# --------------------------------------------------------------------------------------
# Downwash at the H-tail from a wing-only VLM (camber + twist included, wake aligned with wind)
@functools.lru_cache(maxsize=8)
def _downwash_cached(key: str):
    P = json.loads(key)
    ap = build_airplane(P, include_bodies=False, include_tails=False)
    h = P["htail"]
    zb = A(P, "htail_z_mm") / 1e3
    ys = np.linspace(-h["span"] / 2e3 * 0.95, h["span"] / 2e3 * 0.95, 15)
    xs = (h["x_le"] + 0.25 * (h["root_chord"] + h["tip_chord"]) / 2) / 1e3
    # sample +-40 mm above/below the tail plane (avoids the singular discrete wake sheet; matches
    # DATCOM deps/dalpha ~0.32 for this AR/taper/tail position)
    pts = np.concatenate([np.stack([np.full_like(ys, xs), ys, np.full_like(ys, zb + dz)], 1) for dz in (-0.04, 0.04)])
    alphas = np.array([-4.0, 0.0, 4.0, 8.0, 12.0])
    eps = []
    for a in alphas:
        op = asb.OperatingPoint(velocity=25, alpha=a)
        vlm = asb.VortexLatticeMethod(ap, op, spanwise_resolution=12, chordwise_resolution=8,
                                      align_trailing_vortices_with_wind=True)
        vlm.run()
        Vg = vlm.get_velocity_at_points(pts)            # geometry axes (x aft)
        Vf = vlm.get_velocity_at_points(pts) - vlm.get_induced_velocity_at_points(pts)
        a_free = np.degrees(np.arctan2(Vf[:, 2], Vf[:, 0]))
        a_loc = np.degrees(np.arctan2(Vg[:, 2], Vg[:, 0]))
        eps.append(float(np.mean(a_free - a_loc)))
    eps = np.array(eps)
    c2, slope, eps0 = np.polyfit(alphas, eps, 2)
    return float(eps0), float(slope), float(c2), alphas.tolist(), eps.tolist()


def downwash(P) -> dict:
    eps0, de_da, c2, a, e = _downwash_cached(json.dumps(_geom_key(P), sort_keys=True))
    return dict(eps0_deg=eps0, deps_dalpha=de_da, c2=c2, alphas=a, eps=e,
                f=lambda al: eps0 + de_da * al + c2 * al ** 2)


def _geom_key(P):
    return {k: P[k] for k in ("wing", "htail", "vtail", "fuselage", "tail_boom", "front_motors", "cg_target_x",
                              "aero_assumptions") if k in P}


# --------------------------------------------------------------------------------------
# Extra drag items
def estimate_rear_prop_cda(P, mode: str | None = None) -> dict:
    """Stopped 2-blade rear prop (disc horizontal, flow edgewise) + exposed motor + mount, CdA [m^2].

    Prop: 10" 2-blade, blade planform ~ 2 x (0.112 m x 0.017 m mean chord) = 3.8e-3 m^2.
    When a blade lies across the flow, its sections see the flow at ~(blade pitch) 12-25 deg,
    LE-first on one blade and TE-first on the other: mean section Cd ~ 0.25 on planform area.
    Normal-velocity component ~ V sin(psi) -> drag ~ sin^2(psi): random stop -> x0.5.
    Aligned with the flow: blades end-on, ~1e-4 m^2 (hub + blade thickness).
    Motor (~35 mm dia bell, ~25 mm exposed): short cylinder crossflow Cd ~0.65.
    Mount / pylon on the pod top including interference: ~1.5e-4.
    """
    mode = mode or A(P, "rear_prop_stop")
    d_in = P["rear_motor"].get("prop_in", 10)
    R = d_in * 0.0254 / 2
    blade_area = 2 * (R - 0.015) * 0.017 * (d_in / 10)
    cd_blade = 0.25
    f = {"aligned": 0.0, "random": 0.5, "worst": 1.0}[mode]
    prop = blade_area * cd_blade * f + 1.0e-4
    motor = 0.035 * 0.025 * 0.65
    mount = 1.5e-4
    return dict(mode=mode, prop=prop, motor=motor, mount=mount, total=prop + motor + mount,
                blade_area=blade_area)


# --------------------------------------------------------------------------------------
def aero(P: dict, V: float, alpha: float, beta: float = 0.0, p: float = 0.0, q: float = 0.0, r: float = 0.0,
         de: float = 0.0, da: float = 0.0, dr: float = 0.0, cg_x_mm: float | None = None,
         stability: bool = False, with_downwash: bool = True, model_size: str | None = None) -> dict:
    """Full-aircraft aero at one operating point: AeroBuildup (+ VLM downwash on H-tail) + drag extras.

    Returns AeroBuildup dict plus:
      CD_ab  (AeroBuildup), CD_extra (rear prop/motor/misc), CD_allow (allowance),
      CD (total, replaces AB CD), CD_parasite, CD_induced, D, L, L_over_D, eps_deg.
    Moments about (cg_x_mm, 0, 0).
    """
    eps = 0.0
    if with_downwash:
        dw = downwash(P)
        eps = dw["f"](float(np.clip(alpha, -6, 14)))
    ap = build_airplane(P, de=de, da=da, dr=dr, htail_extra_twist_deg=-eps, cg_x_mm=cg_x_mm)
    op = asb.OperatingPoint(velocity=V, alpha=alpha, beta=beta, p=p, q=q, r=r)
    ab = asb.AeroBuildup(ap, op, model_size=model_size or A(P, "model_size"))
    out = ab.run_with_stability_derivatives() if stability else ab.run()
    out = dict(out)
    for k, v in list(out.items()):
        if isinstance(v, np.ndarray) and v.size == 1:
            out[k] = float(v.reshape(-1)[0])
        elif isinstance(v, (list, tuple)) and k in ("F_g", "F_b", "F_w", "M_g", "M_b", "M_w"):
            out[k] = [_f(x) for x in v]
    qd = op.dynamic_pressure()
    S = ap.s_ref
    # parasite (all component drag, incl. lift-dependent profile) vs induced
    D_comp = [-float(np.asarray(c.F_w[0]).reshape(-1)[0]) for c in out["wing_aero_components"] + out["fuselage_aero_components"]]
    names = [w.name for w in ap.wings] + [f.name for f in ap.fuselages]
    CD_ab = _f(out["CD"])
    CD_par_ab = sum(D_comp) / (qd * S)
    CD_ind = CD_ab - CD_par_ab
    rp = estimate_rear_prop_cda(P)
    CD_extra = (rp["total"] + A(P, "misc_cda_m2")) / S
    CD_allow = A(P, "allowance_frac") * (CD_par_ab + CD_extra)
    CD = CD_ab + CD_extra + CD_allow
    out = dict(out)
    # stopped rear prop drag acts high above the CG -> nose-up moment (AeroBuildup does not see it)
    out["Cm"] = out["Cm"] + rp["total"] * (A(P, "rear_prop_z_mm") - A(P, "cg_z_mm")) / 1e3 / (S * ap.c_ref)
    # wing-fuselage vertical-position dihedral effect (AeroBuildup has no wing-body interference)
    clb_wb = wing_body_Clb(P)
    out["Cl"] = out["Cl"] + clb_wb * np.radians(beta)
    if "Clb" in out:
        out["Clb"] = out["Clb"] + clb_wb
    out.update(dict(
        V=V, Clb_wing_body=clb_wb, alpha=alpha, q_dyn=float(qd), eps_deg=float(eps),
        CD_ab=CD_ab, CD_parasite=CD_par_ab + CD_extra + CD_allow, CD_induced=float(CD_ind),
        CD_extra=float(CD_extra), CD_allow=float(CD_allow), CD=float(CD),
        D=float(CD * qd * S), L=float(out["CL"] * qd * S), L_over_D=float(out["CL"] / CD),
        drag_breakdown_N={n: d for n, d in zip(names, D_comp)} | {
            "induced": float(CD_ind * qd * S), "rear_prop_motor": float(rp["total"] * qd),
            "misc": float(A(P, "misc_cda_m2") * qd), "allowance": float(CD_allow * qd * S)},
    ))
    out.pop("wing_aero_components", None)
    out.pop("fuselage_aero_components", None)
    return out


def wing_body_Clb(P) -> float:
    """DATCOM/Roskam wing-vertical-position increment to Cl_beta [1/rad]:
    dClb = 1.2 sqrt(AR) * (z_w/b) * (2 D/b) per deg, z_w = wing-root height below fuselage centreline."""
    wg = wing_geom(P)
    f = P["fuselage"]
    D = np.sqrt(f["max_width"] * f["max_height"]) / 1e3
    z_w = (A(P, "fuse_zc_mm") - 0.0) / 1e3      # wing chord plane z=0; positive = wing below centreline
    return float(1.2 * np.sqrt(wg["AR"]) * (z_w / wg["b"]) * (2 * D / wg["b"]))


def _f(x):
    return float(np.asarray(x).reshape(-1)[0])


def trim(P, V: float, mass_kg: float, cg_x_mm: float | None = None, n_load: float = 1.0,
         alpha0: float = 2.0, de0: float = 0.0, stability: bool = False, tol: float = 1e-4) -> dict:
    """Solve CL = n W/(qS), Cm = 0 for (alpha, de) with Newton + finite differences."""
    wg = wing_geom(P)
    CLreq = n_load * mass_kg * G / (0.5 * RHO * V ** 2 * wg["S"])
    a, d = alpha0, de0
    for it in range(25):
        r0 = aero(P, V, a, de=d, cg_x_mm=cg_x_mm)
        f = np.array([r0["CL"] - CLreq, r0["Cm"]])
        if abs(f[0]) < tol and abs(f[1]) < tol:
            break
        ra = aero(P, V, a + 0.1, de=d, cg_x_mm=cg_x_mm)
        rd = aero(P, V, a, de=d + 0.5, cg_x_mm=cg_x_mm)
        J = np.array([[(ra["CL"] - r0["CL"]) / 0.1, (rd["CL"] - r0["CL"]) / 0.5],
                      [(ra["Cm"] - r0["Cm"]) / 0.1, (rd["Cm"] - r0["Cm"]) / 0.5]])
        step = np.linalg.solve(J, -f)
        step = np.clip(step, -4, 4)
        a, d = a + step[0], d + step[1]
    res = aero(P, V, a, de=d, cg_x_mm=cg_x_mm, stability=stability)
    res.update(dict(alpha_trim=float(a), de_trim=float(d), CL_req=float(CLreq), mass_kg=mass_kg,
                    converged=bool(abs(res["CL"] - CLreq) < 1e-3 and abs(res["Cm"]) < 1e-3),
                    P_aero_W=float(res["D"] * V)))
    return res


# --------------------------------------------------------------------------------------
# Mass properties (point-mass model from params.json mass budget)
def mass_properties(P, total_mass_kg: float = None, battery: str = "battery_liion_6s2p_21700",
                    cg_x_mm: float | None = None) -> dict:
    """Point-mass inertia estimate. Battery x is solved so the CG lands on cg_x_mm; any mass
    beyond empty+battery up to total_mass_kg is a 'margin' placed at the CG."""
    mb = P["mass_budget_g"]
    wg = wing_geom(P)
    cgx = (P["cg_target_x"] if cg_x_mm is None else cg_x_mm) / 1e3
    zc = A(P, "fuse_zc_mm") / 1e3
    ym = P["front_motors"]["y"] / 1e3
    pts = []  # (mass kg, x, y, z)
    # wing structure: distribute per area over 20 strips each side
    wmass = (mb["wing_cores_xps"] + mb["wing_glass_epoxy"]) / 1e3
    ys = np.linspace(0, wg["b"] / 2, 21)
    yc = (ys[1:] + ys[:-1]) / 2
    ch = np.array([wg["chord"](y) for y in yc])
    for y, c in zip(yc, ch):
        m = wmass * c / ch.sum() / 2
        for s in (1, -1):
            pts.append((m, wg["x_le"](y) + 0.42 * c, s * y, 0.0))
            pts.append((mb["wing_spar_tubes"] / 1e3 / 40, wg["x_le"](y) + 0.28 * c, s * y, 0.0))
    for s in (1, -1):
        pts.append((mb["aileron_servos"] / 2e3, 0.10, s * 0.45, 0.015))
        pts.append((mb["nacelles_and_tilt_mechanisms"] / 2e3, -0.08, s * ym, 0.0))
        pts.append((mb["tilt_servos"] / 2e3, -0.06, s * ym, 0.0))
        pts.append((mb["motors"] / 3e3, -0.13, s * ym, 0.0))
        pts.append((mb["props"] / 3e3, -0.16, s * ym, 0.0))
        pts.append((mb["escs"] / 3e3, -0.05, s * ym, 0.0))
    pts += [
        (mb["motors"] / 3e3, P["rear_motor"]["x"] / 1e3, 0, A(P, "rear_prop_z_mm") / 1e3 - 0.03),
        (mb["props"] / 3e3, P["rear_motor"]["x"] / 1e3, 0, A(P, "rear_prop_z_mm") / 1e3),
        (mb["escs"] / 3e3, 0.38, 0, zc),
        (mb["fuselage_shell"] / 1e3, -0.02, 0, zc),
        (mb["tail_boom"] / 1e3, 0.62, 0, 0.0),
        (mb["tail_surfaces"] * 0.55 / 1e3, 0.81, 0, 0.0),
        (mb["tail_surfaces"] * 0.45 / 1e3, 0.80, 0, 0.08),
        (mb["tail_servos"] / 1e3, 0.30, 0, zc),
        (mb["flight_controller"] / 1e3, 0.05, 0, zc),
        (mb["gps"] / 1e3, 0.15, 0, zc + 0.05),
        (mb["receiver"] / 1e3, 0.10, 0, zc),
        (mb["vtx"] / 1e3, -0.05, 0, zc),
        (mb["camera"] / 1e3, -0.345, 0, zc + 0.01),
        (mb["airspeed"] / 1e3, -0.30, 0, zc),
        (mb["wiring_connectors"] / 1e3, -0.05, 0, zc),
    ]
    m_empty = sum(p[0] for p in pts)
    m_bat = mb[battery] / 1e3
    mx = sum(p[0] * p[1] for p in pts)
    m_tot = total_mass_kg if total_mass_kg is not None else m_empty + m_bat
    m_margin = max(0.0, m_tot - m_empty - m_bat)
    # battery x so that CG = cgx (margin mass sits at the CG)
    x_bat = (cgx * (m_empty + m_bat) - mx) / m_bat
    pts.append((m_bat, x_bat, 0, zc - 0.005))
    pts.append((m_margin, cgx, 0, zc))
    m = sum(p[0] for p in pts)
    cg = np.array([sum(p[0] * p[i] for p in pts) / m for i in (1, 2, 3)])
    Ixx = sum(p[0] * ((p[2] - cg[1]) ** 2 + (p[3] - cg[2]) ** 2) for p in pts)
    Iyy = sum(p[0] * ((p[1] - cg[0]) ** 2 + (p[3] - cg[2]) ** 2) for p in pts)
    Izz = sum(p[0] * ((p[1] - cg[0]) ** 2 + (p[2] - cg[1]) ** 2) for p in pts)
    Ixz = sum(p[0] * (p[1] - cg[0]) * (p[3] - cg[2]) for p in pts)
    # add distributed-body self inertia (wing chord, pod, boom) ~ +10 %
    return dict(mass=m, m_empty=m_empty, m_battery=m_bat, m_margin=m_margin, x_battery_mm=x_bat * 1e3,
                cg_mm=(cg * 1e3).tolist(), Ixx=Ixx * 1.1, Iyy=Iyy * 1.1, Izz=Izz * 1.1, Ixz=Ixz)


# --------------------------------------------------------------------------------------
def vlm_wing_strips(vlm, alpha_deg: float, x_max: float = 0.5, spar_frac: float = 0.28, P=None):
    """Group VLM panels of the main wing (panel centres x < x_max, y >= 0) into spanwise strips.

    Returns dict of arrays sorted by y: y, width, lift_per_span [N/m] (wind-axis lift),
    torsion_per_span [Nm/m] about x_spar(y) (+ nose-up), chord.
    """
    vc = onp_asarray(vlm.vortex_centers); F = onp_asarray(vlm.forces_geometry)
    yl = onp_asarray(vlm.left_vortex_vertices)[:, 1]; yr = onp_asarray(vlm.right_vortex_vertices)[:, 1]
    m = (vc[:, 0] < x_max) & (vc[:, 1] > 0)
    vc, F, yl, yr = vc[m], F[m], yl[m], yr[m]
    keys = onp_round(vc[:, 1], 6)
    wg = wing_geom(P) if P is not None else None
    ca, sa = np.cos(np.radians(alpha_deg)), np.sin(np.radians(alpha_deg))
    out = []
    for k in sorted(set(keys.tolist())):
        s = keys == k
        width = float(abs(yr[s] - yl[s]).mean())
        L = float(F[s, 2].sum() * ca - F[s, 0].sum() * sa)
        xs = wg["x_le"](k) + spar_frac * wg["chord"](k)
        T = float((-(vc[s, 0] - xs) * F[s, 2]).sum())
        out.append((k, width, L / width, T / width, wg["chord"](k)))
    a = onp_asarray(out)
    return dict(y=a[:, 0], width=a[:, 1], lift_per_span=a[:, 2], torsion_per_span=a[:, 3], chord=a[:, 4])


def onp_asarray(x):
    import numpy
    return numpy.asarray(x, dtype=float)


def onp_round(x, n):
    import numpy
    return numpy.round(numpy.asarray(x, dtype=float), n)
