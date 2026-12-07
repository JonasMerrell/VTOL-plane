"""Wing loads for structures: spanwise lift, shear, bending, torsion.  Writes analysis/out_wing_loads.json
Method: VLM (wing + H-tail, camber/twist, pitch rate for pull-ups) trimmed to n*W and Cm=0 about the CG
(elevator modelled as an equivalent H-tail incidence, tau=0.69); torsion about the spar axis (28 % c) both
from VLM pressures and from strip theory with NeuralFoil viscous cm (recommended).  Inertia relief from the
params.json mass budget.  Right half-wing, y from centreline.
Run: python3 analysis/wing_loads.py
"""
import json, os
import numpy as onp
import aerosandbox as asb
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import aero_model as am

HERE = os.path.dirname(os.path.abspath(__file__))
PLOTS = os.path.join(HERE, "plots"); os.makedirs(PLOTS, exist_ok=True)
C = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#6250d6"]
plt.rcParams.update({"figure.facecolor": "#fcfcfb", "axes.facecolor": "#fcfcfb", "axes.grid": True, "grid.color": "#e4e3df",
                     "lines.linewidth": 2, "axes.spines.top": False, "axes.spines.right": False, "font.size": 9})
P = am.load_params()
wg = am.wing_geom(P); S, b, c = wg["S"], wg["b"], wg["mac"]
CG = P["cg_target_x"] / 1e3
SPAR = 0.28
TAU_E = 1 - 0.65 ** 2.751
NB = 40
ybins = onp.linspace(0, b / 2, NB + 1); yc = (ybins[1:] + ybins[:-1]) / 2; dy = ybins[1] - ybins[0]
chord = onp.array([wg["chord"](y) for y in yc]); xle = onp.array([wg["x_le"](y) for y in yc])
x_spar = xle + SPAR * chord


def vlm_run(V, alpha, it, qrate=0.0, da=0.0):
    ap = am.build_airplane(P, include_bodies=False, htail_extra_twist_deg=it, cg_x_mm=CG * 1e3)
    ap.wings = ap.wings[:2]  # wing + htail
    v = asb.VortexLatticeMethod(ap, asb.OperatingPoint(velocity=V, alpha=alpha, q=qrate), spanwise_resolution=14,
                                chordwise_resolution=8, align_trailing_vortices_with_wind=True)
    r = v.run()
    return v, r


def trim_vlm(V, n, mass):
    CLreq = n * mass * am.G / (0.5 * am.RHO * V ** 2 * S)
    qr = (n - 1) * am.G / V
    a, it = 3.0, 0.0
    for _ in range(12):
        v, r = vlm_run(V, a, it, qr); f0 = onp.array([float(r["CL"]) - CLreq, float(r["Cm"])])
        if onp.all(abs(f0) < 2e-4): break
        _, ra = vlm_run(V, a + 0.3, it, qr); _, ri = vlm_run(V, a, it + 0.5, qr)
        J = onp.array([[(ra["CL"] - r["CL"]) / 0.3, (ri["CL"] - r["CL"]) / 0.5], [(ra["Cm"] - r["Cm"]) / 0.3, (ri["Cm"] - r["Cm"]) / 0.5]], dtype=float)
        st = onp.linalg.solve(J, -f0); a += st[0]; it += st[1]
    v, r = vlm_run(V, a, it, qr)
    return v, r, a, it, qr


def strips(v, alpha):
    """VLM strip loads -> uniform grid yc (interpolated, rescaled to conserve total lift & torsion)."""
    st = am.vlm_wing_strips(v, alpha, P=P, spar_frac=SPAR)
    Lp = onp.interp(yc, st["y"], st["lift_per_span"]); Tp = onp.interp(yc, st["y"], st["torsion_per_span"])
    Lp *= (st["lift_per_span"] * st["width"]).sum() / (Lp.sum() * dy)
    Tp *= (st["torsion_per_span"] * st["width"]).sum() / (Tp.sum() * dy)
    return Lp, Tp


def mass_per_span():
    mb = P["mass_budget_g"]
    w = (mb["wing_cores_xps"] + mb["wing_glass_epoxy"]) / 1e3 / 2 * chord / chord.sum() / dy
    w += mb["wing_spar_tubes"] / 1e3 / b
    point = [(0.45, mb["aileron_servos"] / 2e3),
             (P["front_motors"]["y"] / 1e3, (mb["nacelles_and_tilt_mechanisms"] + mb["tilt_servos"] + mb["escs"] * 2 / 3) / 2e3
              + mb["motors"] / 3e3 + mb["props"] / 3e3)]
    return w, point


def shear_bending(load):  # load N/m on yc; returns shear, bending at bin edges incl. root
    Sh = onp.zeros(NB + 1); Mb = onp.zeros(NB + 1)
    for i in range(NB - 1, -1, -1):
        Sh[i] = Sh[i + 1] + load[i] * dy
        Mb[i] = Mb[i + 1] + Sh[i + 1] * dy + load[i] * dy * dy / 2
    return Sh, Mb


def add_point(Sh, Mb, pts, n):
    Sh, Mb = Sh.copy(), Mb.copy()
    for yp, m in pts:
        sel = ybins < yp
        Sh[sel] -= n * m * am.G; Mb[sel] -= n * m * am.G * (yp - ybins[sel])
    return Sh, Mb


def nf_cm_strip(V, Lp, extra_alpha=None):
    """viscous strip torsion: q c^2 cm_c/4(cl) + L' (x_spar - x_c/4)."""
    q = 0.5 * am.RHO * V ** 2
    out, cms = [], []
    for i, y in enumerate(yc):
        eta = y / (b / 2)
        af = am.rg15_thickness(round(0.10 + (0.0892 - 0.10) * eta, 4))
        aa = onp.linspace(-6, 10, 33)
        r = af.get_aero_from_neuralfoil(alpha=aa, Re=V * chord[i] / am.NU, model_size="large")
        cl_loc = Lp[i] / (q * chord[i])
        cm = float(onp.interp(cl_loc, r["CL"], r["CM"]))
        cms.append(cm)
        out.append(q * chord[i] ** 2 * cm + Lp[i] * (SPAR - 0.25) * chord[i])
    return onp.array(out), onp.array(cms)


def section_props():
    rows = []
    for eta in (0.0, 0.5, 1.0):
        af = am.rg15_thickness(round(0.10 + (0.0892 - 0.10) * eta, 4))
        ch = wg["chord"](eta * b / 2)
        aa = onp.linspace(-2, 4, 13)
        r = af.get_aero_from_neuralfoil(alpha=aa, Re=40 * ch / am.NU, model_size="large")
        cla = onp.polyfit(aa, r["CL"], 1)[0] * 180 / onp.pi
        dcm = onp.polyfit(r["CL"], r["CM"], 1)
        rows.append(dict(eta=eta, chord_m=ch, Re_40ms=40 * ch / am.NU, cl_alpha_per_rad=float(cla),
                         x_ac_over_c=float(0.25 - dcm[0]), cm0=float(dcm[1]),
                         alpha_L0_deg=float(-onp.polyfit(aa, r["CL"], 1)[1] / onp.polyfit(aa, r["CL"], 1)[0])))
    return rows


wper, wpts = mass_per_span()
OUT = {"method": __doc__, "spar_axis_frac_chord": SPAR, "y_strip_mm": (yc * 1e3).tolist(), "y_edges_mm": (ybins * 1e3).tolist(),
       "chord_mm": (chord * 1e3).tolist(), "wing_mass_per_span_kg_m": wper.tolist(),
       "point_masses_per_side": [dict(y_mm=y * 1e3, kg=m) for y, m in wpts],
       "sign": "lift +up; shear/bending at strip edges, positive = upward load outboard (bending: tip-up, upper skin compression); torsion + = nose-up (LE up) about spar axis",
       "section_aero_props": section_props(), "cases": {}}

cases = [("5g_36ms", 36, 5.0), ("3g_25ms", 25, 3.0), ("1g_40ms", 40, 1.0), ("1g_48ms_flutter_margin", 48, 1.0)]
fig, ax = plt.subplots(1, 3, figsize=(12, 3.5))
for mass in (3.0, 2.6):
    for name, V, n in cases:
        v, r, a, it, qr = trim_vlm(V, n, mass)
        Lp, Tp_vlm = strips(v, a)
        Tp_nf, cms = nf_cm_strip(V, Lp)
        Lw_total = 2 * Lp.sum() * dy
        Sh, Mb = shear_bending(Lp)
        Shn, Mbn = shear_bending(Lp - n * wper * am.G); Shn, Mbn = add_point(Shn, Mbn, wpts, n)
        Tq = onp.zeros(NB + 1); Tq2 = onp.zeros(NB + 1)
        for i in range(NB - 1, -1, -1):
            Tq[i] = Tq[i + 1] + Tp_nf[i] * dy; Tq2[i] = Tq2[i + 1] + Tp_vlm[i] * dy
        key = f"{name}_{mass}kg"
        case = dict(V=V, n=n, mass_kg=mass, alpha_deg=float(a), htail_equiv_incidence_deg=float(it),
                    elevator_equiv_deg=float(it / TAU_E), pitch_rate_rad_s=qr,
                    total_lift_N=n * mass * am.G, wing_lift_both_halves_N=float(Lw_total),
                    tail_lift_N=float(n * mass * am.G - Lw_total),
                    lift_per_span_N_m=Lp.tolist(), cl_local=(Lp / (0.5 * am.RHO * V ** 2 * chord)).tolist(),
                    shear_aero_N=Sh.tolist(), bending_aero_Nm=Mb.tolist(),
                    shear_net_N=Shn.tolist(), bending_net_Nm=Mbn.tolist(),
                    torsion_per_span_Nm_m=Tp_nf.tolist(), torsion_Nm=Tq.tolist(),
                    torsion_per_span_vlm_Nm_m=Tp_vlm.tolist(), torsion_vlm_Nm=Tq2.tolist(), cm_c4_local=cms.tolist(),
                    root=dict(shear_aero_N=float(Sh[0]), bending_aero_Nm=float(Mb[0]), shear_net_N=float(Shn[0]),
                              bending_net_Nm=float(Mbn[0]), torsion_Nm=float(Tq[0]), torsion_vlm_Nm=float(Tq2[0]),
                              at_fuselage_side_y46=dict(bending_net_Nm=float(onp.interp(0.046, ybins, Mbn)),
                                                        shear_net_N=float(onp.interp(0.046, ybins, Shn))),
                              at_spar_step_y600=dict(bending_net_Nm=float(onp.interp(0.6, ybins, Mbn)),
                                                     shear_net_N=float(onp.interp(0.6, ybins, Shn)),
                                                     torsion_Nm=float(onp.interp(0.6, ybins, Tq))),
                              cp_y_mm=float((Lp * yc).sum() / Lp.sum() * 1e3)))
        OUT["cases"][key] = case
        print(key, {k: (round(v_, 2) if isinstance(v_, float) else v_) for k, v_ in case["root"].items()},
              "alpha", round(a, 2), "tail N", round(case["tail_lift_N"], 2), flush=True)
        if mass == 3.0 and n > 1:
            i = 0 if n == 5 else 1
            ax[0].plot(yc * 1e3, Lp, color=C[i], label=f"{name} {mass} kg")
            ax[1].plot(ybins * 1e3, Mb, color=C[i], ls="--", label=f"{name} aero only")
            ax[1].plot(ybins * 1e3, Mbn, color=C[i], label=f"{name} net (inertia relief)")
        if mass == 3.0 and V >= 40:
            ax[2].plot(ybins * 1e3, Tq, color=C[2 if V == 40 else 3], label=f"{name} (NeuralFoil cm)")
            ax[2].plot(ybins * 1e3, Tq2, color=C[2 if V == 40 else 3], ls="--", label=f"{name} (VLM)")

# aileron full deflection at 40 m/s: thin-airfoil flap theory x0.75 viscous knockdown (cf/c=0.25)
th = onp.arccos(1 - 2 * 0.75)
dcm_per_rad = -0.5 * onp.sin(th) * (1 - onp.cos(th)) * 0.75
dcl_per_rad = 2 * (onp.pi - th + onp.sin(th)) * 0.75
q40 = 0.5 * am.RHO * 40 ** 2
ail = P["wing"]["aileron"]; m = (yc >= ail["y_start"] / 1e3) & (yc <= ail["y_end"] / 1e3)
dT = onp.zeros(NB)
dT[m] = q40 * chord[m] ** 2 * dcm_per_rad * onp.radians(20) + q40 * chord[m] * dcl_per_rad * onp.radians(20) * (SPAR - 0.25) * chord[m]
OUT["aileron_20deg_TE_down_40ms"] = dict(dcm_c4=float(dcm_per_rad * onp.radians(20)), dcl=float(dcl_per_rad * onp.radians(20)),
                                          delta_torsion_per_span_Nm_m=dT.tolist(),
                                          delta_torsion_at_root_Nm=float(dT.sum() * dy),
                                          delta_lift_N=float((q40 * chord * dcl_per_rad * onp.radians(20))[m].sum() * dy),
                                          note="add to the 1g_40ms case; TE-down aileron twists that wing nose-down")
ax[0].set_xlabel("y [mm]"); ax[0].set_ylabel("lift per span [N/m]"); ax[0].legend(frameon=False, fontsize=7)
ax[1].set_xlabel("y [mm]"); ax[1].set_ylabel("bending moment [N m]"); ax[1].legend(frameon=False, fontsize=7)
ax[2].set_xlabel("y [mm]"); ax[2].set_ylabel("torsion about 28% c [N m] (+nose-up)"); ax[2].legend(frameon=False, fontsize=7)
fig.suptitle("Wing loads, 3.0 kg, CG x=63 mm"); fig.tight_layout(); fig.savefig(f"{PLOTS}/wing_loads.png", dpi=130); plt.close(fig)
with open(os.path.join(HERE, "out_wing_loads.json"), "w") as fh:
    json.dump(OUT, fh, indent=1, default=float)
print("aileron", {k: v for k, v in OUT["aileron_20deg_TE_down_40ms"].items() if "per_span" not in k})
print(OUT["section_aero_props"])
