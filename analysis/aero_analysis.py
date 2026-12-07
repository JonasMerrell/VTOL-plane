"""Full-aircraft aero / stability / performance study.  Writes analysis/out_aero.json + analysis/plots/*.png
Run:  python3 analysis/aero_analysis.py        (~10 min)
"""
import json, os, time
import numpy as onp
import aerosandbox as asb
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import aero_model as am

HERE = os.path.dirname(os.path.abspath(__file__))
PLOTS = os.path.join(HERE, "plots"); os.makedirs(PLOTS, exist_ok=True)
C = ["#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4", "#6250d6"]
plt.rcParams.update({"figure.facecolor": "#fcfcfb", "axes.facecolor": "#fcfcfb", "axes.edgecolor": "#8a8984",
                     "axes.grid": True, "grid.color": "#e4e3df", "grid.linewidth": 0.6, "lines.linewidth": 2,
                     "axes.spines.top": False, "axes.spines.right": False, "font.size": 9,
                     "text.color": "#0b0b0b", "axes.labelcolor": "#52514e"})

P = am.load_params()
wg, tg = am.wing_geom(P), am.tail_geom(P)
S, c, b = wg["S"], wg["mac"], wg["b"]
CG = P["cg_target_x"]
R = {"assumptions": P["aero_assumptions"], "conventions": {
    "axes": "geometry: +X aft from wing-root LE, +Y right, +Z up; coefficients in asb body axes (x fwd, z down)",
    "elevator": "+ = TE down (nose-down)", "aileron": "+ = right aileron TE down (roll left)",
    "rudder": "+dr gives +Cn (nose right) and -CY", "static_margin": "(x_np - x_cg)/MAC"}}
t0 = time.time()
log = lambda *a: print(f"[{time.time()-t0:6.0f}s]", *a, flush=True)
f = lambda x: float(onp.asarray(x).reshape(-1)[0])

# ---------------------------------------------------------------- geometry
R["geometry"] = dict(S_m2=S, b_m=b, AR=wg["AR"], MAC_m=c, taper=wg["lam"], x_le_mac_mm=wg["x_le_mac"] * 1e3,
                     x_ac_mac_mm=wg["x_ac_mac"] * 1e3, y_mac_mm=wg["y_mac"] * 1e3,
                     Sh_m2=tg["Sh"], Sv_m2=tg["Sv"], x_ac_htail_mm=tg["x_ac_h"] * 1e3, x_ac_fin_mm=tg["x_ac_v"] * 1e3,
                     tail_volumes_about_wing_ac=am.tail_volumes(P), tail_volumes_about_cg63=am.tail_volumes(P, CG))
dw = am.downwash(P); R["downwash"] = {k: v for k, v in dw.items() if k != "f"}
log("geometry", R["geometry"])
log("downwash", R["downwash"])
mp26 = am.mass_properties(P, 2.6); mp30 = am.mass_properties(P, 3.0, battery="battery_liion_6s3p_21700")
R["mass_properties"] = {"2.6kg_6s2p": mp26, "3.0kg_6s3p": mp30}
# CG if battery sits in the middle of the bay
bay = P["fuselage"]["battery_bay"]; xb = (bay["x0"] + bay["x1"]) / 2
for k, mpx in R["mass_properties"].items():
    mpx["cg_x_mm_if_battery_at_bay_centre"] = CG + mpx["m_battery"] * (xb - mpx["x_battery_mm"]) / mpx["mass"]
    mpx["cg_x_mm_if_battery_at_bay_aft_end"] = CG + mpx["m_battery"] * (bay["x1"] - 65 - mpx["x_battery_mm"]) / mpx["mass"]
log("mass", R["mass_properties"])

# ---------------------------------------------------------------- alpha sweeps: AB full / AB no bodies / VLM
alphas = onp.arange(-6, 18.1, 1.0)
sw = {"AB_full": [], "AB_wing_tails": [], "VLM_wing_tails": []}
P_nb = json.loads(json.dumps(P))
for a in alphas:
    r = am.aero(P, 22, a); sw["AB_full"].append((r["CL"], r["Cm"], r["CD"]))
    ap = am.build_airplane(P, include_bodies=False, htail_extra_twist_deg=-dw["f"](min(a, 14)))
    rr = asb.AeroBuildup(ap, asb.OperatingPoint(velocity=22, alpha=a), model_size="large").run()
    sw["AB_wing_tails"].append((f(rr["CL"]), f(rr["Cm"]), f(rr["CD"])))
    if a <= 12:
        ap0 = am.build_airplane(P, include_bodies=False)
        v = asb.VortexLatticeMethod(ap0, asb.OperatingPoint(velocity=22, alpha=a), spanwise_resolution=10,
                                    chordwise_resolution=8, align_trailing_vortices_with_wind=True).run()
        sw["VLM_wing_tails"].append((f(v["CL"]), f(v["Cm"]), f(v["CD"])))
log("alpha sweeps done")
sw = {k: onp.array(v) for k, v in sw.items()}
def slope(arr, al, lo=-2, hi=6):
    m = (al >= lo) & (al <= hi)
    return onp.polyfit(al[m], arr[m, 0], 1)[0], onp.polyfit(al[m], arr[m, 1], 1)[0], onp.polyfit(al[m], arr[m, 1], 1)[1], onp.polyfit(al[m], arr[m, 0], 1)[1]
cmp = {}
for k, arr in sw.items():
    al = alphas[:len(arr)]
    CLa, Cma, Cm0, CL0 = slope(arr, al)
    cmp[k] = dict(CLa_per_deg=CLa, Cma_per_deg=Cma, CL_at_0=CL0, Cm_at_0=Cm0,
                  x_np_mm=CG - Cma / CLa * c * 1e3, SM_at_cg63=-Cma / CLa)
cmp["body_increment_dx_np_mm"] = cmp["AB_full"]["x_np_mm"] - cmp["AB_wing_tails"]["x_np_mm"]
cmp["VLM_plus_body_increment_x_np_mm"] = cmp["VLM_wing_tails"]["x_np_mm"] + cmp["body_increment_dx_np_mm"]
R["lift_moment_crosscheck_22ms"] = cmp
R["alpha_sweep_22ms"] = {"alpha": alphas.tolist(), **{k: v.tolist() for k, v in sw.items()}}
log("crosscheck", cmp)

fig, ax = plt.subplots(1, 2, figsize=(9, 3.6))
for i, (k, lab) in enumerate([("AB_full", "AeroBuildup, full a/c"), ("AB_wing_tails", "AeroBuildup, wing+tails"),
                               ("VLM_wing_tails", "VLM, wing+tails")]):
    al = alphas[:len(sw[k])]
    ax[0].plot(al, sw[k][:, 0], color=C[i], label=lab); ax[1].plot(al, sw[k][:, 1], color=C[i], label=lab)
ax[0].set_xlabel("alpha [deg]"); ax[0].set_ylabel("CL"); ax[1].set_xlabel("alpha [deg]"); ax[1].set_ylabel(f"Cm about x={CG} mm (de=0)")
ax[0].legend(frameon=False); fig.suptitle("Lift & pitching moment, 22 m/s"); fig.tight_layout()
fig.savefig(f"{PLOTS}/cl_cm_alpha.png", dpi=130); plt.close(fig)

# ---------------------------------------------------------------- neutral point from FD at trim (full model, downwash)
def np_at(V, mass, cg=CG):
    t = am.trim(P, V, mass, cg_x_mm=cg)
    a, d = t["alpha_trim"], t["de_trim"]
    rp, rm = am.aero(P, V, a + 0.5, de=d, cg_x_mm=cg), am.aero(P, V, a - 0.5, de=d, cg_x_mm=cg)
    CLa, Cma = (rp["CL"] - rm["CL"]) / 1.0, (rp["Cm"] - rm["Cm"]) / 1.0
    return t, CLa, Cma, cg - Cma / CLa * c * 1e3
NP = {}
for V in (15, 22, 36):
    t, CLa, Cma, xnp = np_at(V, 2.6)
    NP[f"{V}ms"] = dict(alpha=t["alpha_trim"], de=t["de_trim"], CL=t["CL"], CLa_per_deg=CLa, Cma_per_deg=Cma, x_np_mm=xnp,
                        SM_at_cg63_pctMAC=100 * (xnp - CG) / (c * 1e3))
x_np = NP["22ms"]["x_np_mm"]
R["neutral_point"] = NP
R["cg_range_mm"] = {"SM_15pct_fwd": x_np - 0.15 * c * 1e3, "SM_8pct_aft": x_np - 0.08 * c * 1e3,
                    "SM_10pct_recommended": x_np - 0.10 * c * 1e3, "SM_5pct_absolute_aft_limit": x_np - 0.05 * c * 1e3,
                    "pct_MAC": {"x_np": 100 * (x_np - wg["x_le_mac"] * 1e3) / (c * 1e3),
                                "cg63": 100 * (CG - wg["x_le_mac"] * 1e3) / (c * 1e3)}}
log("NP", NP, R["cg_range_mm"])

# ---------------------------------------------------------------- trimmed CLmax / stall
def trimmed_curve(mass, cg, V=12.0):
    out = []; d = 0.0
    for a in onp.arange(4, 20.1, 1.0):
        for _ in range(8):
            r0 = am.aero(P, V, a, de=d, cg_x_mm=cg); r1 = am.aero(P, V, a, de=d + 1, cg_x_mm=cg)
            dd = -r0["Cm"] / (r1["Cm"] - r0["Cm"]); d += onp.clip(dd, -8, 8)
            if abs(dd) < 0.02: break
        r0 = am.aero(P, V, a, de=d, cg_x_mm=cg)
        out.append((a, d, r0["CL"], r0["Cm"]))
    return onp.array(out)
stall = {}
for lab, cg in [("cg63", CG), ("fwd_SM15", R["cg_range_mm"]["SM_15pct_fwd"]), ("aft_SM8", R["cg_range_mm"]["SM_8pct_aft"])]:
    tc = trimmed_curve(2.6, cg)
    i = int(onp.argmax(tc[:, 2]))
    stall[lab] = dict(cg_mm=cg, CLmax_trim=tc[i, 2], alpha_stall=tc[i, 0], de_at_CLmax=tc[i, 1],
                      curve=tc.tolist())
for lab in stall:
    for m in (2.6, 3.0):
        stall[lab][f"Vs_{m}kg"] = float(onp.sqrt(2 * m * am.G / (am.RHO * S * stall[lab]["CLmax_trim"])))
R["stall"] = stall
log("stall", {k: {kk: vv for kk, vv in v.items() if kk != "curve"} for k, v in stall.items()})

# spanwise stall progression (VLM local cl vs NeuralFoil 2-D clmax at local Re) near CLmax, 12 m/s
ap0 = am.build_airplane(P, include_bodies=False, include_tails=False)
def span_cl(alpha, V=12.0):
    vlm = asb.VortexLatticeMethod(ap0, asb.OperatingPoint(velocity=V, alpha=alpha), spanwise_resolution=16,
                                  chordwise_resolution=6, align_trailing_vortices_with_wind=True)
    vlm.run()
    st = am.vlm_wing_strips(vlm, alpha, P=P)
    cl = st["lift_per_span"] / (0.5 * am.RHO * V ** 2 * st["chord"])
    return st["y"], onp.interp(ys30, st["y"], cl), None
yc = None
clmax2d = []
ys30 = onp.linspace(0, b / 2, 31); ys30 = (ys30[1:] + ys30[:-1]) / 2
for y in ys30:
    eta = y / (b / 2); ch = wg["chord"](y); tw = P["wing"]["incidence_root_deg"] - P["wing"]["washout_deg"] * eta
    afl = am.rg15_thickness(round(0.10 + (0.0892 - 0.10) * eta, 4))
    aa = onp.linspace(0, 18, 73)
    clmax2d.append(float(onp.max(afl.get_aero_from_neuralfoil(alpha=aa, Re=12 * ch / am.NU, model_size="large")["CL"])))
clmax2d = onp.array(clmax2d)
# find alpha where max(cl/clmax) hits 1
best = None
for a in onp.arange(6, 16.1, 0.5):
    yc, cl, _ = span_cl(a)
    ratio = cl / clmax2d
    if ratio.max() >= 1.0:
        best = (a, cl, ratio); break
    best = (a, cl, ratio)
a_s, cl_s, ratio = best
R["spanwise_stall_12ms"] = dict(alpha_first_section_stall=float(a_s), y_first_stall_mm=float(ys30[onp.argmax(ratio)] * 1e3),
                                eta_first_stall=float(ys30[onp.argmax(ratio)] / (b / 2)),
                                y_mm=(ys30 * 1e3).tolist(), cl=cl_s.tolist(), clmax_2d=clmax2d.tolist(), ratio=ratio.tolist())
log("spanwise stall", R["spanwise_stall_12ms"]["alpha_first_section_stall"], R["spanwise_stall_12ms"]["y_first_stall_mm"])
# same with 1 deg more washout (proposal check)
fig, ax = plt.subplots(figsize=(6, 3.4))
ax.plot(ys30 * 1e3, cl_s, color=C[0], label=f"VLM local cl, alpha={a_s:.1f} deg")
ax.plot(ys30 * 1e3, clmax2d, color=C[1], label="NeuralFoil 2-D clmax (Re at 12 m/s)")
ax.set_xlabel("y [mm]"); ax.set_ylabel("section cl"); ax.legend(frameon=False); ax.set_title("Spanwise stall onset")
fig.tight_layout(); fig.savefig(f"{PLOTS}/spanwise_stall.png", dpi=130); plt.close(fig)

# ---------------------------------------------------------------- trim + drag polar vs speed
speeds = onp.arange(11, 42.1, 1.0)
polar = {}
for m in (2.6, 3.0):
    rows = []; a0, d0 = 8.0, -3.0
    for V in speeds:
        CLreq = m * am.G / (0.5 * am.RHO * V ** 2 * S)
        if CLreq > stall["cg63"]["CLmax_trim"] * 0.98:
            rows.append(dict(V=float(V), CL_req=CLreq, feasible=False)); continue
        t = am.trim(P, V, m, alpha0=a0, de0=d0)
        a0, d0 = t["alpha_trim"], t["de_trim"]
        rows.append(dict(V=float(V), feasible=bool(t["converged"]), alpha=t["alpha_trim"], de=t["de_trim"], CL=t["CL"],
                         CD=t["CD"], CD_induced=t["CD_induced"], CD_parasite=t["CD_parasite"], L_over_D=t["L_over_D"],
                         D_N=t["D"], P_aero_W=t["P_aero_W"], breakdown_N=t["drag_breakdown_N"]))
        log(f"m={m} V={V:.0f} a={t['alpha_trim']:.2f} de={t['de_trim']:.2f} CL={t['CL']:.3f} CD={t['CD']:.4f} D={t['D']:.2f} P={t['P_aero_W']:.0f} conv={t['converged']}")
    polar[f"{m}kg"] = rows
R["polar_vs_speed"] = polar
summ = {}
for k, rows in polar.items():
    ok = [r for r in rows if r.get("feasible")]
    Vv = onp.array([r["V"] for r in ok]); LD = onp.array([r["L_over_D"] for r in ok]); Pw = onp.array([r["P_aero_W"] for r in ok])
    def vmin(y, V):  # parabolic refine
        i = int(onp.argmin(y)); i = min(max(i, 1), len(y) - 2); p = onp.polyfit(V[i-1:i+2], y[i-1:i+2], 2)
        return float(-p[1] / (2 * p[0])), float(onp.polyval(p, -p[1] / (2 * p[0])))
    V_ld, negLD = vmin(-LD, Vv); V_mp, Pmin = vmin(Pw, Vv)
    pts = {}
    for Vt in (22, 25, 30, 36, 40):
        r = [r for r in ok if r["V"] == Vt][0]
        pts[f"{Vt}ms"] = dict(alpha=r["alpha"], de=r["de"], CL=r["CL"], CD=r["CD"], L_over_D=r["L_over_D"],
                              thrust_N=r["D_N"], P_aero_W=r["P_aero_W"],
                              P_elec_est_W=r["P_aero_W"] / (0.72 * 0.85 * 0.97),
                              rear_prop_share_pct=100 * r["breakdown_N"]["rear_prop_motor"] / r["D_N"],
                              breakdown_N=r["breakdown_N"])
    summ[k] = dict(V_best_LD=V_ld, L_over_D_max=-negLD, V_min_power=V_mp, P_aero_min_W=Pmin, points=pts)
R["performance_summary"] = summ
log("perf", json.dumps({k: {kk: vv for kk, vv in v.items() if kk != "points"} for k, v in summ.items()}))

fig, ax = plt.subplots(1, 3, figsize=(12, 3.5))
for i, (k, rows) in enumerate(polar.items()):
    ok = [r for r in rows if r.get("feasible")]
    V = [r["V"] for r in ok]
    ax[0].plot(V, [r["D_N"] for r in ok], color=C[i], label=k)
    ax[1].plot(V, [r["P_aero_W"] for r in ok], color=C[i], label=k)
    ax[2].plot(V, [r["L_over_D"] for r in ok], color=C[i], label=k)
ax[0].set_ylabel("drag = thrust required [N]"); ax[1].set_ylabel("aero power D*V [W]"); ax[2].set_ylabel("L/D")
for a_ in ax: a_.set_xlabel("V [m/s]")
ax[0].legend(frameon=False); fig.suptitle(f"Trimmed level flight, CG x={CG} mm (incl. {int(100*am.A(P,'allowance_frac'))}% allowance + stopped rear prop)")
fig.tight_layout(); fig.savefig(f"{PLOTS}/performance_vs_speed.png", dpi=130); plt.close(fig)
fig, ax = plt.subplots(1, 2, figsize=(9, 3.5))
for i, (k, rows) in enumerate(polar.items()):
    ok = [r for r in rows if r.get("feasible")]
    ax[0].plot([r["CD"] for r in ok], [r["CL"] for r in ok], color=C[i], label=k)
    ax[1].plot([r["V"] for r in ok], [r["alpha"] for r in ok], color=C[i], label=f"alpha {k}")
    ax[1].plot([r["V"] for r in ok], [r["de"] for r in ok], color=C[i], ls="--", label=f"elevator {k}")
ax[0].set_xlabel("CD"); ax[0].set_ylabel("CL"); ax[0].set_title("Trimmed drag polar")
ax[1].set_xlabel("V [m/s]"); ax[1].set_ylabel("deg"); ax[1].set_title("Trim alpha / elevator (+TE down)")
ax[0].legend(frameon=False); ax[1].legend(frameon=False, fontsize=7); fig.tight_layout()
fig.savefig(f"{PLOTS}/trim_polar.png", dpi=130); plt.close(fig)
# drag breakdown at 25 and 36 m/s
fig, ax = plt.subplots(figsize=(7, 3.4))
pt = summ["2.6kg"]["points"]
keys = list(pt["25ms"]["breakdown_N"].keys())
xx = onp.arange(len(keys))
for i, Vk in enumerate(("25ms", "36ms")):
    ax.bar(xx + (i - 0.5) * 0.38, [pt[Vk]["breakdown_N"][k] for k in keys], 0.36, color=C[i], label=Vk)
ax.set_xticks(xx); ax.set_xticklabels(keys, rotation=30, ha="right"); ax.set_ylabel("N"); ax.legend(frameon=False)
ax.set_title("Drag breakdown, 2.6 kg"); fig.tight_layout(); fig.savefig(f"{PLOTS}/drag_breakdown.png", dpi=130); plt.close(fig)

# ---------------------------------------------------------------- stability derivatives + dynamic modes
dwdA = dw["deps_dalpha"]
def derivs(V, mass):
    t = am.trim(P, V, mass, stability=True)
    a, d = t["alpha_trim"], t["de_trim"]
    rp, rm = am.aero(P, V, a + 0.5, de=d), am.aero(P, V, a - 0.5, de=d)
    D = {k: t[k] for k in ["CYb", "Clb", "Cnb", "CYp", "Clp", "Cnp", "CYr", "Clr", "Cnr", "CLq", "Cmq", "CDb"] if k in t}
    D["CLa"] = (rp["CL"] - rm["CL"]) * 180 / onp.pi; D["Cma"] = (rp["Cm"] - rm["Cm"]) * 180 / onp.pi
    D["CDa"] = (rp["CD"] - rm["CD"]) * 180 / onp.pi
    # downwash-lag terms (per rad, nondim with c/2V)
    rt0 = am.aero(P, V, a, de=d); rt1 = am.aero(P, V, a, de=d + 1.0)
    # tail lift slope (aircraft-referenced) from elevator power isn't it; use H-tail CLa from tail geometry:
    ARh = tg["bh"] ** 2 / tg["Sh"]; a_t = 2 * onp.pi * ARh / (2 + onp.sqrt(4 + ARh ** 2)) * 0.9
    lt = tg["x_ac_h"] - CG / 1e3
    D["CLad"] = 2 * a_t * (tg["Sh"] / S) * (lt / c) * dwdA
    D["Cmad"] = -2 * a_t * (tg["Sh"] / S) * (lt / c) ** 2 * dwdA
    D["Cm_de_per_deg"] = rt1["Cm"] - rt0["Cm"]; D["CL_de_per_deg"] = rt1["CL"] - rt0["CL"]
    ra1, ra2 = am.aero(P, V, a, de=d, da=10), am.aero(P, V, a, de=d, da=-10)
    D["Cl_da_per_deg"] = (ra1["Cl"] - ra2["Cl"]) / 20; D["Cn_da_per_deg"] = (ra1["Cn"] - ra2["Cn"]) / 20
    rr1, rr2 = am.aero(P, V, a, de=d, dr=10), am.aero(P, V, a, de=d, dr=-10)
    D["Cn_dr_per_deg"] = (rr1["Cn"] - rr2["Cn"]) / 20; D["Cl_dr_per_deg"] = (rr1["Cl"] - rr2["Cl"]) / 20
    D["CY_dr_per_deg"] = (rr1["CY"] - rr2["CY"]) / 20
    return t, {k: float(v) for k, v in D.items()}

def modes(V, mass, mp, D, CL, CD):
    g = am.G; q = 0.5 * am.RHO * V ** 2; m = mass
    Iyy, Ixx, Izz, Ixz = mp["Iyy"], mp["Ixx"], mp["Izz"], mp["Ixz"]
    Xu = -2 * CD * q * S / (m * V); Xw = (CL - D["CDa"]) * q * S / (m * V)
    Zu = -2 * CL * q * S / (m * V); Zw = -(D["CLa"] + CD) * q * S / (m * V); Zq = -D["CLq"] * q * S * c / (2 * m * V)
    Mw = D["Cma"] * q * S * c / (Iyy * V); Mwd = D["Cmad"] * q * S * c ** 2 / (2 * Iyy * V ** 2)
    Mq = D["Cmq"] * q * S * c ** 2 / (2 * Iyy * V)
    Al = onp.array([[Xu, Xw, 0, -g], [Zu, Zw, V + Zq, 0], [Mwd * Zu, Mw + Mwd * Zw, Mq + Mwd * (V + Zq), 0], [0, 0, 1, 0]])
    Yv = D["CYb"] * q * S / (m * V); Yp = D["CYp"] * q * S * b / (2 * m * V); Yr = D["CYr"] * q * S * b / (2 * m * V)
    L = {k: D[f"Cl{k}"] * q * S * b * (1 / V if k == "b" else b / (2 * V)) / Ixx for k in "bpr"}
    N = {k: D[f"Cn{k}"] * q * S * b * (1 / V if k == "b" else b / (2 * V)) / Izz for k in "bpr"}
    den = 1 - Ixz ** 2 / (Ixx * Izz)
    Lp_ = {k: (L[k] + Ixz / Ixx * N[k]) / den for k in "bpr"}; Np_ = {k: (N[k] + Ixz / Izz * L[k]) / den for k in "bpr"}
    Alat = onp.array([[Yv, Yp, Yr - V, g], [Lp_["b"], Lp_["p"], Lp_["r"], 0], [Np_["b"], Np_["p"], Np_["r"], 0], [0, 1, 0, 0]])
    def describe(ev):
        out = []
        for e in ev:
            if abs(e.imag) > 1e-6:
                if e.imag < 0: continue
                wn = abs(e); z = -e.real / wn
                out.append(dict(type="osc", wn_rad_s=wn, f_Hz=e.imag / (2 * onp.pi), zeta=z, period_s=2 * onp.pi / e.imag,
                                t_half_s=onp.log(2) / -e.real if e.real < 0 else None, real=e.real, imag=e.imag))
            else:
                out.append(dict(type="real", root=e.real, tau_s=-1 / e.real if e.real < 0 else None,
                                t_double_s=onp.log(2) / e.real if e.real > 0 else None))
        return out
    lo = describe(onp.linalg.eigvals(Al)); la = describe(onp.linalg.eigvals(Alat))
    osc = sorted([x for x in lo if x["type"] == "osc"], key=lambda x: -x["wn_rad_s"])
    res = {}
    if len(osc) == 2: res["short_period"], res["phugoid"] = osc
    else: res["longitudinal_roots"] = lo
    reals = sorted([x for x in la if x["type"] == "real"], key=lambda x: x["root"])
    oscl = [x for x in la if x["type"] == "osc"]
    if oscl and len(reals) == 2:
        res["dutch_roll"] = oscl[0]; res["roll"] = reals[0]; res["spiral"] = reals[1]
    else: res["lateral_roots"] = la
    res["CAP_g_per_rad"] = None
    if "short_period" in res:
        nz_a = q * S * D["CLa"] / (m * g)
        res["CAP"] = res["short_period"]["wn_rad_s"] ** 2 / nz_a
    return res

dyn = {}
for V in (22, 36):
    t, D = derivs(V, 2.6)
    M = modes(V, 2.6, mp26, D, t["CL"], t["CD"])
    dyn[f"{V}ms"] = dict(alpha=t["alpha_trim"], de=t["de_trim"], CL=t["CL"], derivatives=D, modes=M)
    log(V, D, json.dumps(M, default=float))
R["stability_dynamics_2.6kg"] = dyn

# ---------------------------------------------------------------- control power
ctrl = {}
for V in (15, 36):
    t, D = (derivs(V, 2.6) if V == 15 else (None, dyn["36ms"]["derivatives"]))
    Dd = D
    for da_max in (15, 20):
        p = -Dd["Cl_da_per_deg"] * da_max / Dd["Clp"] * 2 * V / b
        ctrl[f"{V}ms_da{da_max}"] = dict(p_deg_s=float(onp.degrees(abs(p))), pb_2V=float(abs(p) * b / (2 * V)))
    ctrl[f"{V}ms_derivs"] = dict(Cl_da_per_deg=Dd["Cl_da_per_deg"], Cn_da_per_deg=Dd["Cn_da_per_deg"], Clp=Dd["Clp"],
                                 Cn_dr_per_deg=Dd["Cn_dr_per_deg"], Cnb=Dd["Cnb"],
                                 beta_per_deg_rudder=-Dd["Cn_dr_per_deg"] / (Dd["Cnb"] * onp.pi / 180))
# elevator authority: forward CG (SM 15 %), need Cm = 0 at trimmed CLmax
fwd = stall["fwd_SM15"]
ctrl["elevator_authority_fwdCG"] = dict(cg_mm=fwd["cg_mm"], CLmax_trim=fwd["CLmax_trim"], alpha=fwd["alpha_stall"],
                                        de_required_deg=fwd["de_at_CLmax"],
                                        note="model elevator effectiveness is linear (NeuralFoil flap model); real ~20 % less beyond ~15 deg")
# 5 g pull at 36 m/s, fwd CG, 3.0 kg  (quasi-steady incl. pitch-rate tail load)
def pull(V, n, mass, cg):
    t = am.trim(P, V, mass, cg_x_mm=cg, n_load=n)
    qr = (n - 1) * am.G / V
    a, d = t["alpha_trim"], t["de_trim"]
    for _ in range(6):
        r0 = am.aero(P, V, a, q=qr, de=d, cg_x_mm=cg); r1 = am.aero(P, V, a, q=qr, de=d + 1, cg_x_mm=cg)
        ra = am.aero(P, V, a + 0.2, q=qr, de=d, cg_x_mm=cg)
        CLreq = n * mass * am.G / (0.5 * am.RHO * V ** 2 * S)
        J = onp.array([[(ra["CL"] - r0["CL"]) / 0.2, r1["CL"] - r0["CL"]], [(ra["Cm"] - r0["Cm"]) / 0.2, r1["Cm"] - r0["Cm"]]])
        st = onp.linalg.solve(J, -onp.array([r0["CL"] - CLreq, r0["Cm"]])); a += st[0]; d += st[1]
    return dict(alpha=float(a), de=float(d), q_rad_s=qr)
ctrl["pull_5g_36ms_3.0kg_fwdCG"] = pull(36, 5, 3.0, fwd["cg_mm"])
ctrl["pull_5g_36ms_3.0kg_cg63"] = pull(36, 5, 3.0, CG)
R["control_power"] = ctrl
log("control", ctrl)


# ---------------------------------------------------------------- sensitivities
sens = {}
# (a) dihedral: lateral modes at 22 m/s
for dih in (0.0, 1.0, 2.0, 3.0):
    Pd = am.load_params(); Pd["wing"]["dihedral_deg"] = dih
    t = am.trim(Pd, 22, 2.6, stability=True)
    D = dict(dyn["22ms"]["derivatives"]); D.update({k: t[k] for k in ["CYb", "Clb", "Cnb", "CYp", "Clp", "Cnp", "CYr", "Clr", "Cnr"]})
    Mo = modes(22, 2.6, mp26, D, t["CL"], t["CD"])
    sens[f"dihedral_{dih}deg"] = dict(Clb=D["Clb"], Cnb=D["Cnb"], Clr=D["Clr"], Cnr=D["Cnr"],
                                      spiral_criterion_ClbCnr_over_CnbClr=D["Clb"] * D["Cnr"] / (D["Cnb"] * D["Clr"]),
                                      spiral=Mo.get("spiral"), dutch_roll=Mo.get("dutch_roll"))
    log("dihedral", dih, sens[f"dihedral_{dih}deg"])
# (b) tail turbulator (forced transition at 25 % on H-tail & fin): low-speed NP and Cnb
Pt = am.load_params(); Pt["aero_assumptions"]["tail_trip_xtr"] = 0.25
for V in (15, 22):
    t = am.trim(Pt, V, 2.6, stability=True)
    rp, rm = am.aero(Pt, V, t["alpha_trim"] + 0.5, de=t["de_trim"]), am.aero(Pt, V, t["alpha_trim"] - 0.5, de=t["de_trim"])
    xnp = CG - (rp["Cm"] - rm["Cm"]) / (rp["CL"] - rm["CL"]) * c * 1e3
    sens[f"tail_tripped_{V}ms"] = dict(x_np_mm=xnp, SM_cg63_pct=100 * (xnp - CG) / (c * 1e3), Cnb=t["Cnb"], de_trim=t["de_trim"],
                                      D_N=t["D"], D_untripped_N=[r for r in polar["2.6kg"] if r["V"] == V][0]["D_N"])
    log("trip", V, sens[f"tail_tripped_{V}ms"])
# (c) rear prop stop position: drag at 25 / 36 m/s
for mode in ("aligned", "random", "worst"):
    cda = am.estimate_rear_prop_cda(P, mode)
    sens[f"rear_prop_{mode}"] = dict(CdA_m2=cda["total"], D_25ms_N=cda["total"] * 0.5 * am.RHO * 25 ** 2,
                                     D_36ms_N=cda["total"] * 0.5 * am.RHO * 36 ** 2, P_25ms_W=cda["total"] * 0.5 * am.RHO * 25 ** 3,
                                     P_36ms_W=cda["total"] * 0.5 * am.RHO * 36 ** 3)
# (d) washout +1 deg: spanwise stall onset
Pw = am.load_params(); Pw["wing"]["washout_deg"] = 2.5
ap_w = am.build_airplane(Pw, include_bodies=False, include_tails=False)
for a in onp.arange(6, 16.1, 0.5):
    vlm = asb.VortexLatticeMethod(ap_w, asb.OperatingPoint(velocity=12, alpha=a), spanwise_resolution=16, chordwise_resolution=6,
                                  align_trailing_vortices_with_wind=True); vlm.run()
    st = am.vlm_wing_strips(vlm, a, P=Pw)
    cl = onp.interp(ys30, st["y"], st["lift_per_span"] / (0.5 * am.RHO * 144 * st["chord"]))
    if (cl / clmax2d).max() >= 1:
        sens["washout_2.5deg_spanwise_stall"] = dict(alpha=float(a), y_first_stall_mm=float(ys30[onp.argmax(cl / clmax2d)] * 1e3)); break
log("sens", {k: v for k, v in sens.items() if "dihedral" not in k})
R["sensitivities"] = sens

with open(os.path.join(HERE, "out_aero.json"), "w") as fh:
    json.dump(R, fh, indent=1, default=float)
log("done")
