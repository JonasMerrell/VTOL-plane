"""Fuselage pod: beam loads (6 g flight, hover x2 dynamic, 8 g skid landing, 10 g belly crash) on the itemised
mass model design/mass_cg.py (CG x=63), foam+glass shell sizing (with battery hatch), battery retention under 10 g
(bulkheads x=-136/+106), front skid bow (x=-150) + ventral rear skid sizing for an 8 g landing at 3.0 kg,
boom socket and rear-motor mount.
Writes analysis/out_structures_fuselage.json and plots/structures_fuselage_bending.png.

Run:  python3 analysis/structures_fuselage.py
"""
import os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import structures_common as sc

sys.path.insert(0, os.path.join(sc.ROOT, "design"))
import mass_cg  # noqa: E402

P = sc.P; F = P["fuselage"]; BB = F["battery_bay"]
X0, X1 = F["nose_x"], F["pod_end_x"]
X_SPAR, X_PIN = 64.0, 165.0
X_REAR = P["rear_motor"]["x"]
X_BOW = -150.0                                   # front skid bow
X_VENTRAL = 850.0                                # rear landing point: bottom of the ventral skid-fin (x 770..875)
Z_BOW_ROOT, Y_BOW_ROOT, Y_FOOT, Z_FOOT = -75.0, 40.0, 150.0, -152.0
Z_VENTRAL, Z_BOOM = -113.0, P["tail_boom"].get("z", -5)
BULK = BB["bulkheads_x"]                         # [-136, 106]
BATT = {"6S2P P50B 21700": dict(x=BB["battery_cg_x"]["6S2P 21700 (126x70x44)"], L=126.0),
        "6S3P P50B 21700": dict(x=BB["battery_cg_x"]["6S3P 21700 (189x70x44)"], L=189.0)}
BATT_W, BATT_H = 70.0, 44.0
WING_KEYS = ("wing panels", "main spar", "outer spars", "aileron servos", "front motors", "front props",
             "front ESCs", "tilt servos", "tilt mechanisms", "nacelle shells")


def masses(battery):
    """Split mass_cg items into fuselage-beam point loads and the wing group (enters at spar + pin)."""
    fus, wing = [], []
    for name, g, x, y, z in mass_cg.ITEMS:
        tgt = wing if name.startswith(WING_KEYS) else fus
        if name.startswith("tail boom"):         # distribute the boom 300..900
            for xx in np.linspace(310, 890, 12):
                fus.append((g / 12000, xx))
            continue
        if name.startswith("fuselage shell"):    # distribute the shell over the pod
            for xx in np.linspace(X0 + 10, X1 - 10, 40):
                fus.append((g / 40000, xx))
            continue
        tgt.append((g / 1000, x))
    b = BATT[battery]
    fus.append((mass_cg.BATTS[battery] / 1000, b["x"]))
    mw = sum(m for m, _ in wing); xw = sum(m * x for m, x in wing) / mw
    return fus, (mw, xw)


def beam(pts_force, x):
    V = np.array([sum(Fp for Fp, xp in pts_force if xp <= xi) for xi in x])
    M = np.array([sum(Fp * (xi - xp) for Fp, xp in pts_force if xp <= xi) for xi in x]) / 1000
    return V, M


def ellipse_section(lam_out, lam_in, foam, t_foam=5.0, a=None, b=None, hatch_half_angle_deg=0.0, n=360):
    a = a or F["max_width"] / 2; b = b or F["max_height"] / 2
    th = np.linspace(0, 2 * np.pi, n, endpoint=False)
    y, z = a * np.cos(th), b * np.sin(th)
    ds = np.hypot(np.gradient(y), np.gradient(z))
    keep = np.ones(n, bool)
    if hatch_half_angle_deg > 0:
        keep = np.abs(np.degrees(th) - 90) > hatch_half_angle_deg
    Et = lam_out["Et"] + lam_in["Et"] + sc.FOAM[foam]["E"] * t_foam
    EA = Et * ds * keep
    zna = (EA * z).sum() / EA.sum()
    EI = (EA * (z - zna) ** 2).sum()
    return dict(EI=EI, zna=zna, zmax=(z[keep] - zna).max(), zmin=(zna - z[keep]).max(), perim=ds.sum(),
                areal=lam_out["areal"] + lam_in["areal"] + sc.FOAM[foam]["rho"] * t_foam, Ex=lam_out["Ex"])


def landing_gear(m_total=sc.MASS_MAX, n=8.0, xcg=sc.P["cg_target_x"]):
    """Front bow (two cantilever legs from the belly clamp to the feet) + ventral rear skid, 8 g at 3.0 kg."""
    W = n * m_total * sc.G0
    R_rear = W * (xcg - X_BOW) / (X_VENTRAL - X_BOW)
    R_front = W - R_rear
    P_foot = R_front / 2
    dy, dz = Y_FOOT - Y_BOW_ROOT, Z_BOW_ROOT - Z_FOOT
    L_leg = np.hypot(dy, dz)
    M_root = P_foot * dy / 1000                      # vertical foot load x lateral lever (frictionless feet: worst)
    out = dict(total_N=W, front_bow_N=R_front, per_foot_N=P_foot, rear_ventral_N=R_rear, leg_length_mm=L_leg,
               M_leg_root_Nm=M_root)
    rods = {}
    for d in (4.0, 5.0, 6.0):
        Z = np.pi * d ** 3 / 32; I = np.pi * d ** 4 / 64
        sig = M_root * 1000 / Z
        k_leg = 3 * 120e3 * I / dy ** 3               # N/mm vertical at the foot (bending of the lateral arm)
        F_allow = 1000.0 * Z / dy                     # pultruded CF rod flexural ~1500; 1000 MPa used
        x_lim = F_allow / k_leg
        E_abs = 2 * 0.5 * F_allow * x_lim / 1000      # J, two legs
        m_front = m_total * (X_VENTRAL - xcg) / (X_VENTRAL - X_BOW)
        rods[f"CF rod {d:g} mm"] = dict(sigma_MPa=sig, MS=1000.0 / sig - 1, k_leg_N_per_mm=k_leg,
                                        defl_8g_mm=P_foot / k_leg, n_at_failure=n * F_allow / P_foot,
                                        sink_rate_at_failure_m_s=np.sqrt(2 * E_abs / m_front),
                                        bow_mass_g=(2 * L_leg + 2 * Y_BOW_ROOT) * np.pi * d ** 2 / 4 * 1.55e-3)
    out["cf_rod"] = rods
    # printed PETG leg, rectangular b (fore-aft) x h (vertical), allowable 30 MPa (layer lines along the leg)
    sig_petg = 30.0
    Zreq = M_root * 1000 / sig_petg
    out["petg_leg"] = dict(sigma_allow_MPa=sig_petg, Z_required_mm3=Zreq,
                           section_14x14_MS=sig_petg / (M_root * 1000 / (14 * 14 ** 2 / 6)) - 1,
                           section_12x16_MS=sig_petg / (M_root * 1000 / (12 * 16 ** 2 / 6)) - 1,
                           mass_14x14_g=(2 * L_leg + 80) * 14 * 14 * 1.27e-3,
                           note="print flat with layers along the leg; TPU feet; PETG creeps/whitens, CF rod preferred")
    # belly attachment: two printed PA-CF clamps at y=+-40 on a 2 mm ply belly plate (60x100) bonded to the shell
    plate_A = 60.0 * 100.0
    out["belly_attachment"] = dict(
        note="bow is one continuous rod across the belly, so the leg moments close inside the rod between the clamps; "
             "the belly sees the vertical reactions plus the clamp couple",
        clamp_load_N=P_foot, clamp_couple_Nm=M_root, clamp_bolt_spacing_mm=20.0,
        bolt_tension_N=M_root * 1000 / 20.0 / 2 + P_foot / 2,
        foam_crush_under_plate_MPa=R_front / plate_A, MS_foam_crush_XPS=sc.FOAM["XPS_33"]["sig_c"] / (R_front / plate_A) - 1,
        plate_bond_shear_MPa=R_front / plate_A,
        recommend="2 mm ply belly plate 60x100 mm bonded inside the shell and butted against the x=-136 bulkhead; "
                  "two PA-CF rod clamps, 2x M3 each into T-nuts/inserts in the plate")
    out["belly_attachment"]["MS_M3_insert_pullout"] = 400.0 / out["belly_attachment"]["bolt_tension_N"] - 1
    # ventral skid-fin as rear landing point: in-plane vertical load, lateral friction mu=0.5 (side-drift landing)
    lat = 0.5 * R_rear
    arm = abs(Z_VENTRAL - Z_BOOM)
    out["ventral_skid"] = dict(R_vertical_N=R_rear, lateral_N=lat, plate_root_moment_Nm=lat * arm / 1000,
                               plate_sigma_MPa=lat * arm / (105 * 5 ** 2 / 6), boom_torsion_Nm=lat * arm / 1000,
                               boom_bending_at_pod_end_Nm=R_rear * (X_VENTRAL - X1) / 1000,
                               note="5 mm CF/G10 plate, 105 mm root along the boom; G10 allowable ~250 MPa")
    return out


def main():
    out = {}
    x = np.linspace(X0, 900, 501)
    cases = {}
    for batt in BATT:
        fus, (mw, xw) = masses(batt)
        m_fus = sum(m for m, _ in fus); mtot = m_fus + mw
        xcg = (sum(m * xx for m, xx in fus) + mw * xw) / mtot
        tag = "6s2p" if "2P" in batt else "6s3p"
        out[f"mass_{tag}"] = dict(auw_kg=mtot, xcg_mm=xcg, wing_group_kg=mw, wing_group_x_mm=xw,
                                  battery_x_mm=BATT[batt]["x"])
        # (1) +6 g ult: wing reaction at spar + pin couple balancing pitch about the spar
        n = 6.0
        f = [(-n * m * sc.G0, xx) for m, xx in fus]
        Ftot = -sum(F_ for F_, _ in f); Mz = sum(F_ * (xx - X_SPAR) for F_, xx in f)
        R_p = -Mz / (X_PIN - X_SPAR); R_s = Ftot - R_p
        cases[f"flight_6g_{tag}"] = beam(f + [(R_s, X_SPAR), (R_p, X_PIN)], x)
        # (2) hover, 2x dynamic x1.5 = 3 g: front thrust (through the wing) at the pivot x, rear at x=409
        nH = 3.0
        T_total = nH * mtot * sc.G0
        T_rear = T_total * (xcg - sc.X_PIVOT) / (X_REAR - sc.X_PIVOT)
        T_front_net = T_total - T_rear - nH * mw * sc.G0
        R_p = T_front_net * (sc.X_PIVOT - X_SPAR) / (X_PIN - X_SPAR); R_s = T_front_net - R_p
        f = [(-nH * m * sc.G0, xx) for m, xx in fus] + [(T_rear, X_REAR), (R_s, X_SPAR), (R_p, X_PIN)]
        cases[f"hover_2x_{tag}"] = beam(f, x)
        out[f"hover_thrust_split_{tag}"] = dict(xcg_mm=xcg, rear_share=T_rear / T_total)
        # (3) 8 g landing on bow (x=-150) + ventral (x=850)
        n = 8.0
        f = [(-n * m * sc.G0, xx) for m, xx in fus] + [(-n * mw * sc.G0, xw)]
        Ft = -sum(F_ for F_, _ in f); Mf = sum(F_ * (xx - X_BOW) for F_, xx in f)
        R_r = -Mf / (X_VENTRAL - X_BOW); R_f = Ft - R_r
        cases[f"landing_8g_{tag}"] = beam(f + [(R_f, X_BOW), (R_r, X_VENTRAL)], x)
        out[f"skid_reactions_8g_{tag}_N"] = dict(front_bow=R_f, rear_ventral=R_r)
        # (4) 10 g belly crash: uniform contact along the pod bottom
        n = 10.0
        f = [(-n * m * sc.G0, xx) for m, xx in fus] + [(-n * mw * sc.G0, xw)]
        Ft = -sum(F_ for F_, _ in f)
        xs = np.linspace(X0 + 40, X1, 60)
        cases[f"belly_10g_{tag}"] = beam(f + [(Ft / len(xs), xx) for xx in xs], x)
    pod = x <= X1
    out["cases_max_M_Nm"] = {k: dict(M_max_pod=float(np.abs(v[1][pod]).max()), x_at=float(x[pod][np.argmax(np.abs(v[1][pod]))]),
                                      M_at_hatch_aft_end=float(np.interp(F["hatch"]["x1"], x, v[1])),
                                      M_at_hatch_fwd_end=float(np.interp(F["hatch"]["x0"], x, v[1])),
                                      M_at_pod_end_boom=float(np.interp(X1, x, v[1])), V_max=float(np.abs(v[0][pod]).max()))
                             for k, v in cases.items()}
    # shell sized on the pod section; at x>300 the boom (inside the pod 300..440) carries the moment
    Mdes = max(abs(float(np.interp(xx, x, v[1]))) for v in cases.values() for xx in np.linspace(X0, 300, 120))
    Mhatch = max(max(abs(float(np.interp(xx, x, v[1]))) for xx in np.linspace(F["hatch"]["x0"], F["hatch"]["x1"], 40))
                 for v in cases.values())
    shells = {}
    for foam in sc.FOAM:
        for lab, lo, li, tf in (("2x80 out / 49 in, 5 mm foam", [(80, "0/90"), (80, "45")], [(49, "45")], 5.0),
                                ("1x80+1x49 out / 49 in, 5 mm foam", [(80, "0/90"), (49, "45")], [(49, "45")], 5.0)):
            Lo, Li = sc.laminate(lo, foam), sc.laminate(li, None)
            full = ellipse_section(Lo, Li, foam, tf)
            hatch = ellipse_section(Lo, Li, foam, tf, hatch_half_angle_deg=40)
            eps_allow = sc.wrinkle_stress(Lo["Ex"], foam) / Lo["Ex"]
            e_full = Mdes * 1000 * max(full["zmax"], full["zmin"]) / full["EI"]
            e_hat = Mhatch * 1000 * max(hatch["zmax"], hatch["zmin"]) / hatch["EI"]
            shells[f"{foam} | {lab}"] = dict(EI_full_Nm2=full["EI"] * 1e-6, EI_hatch_Nm2=hatch["EI"] * 1e-6,
                                             strain_full_pct=100 * e_full, strain_hatch_pct=100 * e_hat,
                                             wrinkle_allow_pct=100 * eps_allow, MS_wrinkle=eps_allow / max(e_full, e_hat) - 1,
                                             shell_mass_g=full["areal"] * full["perim"] * (X1 - X0) * 0.8 * 1e-6)
    out["design_M_ult_pod_Nm"] = Mdes; out["hatch_M_ult_Nm"] = Mhatch
    out["shell_options"] = shells
    # battery retention 10 g, bulkheads at x=-136 (fwd) and +106 (aft), contact face 70 x 44 mm
    br = {}
    for batt, b in BATT.items():
        m = mass_cg.BATTS[batt] / 1000; Fb = 10 * m * sc.G0
        t = 2.0
        x_front = b["x"] - b["L"] / 2; x_back = b["x"] + b["L"] / 2
        gap_f, gap_a = x_front - BULK[0], BULK[1] - x_back
        # bulkhead: 2 mm ply spanning the 76 mm bay, battery face 70x44 near the floor -> centre strip load
        span = BB["inner_w"]
        w_strip = Fb / BATT_H                                   # N/mm over the 44 mm height, spanning 76 mm
        M_strip = w_strip * (span / 4 - BATT_W / 8)              # N mm per mm height, partial UDL, simply supported
        sig = M_strip * 6 / t ** 2 * 1.5                        # x1.5 for cell-end point contact
        br[batt] = dict(F_10g_N=Fb, battery_x_span_mm=[x_front, x_back], gap_to_fwd_bulkhead_mm=gap_f,
                        gap_to_aft_bulkhead_mm=gap_a, plate_sigma_MPa=sig, MS_plate_2mm_ply=sc.MAT["birch_ply"]["sig_u"] / sig - 1,
                        bulkhead_bond_shear_MPa=Fb / (2 * (BB["inner_w"] + 76) * 6))
    out["battery_retention"] = br
    out["battery_retention_recommend"] = (
        "2 mm ply bulkheads at x=-136 and +106 bonded with fillets; battery on hook-loop pad (2x 20x60 mm, ~170 N shear) + "
        "2x 20 mm straps through the floor; fill the gap between the pack and the fwd bulkhead with a foam/printed spacer "
        "per pack (6S2P: ~%.0f mm), otherwise the pack hits the bulkhead with a running start." %
        br["6S2P P50B 21700"]["gap_to_fwd_bulkhead_mm"])
    out["landing_gear_8g_3kg"] = landing_gear()
    Mboom = 21.7
    Ls = (X1 - 300.0)
    out["boom_socket"] = dict(engagement_mm=Ls, bearing_MPa=6 * Mboom * 1000 / (16 * Ls ** 2),
                              bulkhead_force_N=Mboom * 1000 / Ls,
                              recommend="boom bonded through two 2 mm ply / 3 mm PA-CF bulkheads at x=300 and x=440, "
                                        "plus 2x M3 clamp at x=440; keep >=140 mm engagement")
    T_rear_ult = 1.5 * sc.T_REAR_MAX
    out["rear_motor_mount"] = dict(F_ult_N=T_rear_ult, recommend="printed hollow pylon bonded onto the tail boom and into the "
                                   "foam (see structures_nacelle rear_pylon); motor on 4x M3, ~%.0f N per bolt" % (T_rear_ult / 4))
    sc.save_json("out_structures_fuselage.json", sc.rnd(out))
    fig, ax = plt.subplots(2, 1, figsize=(9, 6), sharex=True)
    for k, (V, M) in cases.items():
        ax[0].plot(x, V, label=k); ax[1].plot(x, M, label=k)
    ax[0].set_ylabel("V [N]"); ax[1].set_ylabel("M [N m]"); ax[1].set_xlabel("x [mm]")
    for a in ax:
        a.grid(alpha=.3); a.axvspan(BULK[0], BULK[1], color="y", alpha=.15); a.axvline(X1, c="k", lw=.6)
    ax[0].legend(fontsize=6, ncol=2); ax[0].set_title("Fuselage + boom ultimate shear/bending (mass_cg.py, CG 63; yellow = battery bay)")
    fig.tight_layout(); fig.savefig(os.path.join(sc.PLOTS, "structures_fuselage_bending.png"), dpi=110); plt.close(fig)
    return out


if __name__ == "__main__":
    import json
    print(json.dumps(sc.rnd(main()), indent=1))
