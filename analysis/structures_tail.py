"""Tail boom: bending/torsion under tail loads at V_D=42 m/s, deflection & twist, boom modes (vertical, lateral,
torsion) vs rear-motor (x=409) and front-motor 1P / blade-pass frequencies, tail divergence check.
Writes analysis/out_structures_tail.json and plots/structures_tail_campbell.png.

Run:  python3 analysis/structures_tail.py
"""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import structures_common as sc
from structures_nacelle import apc_static

P = sc.P
TB, HT, VT = P["tail_boom"], P["htail"], P["vtail"]
X_CLAMP = P["fuselage"]["pod_end_x"]      # boom leaves the pod at x=440 (clamped from x=300..440)
S_H = HT["span"] * (HT["root_chord"] + HT["tip_chord"]) / 2 * 1e-6
S_V = VT["height"] * (VT["root_chord"] + VT["tip_chord"]) / 2 * 1e-6     # ONE fin on top of the stab
# ventral skid-fin under the boom, x 770..875, bottom at z=-113 (boom axis z=-5): 5 mm CF/G10 plate
VEN_X0, VEN_X1, VEN_ZBOT = 770.0, 875.0, -113.0
Z_BOOM = TB.get("z", -5)
VEN_H = abs(VEN_ZBOT - Z_BOOM) - TB["od"] / 2
S_VEN = (VEN_X1 - VEN_X0) * VEN_H * 1e-6
Z_VEN = -(TB["od"] / 2 + 0.45 * VEN_H)       # ventral CP below the boom axis (mm)
X_VEN = VEN_X0 + 0.25 * (VEN_X1 - VEN_X0)
X_H = HT["x_le"] + 0.25 * (HT["root_chord"] + HT["tip_chord"]) / 2
X_V = VT["x_le"] + 0.25 * (VT["root_chord"] + VT["tip_chord"]) / 2
Z_FIN = 0.45 * VT["height"] + 13          # fin CP above the boom axis (stab on top of the boom, ~13 mm)
M_TAIL = (45 + 45 + 15 + 22) / 1000       # mass_cg.py: H-stab, fin+rudder+ventral, tail mount, tail servos
X_TAIL_CG = 815.0
I_TAIL_ROLL = 0.045 * (HT["span"] / 1000) ** 2 / 12 + 0.030 * 0.09 ** 2 + 0.015 * 0.055 ** 2 + 0.037 * 0.015 ** 2
I_TAIL_PITCH = M_TAIL * 0.04 ** 2
CL_MAX_TAIL = 0.9


def boom_props(mat):
    t = sc.tube(TB["od"], TB["id"], mat)
    return t


def boom_modes(mat, n=30):
    t = boom_props(mat)
    x = np.linspace(X_CLAMP, TB["x1"], n) / 1000
    L = x - x[0]
    m = np.full(n, t["A"] * 1e-6 * t["rho"])
    EI = np.full(n, t["E"] * t["I"] * 1e-6)
    GJ = np.full(n, t["G"] * t["J"] * 1e-6)
    Ip = np.full(n, t["rho"] * t["J"] * 1e-12)
    i = int(np.argmin(abs(x * 1000 - X_TAIL_CG)))
    # bending (vertical == lateral for a round tube; lateral uses yaw inertia, same order) + torsion (roll of tail)
    K, M, free = sc.fe_beam(L, EI, GJ, m, 0 * m, Ip, [(i, M_TAIL, 0.0, I_TAIL_ROLL)], clamp=0)
    # rotary inertia of tail about pitch axis on the slope DOF
    M[3 * i + 1, 3 * i + 1] += I_TAIL_PITCH
    f, V = sc.modes(K, M, free, 6)
    kinds = []
    for j in range(len(f)):
        full = np.zeros(K.shape[0]); full[free] = V[:, j]
        b = np.abs(full[0::3]).max(); tw = np.abs(full[2::3]).max() * 0.2
        kinds.append("torsion (tail roll)" if tw > b else "bending")
    return f, kinds, t


def main():
    out = dict(assumptions=dict(S_htail_m2=S_H, S_fin_m2=S_V, S_ventral_m2=S_VEN, CL_max_tail=CL_MAX_TAIL, x_H_mm=X_H,
                                fin_cp_height_mm=Z_FIN, ventral_cp_mm=Z_VEN, clamp_x_mm=X_CLAMP, tail_mass_kg=M_TAIL,
                                note="single top fin + ventral skid-fin; rudder case = top fin at CLmax alone; "
                                     "sideslip case (beta 12 deg) loads fin and ventral in the same direction (torsions oppose)"))

    def loads(V, mat):
        q = 0.5 * sc.RHO * V ** 2
        t = boom_props(mat)
        L_H = q * S_H * CL_MAX_TAIL
        L_V = q * S_V * CL_MAX_TAIL
        beta = np.radians(12)
        Lf_b, Lv_b = q * S_V * 4.0 * beta, q * S_VEN * 3.0 * beta      # sideslip: fin a~4.0/rad, ventral ~3.0/rad
        arm_H = (X_H - X_CLAMP) / 1000; arm_V = (X_V - X_CLAMP) / 1000; arm_ven = (X_VEN - X_CLAMP) / 1000
        inertia = 6 * M_TAIL * sc.G0
        Mv = 1.5 * (L_H + inertia) * arm_H
        Mh = 1.5 * max(L_V * arm_V, Lf_b * arm_V + Lv_b * arm_ven)
        Mb = np.hypot(Mv, 0.7 * Mh)
        T_rud = L_V * Z_FIN / 1000
        T_beta = abs(Lf_b * Z_FIN + Lv_b * Z_VEN) / 1000
        T_asym = 0.5 * L_H * 0.42 * HT["span"] / 2 / 1000
        T = 1.5 * (max(T_rud, T_beta) + 0.5 * T_asym)
        sig = Mb * 1000 * (t["od"] / 2) / t["I"]
        tau = T * 1000 * (t["od"] / 2) / t["J"]
        EI = t["E"] * t["I"] * 1e-6; GJ = t["G"] * t["J"] * 1e-6
        return dict(V=V, L_htail_limit_N=L_H, L_fin_limit_N=L_V, side_beta12_fin_N=Lf_b, side_beta12_ventral_N=Lv_b,
                    M_bend_ult_Nm=Mb, sigma_MPa=sig, MS_bending=t["sig_allow"] / sig - 1,
                    T_ult_Nm=T, tau_MPa=tau, MS_torsion=(0.25 * t["sig_allow"]) / tau - 1,
                    tip_defl_limit_mm=(L_H + inertia) * arm_H ** 3 / (3 * EI) * 1000,
                    twist_limit_deg=np.degrees(T_rud * arm_V / GJ))
    res = {}
    for mat in ("cf_pultruded", "cf_rollwrapped"):
        t = boom_props(mat)
        EI = t["E"] * t["I"] * 1e-6
        aH = 2 * np.pi * 4.0 / 6.0
        arm_H = (X_H - X_CLAMP) / 1000
        qD = 2 * EI / (S_H * aH * arm_H ** 2)
        f, kinds, _ = boom_modes(mat)
        Vs = np.linspace(30, 120, 361)
        ms = np.array([min(loads(v, mat)["MS_bending"], loads(v, mat)["MS_torsion"]) for v in Vs])
        Vmax = float(Vs[np.argmax(ms < 0)]) if (ms < 0).any() else float(Vs[-1])
        res[mat] = dict(tube=t["name"], at_42=loads(42.0, mat), at_58=loads(58.0, mat), V_max_strength=Vmax,
                        V_boom_divergence=np.sqrt(2 * qD / sc.RHO),
                        modes_Hz=f, mode_kind=kinds, mass_g=t["A"] * (TB["x1"] - TB["x0"]) * 1e-9 * t["rho"] * 1000)
    out["boom"] = res
    out["ventral_landing_note"] = "8 g/3.0 kg rear reaction on the ventral (50 N, x=850) gives 20.6 N m boom bending at the " \
                                  "pod end and 2.7 N m torsion with mu=0.5 side friction (see out_structures_fuselage.json)"
    rw = boom_props("cf_rollwrapped")
    out["ventral_landing_boom_check"] = dict(sigma_MPa=20.6e3 * 8 / rw["I"], MS=rw["sig_allow"] / (20.6e3 * 8 / rw["I"]) - 1,
                                             tau_MPa=2.7e3 * 8 / rw["J"])
    # excitation frequencies
    rpm, Tst, _ = apc_static(os.path.join(sc.ROOT, "data", "apc", "PER3_12x6E.dat"))   # rear prop 12x6E
    rpm_hover = float(np.interp(sc.MASS * sc.G0 / 3, Tst, rpm))
    rpm_hover_max = float(np.interp(sc.MASS_MAX * sc.G0 / 3, Tst, rpm))
    exc = dict(rear_prop="APC 12x6E", rear_motor_hover_rpm=rpm_hover, hover_rpm_3kg=rpm_hover_max,
               rpm_for_1p8kg=float(np.interp(1.8 * sc.G0, Tst, rpm)), rpm_max=12000,
               f1P_hover_Hz=rpm_hover / 60, f2P_hover_Hz=2 * rpm_hover / 60,
               f1P_range_Hz=[3000 / 60, 12000 / 60], f2P_range_Hz=[6000 / 60, 24000 / 60])
    out["excitation"] = exc
    # resonance assessment
    for mat, r in res.items():
        fl = []
        for f in r["modes_Hz"][:4]:
            near = []
            for lab, fe in (("1P hover", exc["f1P_hover_Hz"]), ("2P hover", exc["f2P_hover_Hz"]),
                            ("1P 3kg", rpm_hover_max / 60), ("2P 3kg", 2 * rpm_hover_max / 60)):
                if abs(f - fe) / fe < 0.15:
                    near.append(lab)
            fl.append(dict(f=f, within_15pct_of=near))
        r["resonance"] = fl
    sc.save_json("out_structures_tail.json", sc.rnd(out))

    # Campbell diagram
    fig, ax = plt.subplots(figsize=(8, 5))
    rp = np.linspace(0, 12500, 50)
    ax.plot(rp, rp / 60, "k", label="1P"); ax.plot(rp, 2 * rp / 60, "k--", label="2P (blade pass)")
    cols = {"cf_pultruded": "tab:red", "cf_rollwrapped": "tab:blue"}
    for mat, r in res.items():
        for f, k in zip(r["modes_Hz"][:4], r["mode_kind"][:4]):
            ax.axhline(f, c=cols[mat], lw=1, ls="-" if "bend" in k else ":")
            ax.text(200, f + 3, f"{mat} {k} {f:.0f} Hz", fontsize=7, color=cols[mat])
    ax.axvspan(exc["rear_motor_hover_rpm"], rpm_hover_max, color="g", alpha=.2, label="hover rpm 2.6-3.0 kg")
    ax.set_xlabel("rear motor rpm"); ax.set_ylabel("Hz"); ax.set_ylim(0, 450); ax.legend(loc="upper right")
    ax.set_title("Tail boom 16x14 modes (clamped at pod end x=440) vs rotor orders"); ax.grid(alpha=.3)
    fig.tight_layout(); fig.savefig(os.path.join(sc.PLOTS, "structures_tail_campbell.png"), dpi=110); plt.close(fig)
    return out


if __name__ == "__main__":
    import json
    print(json.dumps(sc.rnd(main()), indent=1))
