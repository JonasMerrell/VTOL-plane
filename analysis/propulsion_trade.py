"""
Motor x prop trade study for the tilt-tricopter VTOL (front tilt pair + rear fixed lift motor).

    python3 analysis/propulsion_trade.py      -> analysis/out_propulsion.json, analysis/plots/propulsion_*.png

Conditions
    Hover: each motor carries W/3 (CG x=63) x download factor; front at V=0.
        2.6 kg on Li-ion 6S2P P45B, 3.0 kg on Li-ion 6S3P P45B, both at SoC 50 %.
    Max static thrust: all three motors at full duty, 3.0 kg config, SoC 20 % (landing, worst case);
        clipped by the motor's max current (motors.json, ~10 s rating) and the APC E-prop RPM limit.
        Requirement: each motor's Tmax >= 1.7 x its hover share (=> total T/W >= 1.7 with every motor
        still able to give its +30 % control margin on top of hover; the per-motor margin is reported).
    Forward flight: two front motors, axial inflow, rear stopped; drag from propulsion_model.drag
        (out_aero.json if present, else CD0 0.033, e 0.8, AR 8). Vmax "burst" uses the motor max current,
        "sustained" (60 s dash) uses 80 % of it. 2.6 kg, 6S2P SoC 50 %.
    Ranking (front): gates = rated for 6S, verified data, T/W, Vmax_sustained >= 36 m/s, hover current
        <= 50 % of max. Score = mission-range proxy (6S2P, 80 % usable energy, minus 75 s hover + 16 s
        transition energy, cruise at best-range speed), with AUW corrected for motor mass.
    Ranking (rear): gates = 6S, T/W, disc clears wing TE by >= 20 mm. Score = hover battery power at
        2.6 kg + 0.4 W/g x motor mass (mass penalty ~ marginal hover power of the whole aircraft).
"""
from __future__ import annotations

import json
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.optimize import brentq, minimize_scalar

import propulsion_model as pm

HERE = os.path.dirname(os.path.abspath(__file__))
PLOTS = os.path.join(HERE, "plots")
os.makedirs(PLOTS, exist_ok=True)
PARAMS = json.load(open(os.path.join(HERE, "..", "design", "params.json")))

G = pm.G
P_AVIONICS = 2.5 + 7.0 + 1.5        # FC+GPS+RX, Walksnail VTX 500 mW, servos (avg)
import sys
sys.path.insert(0, os.path.join(HERE, "..", "design"))
import mass_cg  # noqa: E402
EMPTY_KG = mass_cg.cg(mass_cg.ITEMS)[0] / 1000.0     # itemised empty mass incl. 3x XRotor 2812 + props
MARGIN_KG = 0.060
M_DESIGN = EMPTY_KG + 0.900                            # 6S2P AUW (mass_cg.py)
M_MAX = 3.0                                            # spec ceiling (6S3P AUW 2.81 kg + margin stays below)
MOTOR_BUDGET_G = PARAMS["mass_budget_g"]["motors"]      # 330 g for three motors
REF_MOTOR_G = 83.0       # mass_cg.py carries XRotor 2812s

FRONT_PROPS = ["9x6", "9x7.5", "9x9", "10x5", "10x7", "10x8", "10x10", "11x7", "11x8"]
REAR_PROPS = ["10x5", "10x7", "11x7", "11x8", "12x6", "12x8", "13x6.5"]
REAR_X, WING_TE_X = PARAMS["rear_motor"]["x"], PARAMS["wing"]["root_chord"]   # 409, 230
FRONT_Y, FRONT_PIVOT_X = PARAMS["front_motors"]["y"], PARAMS["front_motors"]["pivot_x"]
FUSE_HALF_W = PARAMS["fuselage"]["max_width"] / 2

BAT_D = pm.BATTERIES["liion_6s2p_p45b"]
BAT_M = pm.BATTERIES["liion_6s3p_p45b"]
SUSTAIN = 0.8


def hover(prop, mot, mass, bat, download, soc=0.5):
    T = mass * G / 3 * download
    return pm.op_for_thrust(prop, mot, T, 0.0, bat, soc, n_motors=3, p_other=P_AVIONICS)


def tmax_static(prop, mot, bat, soc):
    return pm.op_full_throttle(prop, mot, 0.0, bat, soc, n_motors=3, p_other=P_AVIONICS)


CD0_CONS = 0.033      # conservative parabolic polar (CD0 0.033, e 0.8) used for the Vmax / dash gates


def excess_thrust(prop, mot, V, mass, frac=1.0, bat=BAT_D, soc=0.5, cd0=None):
    op = pm.op_full_throttle(prop, mot, V, bat, soc, n_motors=2, p_other=P_AVIONICS, i_limit=mot.i_max * frac)
    return 2 * op["thrust_N"] - pm.drag(V, mass, cd0=cd0), op


def vmax(prop, mot, mass, frac=1.0, bat=BAT_D, soc=0.5, cd0=None):
    f = lambda V: excess_thrust(prop, mot, V, mass, frac, bat, soc, cd0)[0]
    if f(15.0) < 0:
        return 0.0, None
    hi = 60.0
    if f(hi) > 0:
        return hi, None
    V = brentq(f, 15.0, hi, xtol=0.05)
    return V, excess_thrust(prop, mot, V, mass, frac, bat, soc, cd0)[1]


def cruise(prop, mot, V, mass, bat=BAT_D, soc=0.5, cd0=None):
    D = pm.drag(V, mass, cd0=cd0)
    return pm.op_for_thrust(prop, mot, D / 2, V, bat, soc, n_motors=2, p_other=P_AVIONICS)


V_MIN_FACTOR = 1.3    # cruise never below 1.3 Vs (gust / bank margin)


def best_range(prop, mot, mass, bat=BAT_D, soc=0.5, cd0=None):
    def f(V):
        op = cruise(prop, mot, V, mass, bat, soc, cd0)
        return op["P_bat"] / V if op else 1e9
    r = minimize_scalar(f, bounds=(V_MIN_FACTOR * pm.vstall(mass), 32.0), method="bounded", options={"xatol": 0.1})
    op = cruise(prop, mot, r.x, mass, bat, soc, cd0)
    return r.x, op


def best_endurance(prop, mot, mass, bat=BAT_D, soc=0.5):
    def f(V):
        op = cruise(prop, mot, V, mass, bat, soc)
        return op["P_bat"] if op else 1e9
    r = minimize_scalar(f, bounds=(V_MIN_FACTOR * pm.vstall(mass), 28.0), method="bounded", options={"xatol": 0.1})
    return r.x, cruise(prop, mot, r.x, mass, bat, soc)


def pick(op, keys=("rpm", "thrust_g", "throttle", "I_motor", "P_motor_in", "P_bat", "I_bat", "V_bat",
                   "eta_motor", "eta_prop", "loss_cu_W", "loss_total_W", "loss_W_per_g", "J")):
    if op is None:
        return None
    out = {k: round(float(op[k]), 4 if k in ("throttle", "eta_motor", "eta_prop", "J", "loss_W_per_g") else 1)
           for k in keys if k in op}
    if "limit" in op:
        out["limit"] = op["limit"]
    return out


def front_eval(mot, prop):
    m_delta = 2 * (mot.mass_g - REF_MOTOR_G) / 1000.0
    mD, mM = M_DESIGN + m_delta, M_MAX + m_delta
    hD = hover(prop, mot, mD, BAT_D, pm.DOWNLOAD_FRONT)
    hM = hover(prop, mot, mM, BAT_M, pm.DOWNLOAD_FRONT)
    tl = tmax_static(prop, mot, BAT_M, 0.2)
    th = tmax_static(prop, mot, BAT_M, 0.9)
    need = mM * G / 3 * pm.DOWNLOAD_FRONT
    tw = tl["thrust_N"] / need if hM else 0.0
    vb, opb = vmax(prop, mot, mD, 1.0)
    vs, ops = vmax(prop, mot, mD, SUSTAIN)
    vbc, _ = vmax(prop, mot, mD, 1.0, cd0=CD0_CONS)
    vsc, opsc = vmax(prop, mot, mD, SUSTAIN, cd0=CD0_CONS)
    dash = cruise(prop, mot, 36.0, mD)
    dash_c = cruise(prop, mot, 36.0, mD, cd0=CD0_CONS)
    cr = {str(V): pick(cruise(prop, mot, V, mD)) for V in (20, 22, 25)}
    vr, opr = best_range(prop, mot, mD)
    ve, ope = best_endurance(prop, mot, mD)
    # range proxy (6S2P P45B): 80 % usable energy minus VTOL phases
    e_use = 0.8 * BAT_D.wh_nom * 3600
    e_vtol = (hD["P_bat"] * 75 + 0.8 * hD["P_bat"] * 16) if hD else e_use
    range_km = max(e_use - e_vtol, 0) / (opr["P_bat"] / vr) / 1000 if opr else 0.0
    gates = {
        "rated_6s": mot.rated_6s and not mot.unverified,
        "tw_1p7": tw >= 1.7,
        "vmax_36_sustained_cd0_033": vsc >= 36.0,
        "dash36_current_le_70pct_cd0_033": bool(dash_c) and dash_c["I_motor"] <= 0.7 * mot.i_max,
        "hover_current_le_50pct": bool(hM) and hM["I_motor"] <= 0.5 * mot.i_max,
        "pitch_diam_le_0p85": prop.pitch_in / prop.D_in <= 0.85,
        "io_published": not any(e.startswith("io_a") for e in mot.est),
    }
    return {
        "motor": mot.name, "prop": prop.name, "motor_mass_g": mot.mass_g, "kv": mot.kv,
        "rm_line_line_ohm": mot.rm_ll, "rm_basis": mot.rm_basis, "motor_estimates": mot.est,
        "prop_rpm_limit": round(prop.rpm_max),
        "auw_design_kg": round(mD, 3), "auw_max_kg": round(mM, 3),
        "hover_2p6": pick(hD), "hover_3p0": pick(hM),
        "tmax_static_soc20": pick(tl), "tmax_static_soc90": pick(th),
        "tw_per_motor_soc20": round(tw, 3),
        "control_margin_pct_at_3kg": round((tw - 1) * 100, 1),
        "vmax_burst_ms": round(vb, 2), "vmax_sustained_ms": round(vs, 2),
        "at_vmax_sustained": pick(ops) if ops else None,
        "vmax_burst_cd0_033_ms": round(vbc, 2), "vmax_sustained_cd0_033_ms": round(vsc, 2),
        "at_vmax_sustained_cd0_033": pick(opsc) if opsc else None,
        "dash_36ms": pick(dash), "dash_36ms_cd0_033": pick(dash_c),
        "cruise": cr,
        "best_range": {"V": round(vr, 2), **(pick(opr) or {}), "Wh_per_km": round(opr["P_bat"] / vr / 3.6, 2) if opr else None},
        "best_endurance": {"V": round(ve, 2), **(pick(ope) or {})},
        "range_proxy_km_6s2p": round(range_km, 2),
        "gates": gates, "feasible": all(gates.values()),
    }


def rear_eval(mot, prop):
    r_mm = prop.D_in * 25.4 / 2
    clear = REAR_X - r_mm - WING_TE_X
    hD = hover(prop, mot, M_DESIGN, BAT_D, pm.DOWNLOAD_REAR)
    hM = hover(prop, mot, M_MAX, BAT_M, pm.DOWNLOAD_REAR)
    tl = tmax_static(prop, mot, BAT_M, 0.2)
    need = M_MAX * G / 3 * pm.DOWNLOAD_REAR
    tw = tl["thrust_N"] / need
    gates = {
        "rated_6s": mot.rated_6s and not mot.unverified,
        "tw_1p7": tw >= 1.7,
        "te_clearance_ge_20mm": clear >= 20.0,
        "hover_current_le_60pct": bool(hM) and hM["I_motor"] <= 0.6 * mot.i_max,
        "io_published": not any(e.startswith("io_a") for e in mot.est),
    }
    score = (hD["P_bat"] + 0.4 * mot.mass_g) if hD else 1e9
    return {
        "motor": mot.name, "prop": prop.name, "motor_mass_g": mot.mass_g, "kv": mot.kv,
        "prop_radius_mm": round(r_mm, 1), "te_clearance_mm": round(clear, 1),
        "hover_2p6": pick(hD), "hover_3p0": pick(hM), "tmax_static_soc20": pick(tl),
        "tw_per_motor_soc20": round(tw, 3), "fom_hover_2p6": round(prop.fom(hD["rpm"]), 3) if hD else None,
        "score_W_equiv": round(score, 1), "gates": gates, "feasible": all(gates.values()),
    }


def tw_at_current_cap(fp, fm, rp, rm, bat, soc, mass, i_cap):
    """All three motors at the same fraction f of their max static thrust, f chosen so pack current = i_cap."""
    of = pm.op_full_throttle(fp, fm, 0.0, bat, soc, 3, P_AVIONICS)
    orr = pm.op_full_throttle(rp, rm, 0.0, bat, soc, 3, P_AVIONICS)

    def state(f):
        a = pm.op_for_thrust(fp, fm, f * of["thrust_N"], 0, bat, soc, 3, P_AVIONICS)
        b = pm.op_for_thrust(rp, rm, f * orr["thrust_N"], 0, bat, soc, 3, P_AVIONICS)
        p = 2 * a["P_esc_in"] + b["P_esc_in"] + P_AVIONICS
        v, i = bat.terminal(p, soc)
        return a, b, v, i
    f = 1.0
    if not (state(1.0)[3] <= i_cap):
        f = brentq(lambda f: (lambda s: (s[3] if s[3] == s[3] else 1e4) - i_cap)(state(f)), 0.2, 1.0, xtol=1e-3)
    a, b, v, i = state(f)
    T = 2 * a["thrust_N"] + b["thrust_N"]
    W = mass * G
    # control-limited: the weakest corner sets usable T/W (each motor's share is W/3 x download)
    tw_corner = min(a["thrust_N"] / (W / 3 * pm.DOWNLOAD_FRONT), b["thrust_N"] / (W / 3 * pm.DOWNLOAD_REAR))
    return {"I_cap_A": round(i_cap, 0), "frac_of_max_thrust": round(f, 3), "total_thrust_g": round(T / G * 1000),
            "tw_total": round(T / W, 2), "tw_weakest_corner": round(tw_corner, 2), "V_bat": round(v, 2),
            "V_cell_loaded": round(v / bat.S, 3), "front_I_motor": round(a["I_motor"], 1), "rear_I_motor": round(b["I_motor"], 1)}


def esc_rating(i_peak):
    for r in (30, 35, 40, 45, 50, 55, 60, 65, 70, 80):
        if r >= 1.2 * i_peak:
            return r
    return 100


def main():
    motors = pm.load_motors()
    front, rear = [], []
    for mot in motors.values():
        for pn in FRONT_PROPS:
            try:
                front.append(front_eval(mot, pm.load_prop(pn)))
            except Exception as ex:  # noqa: BLE001
                front.append({"motor": mot.name, "prop": pn, "error": str(ex), "feasible": False})
        for pn in REAR_PROPS:
            try:
                rear.append(rear_eval(mot, pm.load_prop(pn)))
            except Exception as ex:  # noqa: BLE001
                rear.append({"motor": mot.name, "prop": pn, "error": str(ex), "feasible": False})
    front.sort(key=lambda r: (not r["feasible"], -r.get("range_proxy_km_6s2p", 0)))
    rear.sort(key=lambda r: (not r["feasible"], r.get("score_W_equiv", 1e9)))

    # selection rule: among feasible front combos within 2 % of the best range proxy, take the one with
    # the most static thrust margin (robust hover/control); rear: lowest score, prefer the front motor
    # type if within 3 % (one motor type, shared spares/ESC settings).
    best_rng = front[0]["range_proxy_km_6s2p"]
    near = [r for r in front if r["feasible"] and r["range_proxy_km_6s2p"] >= 0.98 * best_rng]
    fbest = max(near, key=lambda r: r["tw_per_motor_soc20"])
    same = [r for r in rear if r["feasible"] and r["motor"] == fbest["motor"]]
    rbest = rear[0]
    if same and same[0]["score_W_equiv"] <= 1.03 * rear[0]["score_W_equiv"]:
        rbest = same[0]
    fm, fp = motors[fbest["motor"]], pm.load_prop(fbest["prop"])
    rm, rp = motors[rbest["motor"]], pm.load_prop(rbest["prop"])

    # ---------------- recommended-set detail: currents, ESC, battery checks
    budget = {}
    for bk, bat in pm.BATTERIES.items():
        mass0 = EMPTY_KG + bat.mass_g / 1000 + (2 * fm.mass_g + rm.mass_g - 3 * REF_MOTOR_G) / 1000
        mass = mass0
        rows = {}
        for soc in (0.9, 0.2):
            of = pm.op_full_throttle(fp, fm, 0.0, bat, soc, n_motors=3, p_other=P_AVIONICS)
            orr = pm.op_full_throttle(rp, rm, 0.0, bat, soc, n_motors=3, p_other=P_AVIONICS)
            p_all = 2 * of["P_esc_in"] + orr["P_esc_in"] + P_AVIONICS
            vb, ib = bat.terminal(p_all, soc)
            hf = pm.op_for_thrust(fp, fm, mass * G / 3 * pm.DOWNLOAD_FRONT, 0, bat, soc, 3, P_AVIONICS)
            hr = pm.op_for_thrust(rp, rm, mass * G / 3 * pm.DOWNLOAD_REAR, 0, bat, soc, 3, P_AVIONICS)
            ph = 2 * hf["P_esc_in"] + hr["P_esc_in"] + P_AVIONICS
            vh, ih = bat.terminal(ph, soc)
            V_vm, op_vm = vmax(fp, fm, mass, SUSTAIN, bat, soc, cd0=CD0_CONS)
            ivm = op_vm["I_bat"] if op_vm else float("nan")
            # static T/W if the FC limits pack current to the pack's continuous rating (Q_M_BAT_CURR_MAX)
            tw_cap = tw_at_current_cap(fp, fm, rp, rm, bat, soc, mass, min(bat.i_cont, 0.9 * 150))
            tw_cap_m = tw_at_current_cap(fp, fm, rp, rm, bat, soc, mass + MARGIN_KG, min(bat.i_cont, 0.9 * 150))
            rows[f"soc{int(soc*100)}"] = {
                "tw_at_pack_current_cap": tw_cap,
                "tw_at_pack_current_cap_margin60g": tw_cap_m,
                "auw_kg": round(mass, 3),
                "hover": {"I_bat": round(ih, 1), "V_bat": round(vh, 2), "P_bat": round(ph, 0),
                          "front_throttle": round(hf["throttle"], 3), "rear_throttle": round(hr["throttle"], 3),
                          "front_I_motor": round(hf["I_motor"], 1), "rear_I_motor": round(hr["I_motor"], 1)},
                "full_hover_throttle": {"I_bat": round(ib, 1), "V_bat": round(vb, 2), "P_bat": round(p_all, 0),
                                        "front_I_motor": round(of["I_motor"], 1), "front_limit": of["limit"],
                                        "rear_I_motor": round(orr["I_motor"], 1), "rear_limit": orr["limit"],
                                        "front_I_esc_in": round(of["I_esc_in"], 1),
                                        "V_cell_loaded": round(vb / bat.S, 3)},
                "vmax_sustained": {"V": round(V_vm, 1), "I_bat": round(ivm, 1),
                                   "V_cell_loaded": round(op_vm["V_bat"] / bat.S, 3) if op_vm else None},
                "I_per_cell_full_hover": round(ib / bat.P, 1),
                "cell_limit_A": bat.i_cont / bat.P,
                "ok_cell_current": ib / bat.P <= bat.i_cont / bat.P,
                "ok_loaded_voltage": vb / bat.S >= bat.v_cut_cell,
            }
        budget[bk] = {"label": bat.label, "mass_g": bat.mass_g, "Wh_nom": round(bat.wh_nom, 1),
                      "R_pack_mohm": round(bat.r0 * 1000, 1), "pack_cont_A": bat.i_cont, **rows}
    i_front_peak = max(r["soc90"]["full_hover_throttle"]["front_I_motor"] for r in budget.values())
    i_rear_peak = max(r["soc90"]["full_hover_throttle"]["rear_I_motor"] for r in budget.values())
    i_pack_peak = max(r["soc90"]["full_hover_throttle"]["I_bat"] for r in budget.values())
    wiring = {
        "front_esc_peak_motor_A": i_front_peak, "rear_esc_peak_motor_A": i_rear_peak,
        "front_esc_rating_A": esc_rating(i_front_peak), "rear_esc_rating_A": esc_rating(i_rear_peak),
        "pack_peak_A": i_pack_peak,
        "connector": "XT90 (90 A cont) on the pack" if i_pack_peak > 60 else "XT60 is adequate (60 A cont, ~90 A burst)",
        "main_lead": "10 AWG" if i_pack_peak > 80 else "12 AWG",
        "nacelle_leads": "14 AWG (to each front ESC, ~0.5 m run; 16 AWG only if peak < 30 A)" if i_front_peak > 30 else "16 AWG",
        "note": "Peaks are ~10 s bursts at full hover throttle with a fresh pack; sustained hover current is ~1/4 of that.",
    }

    # pitch comparison with the recommended front motor (10x7 vs 10x8 vs 10x10 and neighbours)
    pitch_cmp = {pn: next((r for r in front if r["motor"] == fm.name and r["prop"] == pn), None)
                 for pn in FRONT_PROPS}
    pitch_cmp = {k: ({"hover_2p6_P_bat": v["hover_2p6"]["P_bat"], "hover_3p0_throttle": v["hover_3p0"]["throttle"],
                      "hover_3p0_I_motor": v["hover_3p0"]["I_motor"], "tw": v["tw_per_motor_soc20"],
                      "vmax_burst": v["vmax_burst_ms"], "vmax_sustained": v["vmax_sustained_ms"],
                      "cruise22_P_bat": v["cruise"]["22"]["P_bat"] if v["cruise"]["22"] else None,
                      "cruise22_eta_prop": v["cruise"]["22"]["eta_prop"] if v["cruise"]["22"] else None,
                      "best_range_V": v["best_range"]["V"], "Wh_per_km": v["best_range"]["Wh_per_km"],
                      "range_proxy_km": v["range_proxy_km_6s2p"], "feasible": v["feasible"], "gates": v["gates"]}
                     if v and "error" not in v else None) for k, v in pitch_cmp.items()}

    # cd0 sensitivity for the pick
    sens = {}
    for cd0 in (None, 0.030, 0.033, 0.035, 0.040):
        vs_, _ = vmax(fp, fm, fbest["auw_design_kg"], SUSTAIN, cd0=cd0)
        vr_, opr_ = best_range(fp, fm, fbest["auw_design_kg"], cd0=cd0)
        sens["out_aero" if cd0 is None else str(cd0)] = {"vmax_sustained": round(vs_, 1), "best_range_V": round(vr_, 1),
                          "P_best_range": round(opr_["P_bat"], 0)}

    geometry = {
        "front_prop_radius_mm": round(fp.D_in * 12.7, 1),
        "front_inner_tip_to_fuselage_mm": round(FRONT_Y - fp.D_in * 12.7 - FUSE_HALF_W, 1),
        "front_disc_aft_extent_in_hover_x_mm": round(FRONT_PIVOT_X + fp.D_in * 12.7, 1),
        "rear_prop_radius_mm": round(rp.D_in * 12.7, 1),
        "rear_te_clearance_mm": round(REAR_X - rp.D_in * 12.7 - WING_TE_X, 1),
        "rear_max_radius_for_20mm_clearance": REAR_X - WING_TE_X - 20,
    }

    out = {
        "_doc": __doc__,
        "assumptions": {
            "avionics_W": P_AVIONICS, "eta_esc": pm.ETA_ESC, "duty_max": pm.DUTY_MAX,
            "rm_model": f"Rm line-to-line x{pm.RM_HOT} (hot copper) + {pm.R_LEADS*1000:.0f} mOhm leads/FETs",
            "io_model": "Io_test * sqrt(rpm / (Kv * V_test))",
            "prop_static_correction": {"Ct": pm.CT_STATIC, "Cp": pm.CP_STATIC, "fade_J": pm.CORR_J_FADE},
            "download": {"front": pm.DOWNLOAD_FRONT, "rear": pm.DOWNLOAD_REAR},
            "drag": pm._load_aero()["source"],
            "drag_conservative_for_vmax_gates": {"CD0": CD0_CONS, "e": pm.E_DEFAULT, "AR": pm.AR},
            "cruise_min_speed": f"{V_MIN_FACTOR} x Vs (Vs from out_aero CLmax_trim)",
            "auw": f"design/mass_cg.py empty {EMPTY_KG*1000:.0f} g (incl. 3x XRotor 2812) + battery + (motor mass - 83 g each); margin case +60 g",
            "rear_prop_stopped": "random angle CdA 0.0013 m^2 (in out_aero.json; added to parabolic cases)",
            "vmax_sustained_current_frac": SUSTAIN,
        },
        "batteries": {k: {"label": b.label, "mass_g": b.mass_g, "Ah": b.ah, "Wh_nom": round(b.wh_nom, 1),
                          "R_pack_mohm": round(b.r0 * 1000, 1), "pack_cont_A": b.i_cont}
                      for k, b in pm.BATTERIES.items()},
        "recommended": {
            "front": {"motor": fbest["motor"], "prop": "APC " + fbest["prop"] + "E", "detail": fbest},
            "rear": {"motor": rbest["motor"], "prop": "APC " + rbest["prop"] + "E", "detail": rbest},
            "selection_rule": "front: feasible combos within 2 % of best range proxy -> max T/W; rear: best score, same motor type as front if within 3 %",
            "esc_and_wiring": wiring, "geometry": geometry, "cd0_sensitivity": sens,
        },
        "current_budget": budget,
        "pitch_comparison_front_motor": {"motor": fm.name, "props": pitch_cmp},
        "front_ranking": [{k: r.get(k) for k in ("motor", "prop", "feasible", "range_proxy_km_6s2p",
                                                  "vmax_sustained_ms", "vmax_sustained_cd0_033_ms", "tw_per_motor_soc20", "gates")}
                          for r in front],
        "rear_ranking": [{k: r.get(k) for k in ("motor", "prop", "feasible", "score_W_equiv",
                                                 "tw_per_motor_soc20", "te_clearance_mm", "gates")}
                         for r in rear],
        "front_all": front, "rear_all": rear,
    }
    json.dump(out, open(os.path.join(HERE, "out_propulsion.json"), "w"), indent=1, default=float)
    make_plots(front, rear, motors, fbest, rbest)
    return out


def make_plots(front, rear, motors, fbest, rbest):
    fm = motors[fbest["motor"]]
    mD = fbest["auw_design_kg"]
    Vs = np.arange(10, 46, 1.0)
    # 1. thrust available vs drag: recommended motor with several props
    fig, ax = plt.subplots(1, 2, figsize=(13, 5))
    for pn in ["10x7", "10x8", "10x10", "9x9", "11x8"]:
        p = pm.load_prop(pn)
        T = [2 * pm.op_full_throttle(p, fm, V, BAT_D, 0.5, 2, P_AVIONICS, fm.i_max * SUSTAIN)["thrust_N"] for V in Vs]
        ax[0].plot(Vs, T, label=f"2x {pn}E")
    for cd0 in (0.030, 0.035):
        ax[0].plot(Vs, [pm.drag(V, mD, cd0=cd0) for V in Vs], "k--" if cd0 == 0.035 else "k:", label=f"drag CD0={cd0}")
    ax[0].plot(Vs, [pm.drag(V, mD) for V in Vs], "k-", lw=2, label="drag (out_aero.json)")
    ax[0].axvline(36, color="r", alpha=0.4)
    ax[0].set(xlabel="V [m/s]", ylabel="N", title=f"Thrust available (80% Imax) vs drag, {fm.name}, {mD:.2f} kg",
              ylim=(0, 40))
    ax[0].legend(fontsize=8); ax[0].grid(alpha=0.3)
    for pn in ["10x7", "10x8", "10x10", "9x9", "11x8"]:
        p = pm.load_prop(pn)
        P, Vv = [], []
        for V in np.arange(14, 34, 1.0):
            op = cruise(p, fm, V, mD)
            if op:
                P.append(op["P_bat"]); Vv.append(V)
        ax[1].plot(Vv, P, label=f"{pn}E")
    ax[1].set(xlabel="V [m/s]", ylabel="battery power [W]", title="Level cruise battery power (incl. 11 W avionics)")
    ax[1].legend(fontsize=8); ax[1].grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(PLOTS, "propulsion_thrust_drag_cruise.png"), dpi=120); plt.close(fig)

    # 2. front trade scatter: hover power vs Vmax
    fig, ax = plt.subplots(figsize=(9, 6))
    for r in front:
        if "error" in r or not r.get("hover_2p6"):
            continue
        c = "tab:green" if r["feasible"] else ("tab:orange" if r["gates"]["rated_6s"] else "0.75")
        ax.scatter(r["hover_2p6"]["P_bat"], r["vmax_sustained_cd0_033_ms"], c=c, s=20)
        if r["feasible"] or (r["motor"] == fm.name):
            ax.annotate(f'{r["motor"].split()[0]} {r["motor"].split()[1]} {r["prop"]}', (r["hover_2p6"]["P_bat"], r["vmax_sustained_cd0_033_ms"]), fontsize=6)
    ax.axhline(36, color="r", alpha=0.4)
    ax.set(xlabel="hover battery power at 2.6 kg [W] (3 motors, front-motor model)", ylabel="Vmax sustained, CD0=0.033 [m/s]",
           title="Front motor x prop: hover cost vs top speed (green = all gates pass)")
    ax.grid(alpha=0.3); fig.tight_layout(); fig.savefig(os.path.join(PLOTS, "propulsion_front_trade.png"), dpi=120); plt.close(fig)

    # 3. rear options
    fig, ax = plt.subplots(figsize=(9, 5))
    rr = [r for r in rear if r.get("hover_2p6") and r["gates"]["rated_6s"]]
    lab = [f'{r["motor"]}\n{r["prop"]}' for r in rr]
    ax.bar(range(len(rr)), [r["hover_2p6"]["P_bat"] / 3 for r in rr],
           color=["tab:green" if r["feasible"] else "tab:orange" for r in rr])
    ax.set_xticks(range(len(rr))); ax.set_xticklabels(lab, rotation=90, fontsize=6)
    ax.set(ylabel="rear hover power ~ P_bat/3 [W] at 2.6 kg", title="Rear lift options (6S-rated motors; green = feasible)")
    fig.tight_layout(); fig.savefig(os.path.join(PLOTS, "propulsion_rear_trade.png"), dpi=120); plt.close(fig)


if __name__ == "__main__":
    o = main()
    r = o["recommended"]
    print("front:", r["front"]["motor"], r["front"]["prop"], "rear:", r["rear"]["motor"], r["rear"]["prop"])
    print(json.dumps(o["front_ranking"][:12], indent=0, default=str)[:3000])
    print(json.dumps(o["rear_ranking"][:10], indent=0, default=str)[:2000])
