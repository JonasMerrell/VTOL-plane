"""
Operational limits for the recommended set, appended to out_propulsion.json["limits"]
(run after propulsion_trade.py).

    python3 analysis/propulsion_limits.py

(b) Fixed-wing THR_MAX that caps level-flight speed at 40 / 45 m/s with a full pack (SoC 100 %).
    Both front motors at the same ESC duty; ArduPilot tiltrotor forward flight drives the tilt motors via
    output_motor_mask (actuator = throttle, linear over the PWM range, no Q_M_THST_EXPO), so THR_MAX % is
    taken as ESC duty. Use the LOWEST-drag model (out_aero.json polar) for the cap; the CD0 0.033 value
    is shown for reference. THR_MAX does not limit dive speed: also set ARSPD_FBW_MAX / AIRSPEED_MAX.
(c) Q_M_BAT_CURR_MAX check: static thrust of the weakest corner vs its hover share at SoC 20 % with
    the pack current capped, nominal and +60 g.
"""
from __future__ import annotations

import json
import math
import os

from scipy.optimize import brentq

import propulsion_model as pm
from propulsion_trade import EMPTY_KG, MARGIN_KG, P_AVIONICS, CD0_CONS, tw_at_current_cap

HERE = os.path.dirname(os.path.abspath(__file__))


def thrust_at_duty(prop, mot, V, bat, soc, duty, n_motors=2):
    Vb = bat.ocv(soc)
    for _ in range(40):
        Vm = duty * Vb
        f = lambda r: mot.electrical(r, prop.perf(r, V)[2])[1] - Vm
        rpm = brentq(f, 1000.0, min(2.0 * Vm * mot.kv, 40000.0), xtol=0.5)
        op = pm._op_dict(prop, mot, rpm, V, bat, soc, n_motors, P_AVIONICS)
        if op["V_bat"] != op["V_bat"]:
            raise RuntimeError(f"battery cannot supply duty {duty:.3f} at {V} m/s")
        if abs(op["V_bat"] - Vb) < 0.005:
            break
        Vb = 0.5 * (Vb + op["V_bat"])
    return op


def thr_max_for(prop, mot, bat, mass, V, cd0=None):
    D = pm.drag(V, mass, cd0=cd0)
    def g(d):
        try:
            return 2 * thrust_at_duty(prop, mot, V, bat, 1.0, d)["thrust_N"] - D
        except (RuntimeError, ValueError):
            return 1e3     # beyond what the pack can supply: certainly faster than V
    d = brentq(g, 0.40, pm.DUTY_MAX, xtol=1e-4)
    op = thrust_at_duty(prop, mot, V, bat, 1.0, d)
    return {"THR_MAX_pct": round(100 * d, 1), "rpm": round(op["rpm"]), "I_motor": round(op["I_motor"], 1),
            "P_bat_W": round(op["P_bat"]), "I_bat": round(op["I_bat"], 1),
            "rpm_vs_prop_limit": f'{op["rpm"]:.0f}/{prop.rpm_max:.0f}'}


def main():
    path = os.path.join(HERE, "out_propulsion.json")
    out = json.load(open(path))
    rec = out["recommended"]
    motors = pm.load_motors()
    fm, rm = motors[rec["front"]["motor"]], motors[rec["rear"]["motor"]]
    fp, rp = pm.load_prop(rec["front"]["detail"]["prop"]), pm.load_prop(rec["rear"]["detail"]["prop"])
    lim = {"_doc": __doc__, "empty_kg": EMPTY_KG, "thr_max": {}, "current_cap_check": {}}
    for bk in ("liion_6s2p_p45b", "liion_6s2p_p50b", "lipo_6s_5000", "lipo_6s_8000"):
        bat = pm.BATTERIES[bk]
        m = EMPTY_KG + bat.mass_g / 1000
        lim["thr_max"][bk] = {"label": bat.label, "auw_kg": round(m, 3)}
        for V in (40.0, 45.0):
            lim["thr_max"][bk][f"{V:.0f}ms"] = {
                "aero_polar (use this)": thr_max_for(fp, fm, bat, m, V),
                "cd0_0.033 (reference)": thr_max_for(fp, fm, bat, m, V, cd0=CD0_CONS)}
    for bk, bat in pm.BATTERIES.items():
        cap = min(bat.i_cont, 135.0)
        r = {"label": bat.label, "Q_M_BAT_CURR_MAX": cap}
        for tag, extra in (("nominal", 0.0), ("margin60g", MARGIN_KG)):
            m = EMPTY_KG + extra + bat.mass_g / 1000
            t = tw_at_current_cap(fp, fm, rp, rm, bat, 0.2, m, cap)
            r[tag] = {"auw_kg": round(m, 3), **t, "ok_1p7": t["tw_weakest_corner"] >= 1.7}
        lim["current_cap_check"][bk] = r
    out["limits"] = lim
    json.dump(out, open(path, "w"), indent=1, default=float)
    return lim


if __name__ == "__main__":
    lim = main()
    for bk, v in lim["thr_max"].items():
        print(v["label"], v["auw_kg"], {k: (x["aero_polar (use this)"]["THR_MAX_pct"], x["cd0_0.033 (reference)"]["THR_MAX_pct"],
                                             x["aero_polar (use this)"]["rpm_vs_prop_limit"]) for k, x in v.items() if k.endswith("ms")})
    for bk, v in lim["current_cap_check"].items():
        print(v["label"], v["Q_M_BAT_CURR_MAX"], {t: (v[t]["auw_kg"], v[t]["tw_weakest_corner"], v[t]["tw_total"], v[t]["V_cell_loaded"]) for t in ("nominal", "margin60g")})
