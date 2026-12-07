"""
Time-stepped mission simulation for the tilt-tricopter VTOL with the recommended propulsion set
(read from out_propulsion.json; run propulsion_trade.py first).

    python3 analysis/mission_sim.py      -> analysis/out_mission.json, analysis/plots/mission_*.png

Mission (out-and-back, still air, sea-level ISA):
    1  takeoff hover 30 s (all three motors, hover thrust x1.05 for manoeuvring/climb to ~10 m)
    2  transition 8 s: 0 -> V_tr = 1.3 Vs; wing lift ~ (V/V_tr)^2, rotors carry the rest with induced power
       reduced by forward flow (momentum theory, v_i/v_h from the Glauert relation), front pair also
       accelerates the aircraft and overcomes drag (eta_prop x eta_motor from the cruise model)
    3  climb to 120 m at 3 m/s at the cruise speed (T = D + W sin(gamma))
    4  cruise out at best-range speed (min P_bat/V, V >= 1.3 Vs), time t_out (solved)
    5  dash 36 m/s for 60 s (continuing outbound)
    6  cruise back at best-range speed over the whole outbound ground distance
    7  descend 120 m at 2 m/s at cruise speed (T = D - W sin(gamma), >= 0)
    8  back-transition 8 s (V_tr -> 0, rotor lift ramps in, no acceleration power)
    9  hover landing 45 s
    Reserve: 20 % of rated capacity (SoC >= 0.20 at touchdown). t_out solved so SoC_end = 0.20.
    Avionics 11 W always (FC+GPS+RX 2.5 W, Walksnail VTX 7 W @ 500 mW, servos ~1.5 W avg).
    Battery: OCV(SoC) and R(SoC) from propulsion_model; current = P / V_terminal each 0.5 s step.
    A 22 m/s cruise variant is also run (more realistic for wind / FPV), plus pure loiter endurance.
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
from propulsion_trade import P_AVIONICS, MOTOR_BUDGET_G, V_MIN_FACTOR, CD0_CONS

HERE = os.path.dirname(os.path.abspath(__file__))
PLOTS = os.path.join(HERE, "plots")
G, RHO = pm.G, pm.RHO
DT = 0.5
import sys
sys.path.insert(0, os.path.join(HERE, "..", "design"))
import mass_cg  # noqa: E402
EMPTY_KG = mass_cg.cg(mass_cg.ITEMS)[0] / 1000.0   # itemised empty mass (incl. 3x XRotor 2812, props, ESCs, wiring)
MARGIN_KG = 0.060                                   # wiring-margin sensitivity case
ALT = 120.0
CLIMB_RATE, SINK_RATE = 3.0, 2.0
T_HOVER_TO, T_TRANS, T_BTRANS, T_HOVER_LAND = 30.0, 8.0, 8.0, 45.0
DASH_V, DASH_T = 36.0, 60.0
RESERVE = 0.20
MODES = {
    "aero": {},                                                   # out_aero.json polar
    "conservative": {"cd0": None, "e": None},                     # filled below with CD0_CONS
    "pessimistic": {"cd0": 0.040, "e": 0.70, "fwd_factor": 1.15}, # dirty airframe + 15 % worse prop/install
}
MODES["conservative"] = {"cd0": CD0_CONS, "e": pm.E_DEFAULT}
BATS = ["liion_6s2p_p45b", "liion_6s2p_p50b", "liion_6s3p_p45b", "liion_6s3p_p50b", "lipo_6s_5000", "lipo_6s_8000"]


class Aircraft:
    def __init__(self, fm, fp, rm, rp, bat, cd0=None, e=None, fwd_factor=1.0, extra_kg=0.0):
        self.fm, self.fp, self.rm, self.rp, self.bat = fm, fp, rm, rp, bat
        self.cd0, self.e = cd0, e  # None -> out_aero.json drag table; else parabolic CD0 + CL^2/(pi e 8)
        self.fwd_factor = fwd_factor   # multiplier on forward-flight shaft->battery power (prop/install losses)
        self._cruise_cache = {}
        # mass_cg.py already contains 3x XRotor 2812 (83 g); correct only if another motor is chosen
        self.mass = EMPTY_KG + extra_kg + bat.mass_g / 1000 + (2 * fm.mass_g + rm.mass_g - 3 * 83.0) / 1000
        self.W = self.mass * G
        self.vs = pm.vstall(self.mass)
        self.v_tr = 1.3 * self.vs
        self._hover_cache = {}

    # ---- power models (battery-side W, independent of SoC; SoC only sets V/I) ----
    def hover_power(self, frac=1.0):
        """3 motors sharing frac*W (each W/3 x download)."""
        key = round(frac, 3)
        if key not in self._hover_cache:
            a = pm.op_for_thrust(self.fp, self.fm, frac * self.W / 3 * pm.DOWNLOAD_FRONT, 0, self.bat, 0.5, 3, 0)
            b = pm.op_for_thrust(self.rp, self.rm, frac * self.W / 3 * pm.DOWNLOAD_REAR, 0, self.bat, 0.5, 3, 0)
            self._hover_cache[key] = (2 * a["P_esc_in"] + b["P_esc_in"], a, b)
        return self._hover_cache[key][0]

    def fwd_power(self, V, T_total):
        """two front motors in axial flow making T_total (N); returns battery W (no avionics) and op."""
        T_total = max(T_total, 0.0)
        if T_total < 0.05:
            return 0.0, None          # prop windmilling / idle: treated as zero power
        op = pm.op_for_thrust(self.fp, self.fm, T_total / 2, V, self.bat, 0.5, 2, 0)
        if op is None:
            return float("nan"), None
        return 2 * op["P_esc_in"] * self.fwd_factor, op

    def transition_power(self, V, accel):
        """rotor lift share with forward-flow induced-power reduction + horizontal thrust from the front pair."""
        lift_frac = max(0.0, 1.0 - (V / self.v_tr) ** 2) if V < self.v_tr else 0.0
        P_lift = 0.0
        if lift_frac > 0:
            P_h = self.hover_power(lift_frac)
            # induced velocity ratio in forward flight (Glauert): x^4 + mu^2 x^2 - 1 = 0, mu = V / v_h
            A = math.pi * self.fp.D ** 2 / 4
            vh = math.sqrt(lift_frac * self.W / 3 / (2 * RHO * A))
            mu = V / vh
            x = math.sqrt((-mu**2 + math.sqrt(mu**4 + 4)) / 2)
            # ~75 % of hover power is induced (FOM ~0.55-0.6 + motor losses not scaled): scale only that part
            P_lift = P_h * (0.25 + 0.75 * x)
        D = self.drag(max(V, 3.0)) if V > 3 else 0.0
        if V < self.v_tr:
            D *= 0.5          # wing not fully loaded: induced drag lower
        T_h = self.mass * accel + D
        P_fwd = 0.0
        if T_h > 0:
            # front pair at modest tilt: use the axial model at V (conservative at low V)
            P_fwd, _ = self.fwd_power(max(V, 1.0), T_h)
        return P_lift + P_fwd

    def drag(self, V):
        return pm.drag(V, self.mass, cd0=self.cd0, e=self.e)

    def cruise_power(self, V, climb=0.0):
        key = (round(V, 4), climb)
        if key not in self._cruise_cache:
            sin_g = climb / V
            T = self.drag(V) + self.W * sin_g
            self._cruise_cache[key] = self.fwd_power(V, T)
        return self._cruise_cache[key]

    def best_range_speed(self):
        f = lambda V: (self.cruise_power(V)[0] + P_AVIONICS) / V
        r = minimize_scalar(f, bounds=(V_MIN_FACTOR * self.vs, 32.0), method="bounded", options={"xatol": 0.05})
        return float(r.x)

    def best_endurance_speed(self):
        f = lambda V: self.cruise_power(V)[0]
        r = minimize_scalar(f, bounds=(V_MIN_FACTOR * self.vs, 30.0), method="bounded", options={"xatol": 0.05})
        return float(r.x)


def build_segments(ac, V_cruise, t_out, dash_t=DASH_T):
    """list of (name, duration_s, P_bat_W(t) callable or const, ground speed)."""
    segs = []
    segs.append(("hover_takeoff", T_HOVER_TO, lambda t: ac.hover_power(1.05), 0.0))
    acc = ac.v_tr / T_TRANS
    segs.append(("transition", T_TRANS, lambda t: ac.transition_power(acc * t, acc), lambda t: acc * t))
    # accelerate from V_tr to cruise is folded into the climb
    t_climb = ALT / CLIMB_RATE
    Pc, _ = ac.cruise_power(V_cruise, CLIMB_RATE)
    segs.append(("climb", t_climb, Pc, math.sqrt(V_cruise**2 - CLIMB_RATE**2)))
    Pcr, _ = ac.cruise_power(V_cruise)
    segs.append(("cruise_out", t_out, Pcr, V_cruise))
    Pd, _ = ac.cruise_power(DASH_V)
    if dash_t > 0:
        segs.append(("dash_36ms", dash_t, Pd, DASH_V))
    d_out = 0.5 * ac.v_tr * T_TRANS + t_climb * segs[2][3] + t_out * V_cruise + dash_t * DASH_V
    t_desc = ALT / SINK_RATE
    d_desc = t_desc * math.sqrt(V_cruise**2 - SINK_RATE**2)
    d_back = max(d_out - d_desc - 0.5 * ac.v_tr * T_BTRANS, 0.0)
    segs.append(("cruise_back", d_back / V_cruise, Pcr, V_cruise))
    Pdesc, _ = ac.cruise_power(V_cruise, -SINK_RATE)
    segs.append(("descent", t_desc, Pdesc, math.sqrt(V_cruise**2 - SINK_RATE**2)))
    dec = ac.v_tr / T_BTRANS
    segs.append(("back_transition", T_BTRANS, lambda t: ac.transition_power(max(ac.v_tr - dec * t, 0), 0.0),
                 lambda t: max(ac.v_tr - dec * t, 0)))
    segs.append(("hover_land", T_HOVER_LAND, lambda t: ac.hover_power(1.0), 0.0))
    return segs


def simulate(ac, V_cruise, t_out, record=False, dash_t=DASH_T):
    bat = ac.bat
    soc, t, dist, E = 1.0, 0.0, 0.0, 0.0
    ah_used = 0.0
    log = []
    summary = {}
    v_min_cell, i_max = 9.9, 0.0
    for name, dur, P, gs in build_segments(ac, V_cruise, t_out, dash_t):
        n = max(int(math.ceil(dur / DT)), 1)
        dt = dur / n
        e0, s0 = E, soc
        Pseg = []
        for k in range(n):
            tl = (k + 0.5) * dt
            p = (P(tl) if callable(P) else P) + P_AVIONICS
            v, i = bat.terminal(p, soc)
            if v != v:
                return None
            soc -= i * dt / 3600.0 / bat.ah
            ah_used += i * dt / 3600.0
            E += p * dt / 3600.0
            g = gs(tl) if callable(gs) else gs
            dist += g * dt
            t += dt
            v_min_cell = min(v_min_cell, v / bat.S)
            i_max = max(i_max, i)
            Pseg.append(p)
            if record:
                log.append((t, name, p, v, i, soc, dist))
        summary[name] = {"t_s": round(dur, 1), "P_avg_W": round(float(np.mean(Pseg)), 1),
                         "Wh": round(E - e0, 2), "soc_used": round(s0 - soc, 4)}
    return {"soc_end": soc, "t_total_s": t, "dist_m": dist, "Wh": E, "Ah": ah_used,
            "v_min_cell": v_min_cell, "I_max": i_max, "segments": summary, "log": log}


def solve_mission(ac, V_cruise, dash_t=DASH_T):
    f = lambda t_out: simulate(ac, V_cruise, t_out, dash_t=dash_t)["soc_end"] - RESERVE
    if f(0.0) < 0:
        return 0.0, simulate(ac, V_cruise, 0.0, True, dash_t)
    hi = 600.0
    while f(hi) > 0:
        hi *= 2
    t_out = brentq(f, 0.0, hi, xtol=1.0)
    return t_out, simulate(ac, V_cruise, t_out, True, dash_t)


def main():
    prop_out = json.load(open(os.path.join(HERE, "out_propulsion.json")))
    rec = prop_out["recommended"]
    motors = pm.load_motors()
    fm, rm = motors[rec["front"]["motor"]], motors[rec["rear"]["motor"]]
    fp = pm.load_prop(rec["front"]["detail"]["prop"])
    rp = pm.load_prop(rec["rear"]["detail"]["prop"])
    results = {}
    logs = {}
    for bk, mode, case in [(b, m, c) for c in ("nominal", "margin60g") for m in MODES for b in BATS]:
        bat = pm.BATTERIES[bk]
        ac = Aircraft(fm, fp, rm, rp, bat, extra_kg=MARGIN_KG if case == "margin60g" else 0.0, **MODES[mode])
        tagm = mode if case == "nominal" else f"{mode}_margin60g"
        Vbr = ac.best_range_speed()
        Ve = ac.best_endurance_speed()
        out = {"label": bat.label, "drag_mode": tagm, "battery_mass_g": bat.mass_g, "auw_kg": round(ac.mass, 3),
               "Wh_nom": round(bat.wh_nom, 1), "Vs_ms": round(ac.vs, 2), "V_transition_ms": round(ac.v_tr, 2),
               "hover_P_bat_W": round(ac.hover_power(1.0) + P_AVIONICS, 0),
               "V_best_range_ms": round(Vbr, 2), "V_best_endurance_ms": round(Ve, 2),
               "P_cruise_best_range_W": round(ac.cruise_power(Vbr)[0] + P_AVIONICS, 1),
               "P_cruise_22_W": round(ac.cruise_power(22.0)[0] + P_AVIONICS, 1),
               "P_dash_36_W": round(ac.cruise_power(36.0)[0] + P_AVIONICS, 1)}
        for tag, Vc in (("best_range", Vbr), ("cruise_22ms", 22.0)):
            t_out, sim = solve_mission(ac, Vc)
            out[tag] = {
                "V_cruise_ms": round(Vc, 2), "t_out_cruise_s": round(t_out, 0),
                "endurance_min": round(sim["t_total_s"] / 60, 1), "range_km": round(sim["dist_m"] / 1000, 1),
                "radius_km": round(sim["dist_m"] / 2000, 1),
                "energy_used_Wh": round(sim["Wh"], 1), "soc_end": round(sim["soc_end"], 3),
                "min_loaded_cell_V": round(sim["v_min_cell"], 3), "peak_pack_A": round(sim["I_max"], 1),
                "segments": sim["segments"],
            }
            logs[(bk, tagm, tag)] = sim["log"]
        # pure loiter: same VTOL phases, then loiter at best-endurance speed (no dash)
        t_out, sim = solve_mission(ac, Ve, dash_t=0.0)
        out["loiter_best_endurance"] = {"V_ms": round(Ve, 2), "endurance_min": round(sim["t_total_s"] / 60, 1),
                                        "range_km": round(sim["dist_m"] / 1000, 1)}
        results.setdefault(tagm, {})[bk] = out

    res = {"_doc": __doc__, "propulsion": {"front": f'{fm.name} + APC {fp.name}E', "rear": f'{rm.name} + APC {rp.name}E'},
           "assumptions": {"empty_kg_excl_battery": EMPTY_KG, "mass_source": "design/mass_cg.py ITEMS (imported)",
                           "margin_case_kg": MARGIN_KG,
                           "rear_prop_stopped": "random angle, CdA 0.0013 m^2 (in out_aero.json polar; added explicitly to parabolic cases)",
                           "avionics_W": P_AVIONICS, "reserve_soc": RESERVE, "dt_s": DT, "alt_m": ALT,
                           "climb_rate": CLIMB_RATE, "sink_rate": SINK_RATE, "drag": pm._load_aero()["source"],
                           "battery_masses_g": {k: pm.BATTERIES[k].mass_g for k in BATS},
                           "lipo_note": "6S 5000 ~750 g, 6S 8000 ~1150 g (typical 25-30C packs)",
                           "still_air": True,
                           "drag_modes": {"aero": "out_aero.json trimmed polar (CD ~0.028 at 22 m/s, L/D max 13.6)",
                                          "conservative": f"parabolic CD0={CD0_CONS}, e=0.8, AR=8 (L/D max ~12)",
                                          "pessimistic": "parabolic CD0=0.040, e=0.70 (L/D max ~10.5) and forward-flight electrical power x1.15"}},
           "results": results}
    json.dump(res, open(os.path.join(HERE, "out_mission.json"), "w"), indent=1, default=float)
    plot(results, logs)
    return res


def plot(all_results, logs):
    for mode, results in all_results.items():
        if "margin" not in mode:
            _plot(results, logs, mode)


def _plot(results, logs, mode):
    fig, ax = plt.subplots(2, 1, figsize=(11, 8), sharex=True)
    for bk in BATS:
        lg = logs[(bk, mode, "best_range")]
        t = np.array([r[0] for r in lg]) / 60
        ax[0].plot(t, [r[2] for r in lg], label=results[bk]["label"], lw=1)
        ax[1].plot(t, [r[5] * 100 for r in lg], lw=1)
    ax[0].set(ylabel="battery power [W]", yscale="log", title=f"Mission at best-range speed (20 % reserve), drag: {mode}")
    ax[1].set(ylabel="SoC [%]", xlabel="time [min]")
    ax[1].axhline(20, color="r", alpha=0.5)
    ax[0].legend(fontsize=8); ax[0].grid(alpha=0.3); ax[1].grid(alpha=0.3)
    fig.tight_layout(); fig.savefig(os.path.join(PLOTS, f"mission_timeline_{mode}.png"), dpi=120); plt.close(fig)

    fig, ax = plt.subplots(1, 2, figsize=(12, 4.5))
    labs = [results[b]["label"].replace("Li-ion ", "") for b in BATS]
    x = np.arange(len(BATS))
    for j, (tag, nm) in enumerate((("best_range", "best-range V"), ("cruise_22ms", "22 m/s"))):
        ax[0].bar(x + (j - 0.5) * 0.38, [results[b][tag]["endurance_min"] for b in BATS], 0.38, label=nm)
        ax[1].bar(x + (j - 0.5) * 0.38, [results[b][tag]["range_km"] for b in BATS], 0.38, label=nm)
    for a, yl in zip(ax, ("endurance [min]", "range (out+back) [km]")):
        a.set_xticks(x); a.set_xticklabels(labs, rotation=20, fontsize=8); a.set_ylabel(yl); a.grid(alpha=0.3, axis="y")
        a.legend(fontsize=8)
    fig.suptitle(f"Mission (hover 30+45 s, 2 transitions, climb 120 m, 60 s dash at 36 m/s, 20 % reserve) - drag: {mode}")
    fig.tight_layout(); fig.savefig(os.path.join(PLOTS, f"mission_endurance_range_{mode}.png"), dpi=120); plt.close(fig)


if __name__ == "__main__":
    r = main()
    for bk, v in [(k, v) for m in r["results"].values() for k, v in m.items()]:
        print(f'{v["drag_mode"][:4]} {v["label"]:22s} AUW {v["auw_kg"]:.2f} kg  hover {v["hover_P_bat_W"]:.0f} W  Vbr {v["V_best_range_ms"]:.1f} '
              f'P {v["P_cruise_best_range_W"]:.0f} W | best-range: {v["best_range"]["endurance_min"]:.1f} min '
              f'{v["best_range"]["range_km"]:.1f} km | 22 m/s: {v["cruise_22ms"]["endurance_min"]:.1f} min '
              f'{v["cruise_22ms"]["range_km"]:.1f} km | loiter {v["loiter_best_endurance"]["endurance_min"]:.1f} min '
              f'| Vmin cell {v["best_range"]["min_loaded_cell_V"]:.2f} peak {v["best_range"]["peak_pack_A"]:.0f} A')
