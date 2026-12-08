"""Run every analysis / scenario, write sim/plots/*.png and sim/out_sim.json.

    python3 sim/run_all.py            (~5-8 min on 8 cores)
"""
from __future__ import annotations

import json
import os
import sys
import time
from multiprocessing import Pool

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from vtol_model import D2R, G, Config, Vehicle  # noqa: E402
from controller import Controller, Sim  # noqa: E402
import hover_analysis as ha  # noqa: E402

PLOTS = os.path.join(HERE, "plots")
os.makedirs(PLOTS, exist_ok=True)
C1, C2, C3, C4, C5 = "#2a78d6", "#eb6834", "#1baf7a", "#eda100", "#e87ba4"
INK, MUTED = "#222222", "#8a8a8a"
plt.rcParams.update({"axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.6, "axes.edgecolor": MUTED,
                     "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 1.6,
                     "font.size": 9, "axes.titlesize": 10, "legend.frameon": False})
KGCM = 1 / 0.0980665  # N m -> kg cm

# Chosen / recommended values (the sweep below justifies them)
REC = dict(Q_TILT_MAX=50.0, Q_TILT_RATE_DN=50.0, Q_TILT_RATE_UP=60.0, Q_TILT_YAW_ANGLE=15.0,
           Q_TRANSITION_MS=3000.0, Q_BACKTRANS_MS=4000.0, ARSPD_FBW_MIN=16.0, AIRSPEED_CRUISE=22.0,
           Q_ASSIST_SPEED=13.0, Q_TRANS_DECEL=2.0, Q_ANGLE_MAX=25.0)


# ------------------------------------------------------------------------------------------------
def gust_field(seed=1, sigma=1.5, tc=1.2, T=60.0, dt=0.02, steady=(0, 0, 0), discrete=()):
    """Band-limited turbulence (first-order filtered white noise, NED) + 1-cos discrete gusts."""
    rng = np.random.default_rng(seed)
    n = int(T / dt) + 2
    a = np.exp(-dt / tc)
    w = np.zeros((n, 3))
    s = sigma * np.array([1.0, 1.0, 0.6])
    for k in range(1, n):
        w[k] = a * w[k - 1] + np.sqrt(1 - a * a) * s * rng.standard_normal(3)
    tt = np.arange(n) * dt
    steady = np.array(steady, float)

    def f(t):
        i = min(int(t / dt), n - 2)
        fr = t / dt - i
        out = steady * min(1.0, t / 3.0) + w[i] * (1 - fr) + w[i + 1] * fr
        for t0, dur, vec in discrete:
            if t0 <= t <= t0 + dur:
                out = out + np.array(vec) * 0.5 * (1 - np.cos(2 * np.pi * (t - t0) / dur))
        return out
    return f


def metrics(L, t0=0.0, alt0=None):
    m = L["t"] >= t0
    alt = -L["pos"][:, 2]
    alt0 = alt[np.searchsorted(L["t"], t0)] if alt0 is None else alt0
    eu = np.degrees(L["euler"])
    st = np.abs(L["servo_torque"][m]).max()
    return dict(
        alt_loss_m=float(max(0.0, alt0 - alt[m].min())), alt_gain_m=float(max(0.0, alt[m].max() - alt0)),
        pitch_max_deg=float(eu[m, 1].max()), pitch_min_deg=float(eu[m, 1].min()),
        roll_absmax_deg=float(np.abs(eu[m, 0]).max()),
        I_batt_peak_A=float(L["I_batt"][m].max()), I_motor_peak_A=L["I_motor"][m].max(0).round(1).tolist(),
        T_peak_N=L["T"][m].max(0).round(2).tolist(), duty_peak=L["duty"][m].max(0).round(3).tolist(),
        rear_saturated=bool(L["n_sat"][m][:, 2].any() or (L["duty"][m][:, 2] > 0.97).any()),
        front_saturated=bool(L["n_sat"][m][:, :2].any()),
        servo_torque_peak_Nm=float(st), servo_torque_peak_kgcm=float(st * KGCM),
        alpha_max_deg=float(np.degrees(L["alpha"][m][L["airspeed"][m] > 6].max())) if (L["airspeed"][m] > 6).any() else 0.0,
        yaw_tilt_peak_deg=float(np.abs(L["delta"][m]).max()))


def downsample(L, every=2):
    keys = ("t", "pos", "euler", "airspeed", "tilt", "T", "I_batt", "I_motor", "servo_torque", "alpha", "vel_ned",
            "duty", "assist", "surf", "delta", "blown_dL")
    return {k: L[k][::every] for k in keys}


# ------------------------------------------------------------------------------------------------
def job_transition(args):
    tilt_max, rate_dn, mass, extra = args
    ap = dict(REC, Q_TILT_MAX=tilt_max, Q_TILT_RATE_DN=rate_dn, **(extra or {}))
    cfg = Config(mass=mass, **(extra.get("_cfg", {}) if extra else {}))
    ap.pop("_cfg", None)
    v = Vehicle(cfg)
    c = Controller(v, ap)
    s = Sim(v, c)
    s.init_hover(alt=30.0)
    t_sw = 2.0
    L = s.run(22.0, [(t_sw, lambda S, t: S.c.set_mode("TRANS", t))])
    mt = metrics(L, t_sw)
    modes = L["mode"]
    i_fbw = next((i for i, md in enumerate(modes) if "timer" in md), None)
    i_fw = next((i for i, md in enumerate(modes) if md.startswith("FW")), None)
    mt["t_to_fbw_min_s"] = float(L["t"][i_fbw] - t_sw) if i_fbw is not None else None
    mt["t_transition_s"] = float(L["t"][i_fw] - t_sw) if i_fw is not None else None
    mt["airspeed_peak"] = float(L["airspeed"].max())
    mt["airspeed_end"] = float(L["airspeed"][-1])
    # energy used during transition
    k = (L["t"] >= t_sw) & (L["t"] <= (L["t"][i_fw] if i_fw is not None else 22))
    mt["energy_Wh"] = float(np.trapezoid(L["I_batt"][k] * L.get("Vbat", np.full(len(L["t"]), 22.0))[k], L["t"][k]) / 3600)
    return dict(tilt_max=tilt_max, rate_dn=rate_dn, mass=mass, metrics=mt, log=downsample(L))


def job_back(args):
    rate_up, wind, mass, extra = args
    ap = dict(REC, Q_TILT_RATE_UP=rate_up, **(extra or {}))
    cfg = Config(mass=mass, **(ap.pop("_cfg", {})))
    v = Vehicle(cfg)
    c = Controller(v, ap)
    s = Sim(v, c)
    s.init_fw(25.0, alt=50.0)
    c.V_t = 25.0
    s.wind_fn = lambda t: np.array([wind, 0.0, 0.0])   # +x NED = tailwind (aircraft flies north)
    t_sw = 4.0
    L = s.run(26.0, [(t_sw, lambda S, t: S.c.set_mode("QHOVER", t))])
    mt = metrics(L, t_sw)
    gs = np.linalg.norm(L["vel_ned"][:, :2], axis=1)
    k = np.where((L["t"] > t_sw) & (gs < 0.5))[0]
    mt["t_to_stop_s"] = float(L["t"][k[0]] - t_sw) if len(k) else None
    i0 = np.searchsorted(L["t"], t_sw)
    mt["stop_distance_m"] = float(L["pos"][k[0], 0] - L["pos"][i0, 0]) if len(k) else None
    return dict(rate_up=rate_up, wind=wind, mass=mass, metrics=mt, log=downsample(L))


def job_hover_gust(args):
    mass, extra = args
    cfg = Config(mass=mass, **((extra or {}).get("_cfg", {})))
    v = Vehicle(cfg)
    c = Controller(v, REC)
    s = Sim(v, c)
    s.init_hover(alt=0.3)
    c.alt_t = 10.0
    s.wind_fn = gust_field(seed=3, sigma=1.5, steady=(0, 3.0, 0),
                           discrete=[(14.0, 2.0, (0, 5.0, 0)), (20.0, 2.0, (5.0, 0, 0)), (25.0, 1.5, (0, 0, -3.0))])
    L = s.run(32.0)
    mt = metrics(L, 8.0)
    m = L["t"] >= 8
    mt["pos_err_max_m"] = float(np.linalg.norm(L["pos"][m][:, :2], axis=1).max())
    mt["alt_err_max_m"] = float(np.abs(-L["pos"][m][:, 2] - 10.0).max())
    mt["climb_I_batt_peak_A"] = float(L["I_batt"][L["t"] < 8].max())
    mt["hover_I_batt_mean_A"] = float(L["I_batt"][m].mean())
    return dict(mass=mass, metrics=mt, log=downsample(L))


def job_crosswind(args):
    mass, wind_dir_deg, speed, yaw_angle, wvane = args
    wd = np.radians(wind_dir_deg)  # direction the wind blows TOWARDS, relative to the nose
    w = speed * np.array([np.cos(wd), np.sin(wd), 0.0])
    T_end = 45.0 if wvane > 0 else 12.0
    v, L = ha.closed_loop_hover(mass=mass, wind=w, T_end=T_end, yaw_angle=yaw_angle, wvane=wvane)
    t_ss = T_end - 4.0
    r = ha.summarize_steady(L, t_ss)
    r["Q_WVANE_GAIN"] = wvane
    r["heading_end_deg"] = float(np.degrees(L["euler"][-1, 2]))
    r["servo_torque_peak_kgcm"] = float(np.abs(L["servo_torque"]).max() * KGCM)
    r["Q_TILT_YAW_ANGLE"] = yaw_angle
    r["yaw_range_used_pct"] = 100 * float(np.abs(L["delta"][L["t"] >= t_ss]).max()) / yaw_angle
    return dict(mass=mass, dir=wind_dir_deg, speed=speed, res=r)


def job_cruise(args):
    V, mass, v_cell = args
    v = Vehicle(Config(mass=mass, v_cell=v_cell))
    c = Controller(v, REC)
    s = Sim(v, c)
    s.init_fw(V, alt=100.0, alpha=0.0)
    c.V_t = V
    L = s.run(25.0)
    m = L["t"] > 18
    mean = lambda a: a[m].mean(0)
    Vax = V
    n = mean(L["n"])[0] if "n" in L else 0
    eu = np.degrees(mean(L["euler"]))
    res = dict(V=V, mass=mass, v_cell=v_cell, airspeed=float(mean(L["airspeed"])), alpha_deg=float(np.degrees(mean(L["alpha"]))),
               pitch_deg=float(eu[1]), elevator_deg=float(np.degrees(mean(L["surf"])[1])),
               thrust_per_motor_N=float(mean(L["T"])[0]), rpm=float(n * 60), J=float(V / max(n * v.D, 1e-6)),
               I_motor_A=float(mean(L["I_motor"])[0]), I_batt_A=float(mean(L["I_batt"])),
               P_batt_W=float(mean(L["I_batt"]) * mean(L["Vbat"])), duty=float(mean(L["duty"])[0]),
               alt_drift_m=float(-L["pos"][-1, 2] - 100.0),
               nmax_rpm_at_V=float(v.n_max(V, 22.0) * 60), servo_torque_kgcm=float(np.abs(mean(L["servo_torque"])).max() * KGCM))
    # thrust available at V (full throttle)
    nm = v.n_max(V, 6 * 3.6)
    ct, _ = v.prop.coeffs(V / (nm * v.D), nm * 60)
    res["T_avail_per_motor_N"] = float(ct * 1.225 * nm * nm * v.D ** 4)
    return dict(res=res, log=downsample(L))


def job_motor_out(args):
    mass, idx = args
    r = ha.motor_out(mass=mass, idx=idx)
    r.pop("log")
    return r


def job_servo_geom(args):
    e_mm, rcg_mm, mass = args
    cfg = dict(e_thrust_mm=e_mm, r_podcg_ax_mm=rcg_mm)
    out = {}
    r = job_transition((REC["Q_TILT_MAX"], REC["Q_TILT_RATE_DN"], mass, {"_cfg": cfg}))
    out["transition"] = r["metrics"]["servo_torque_peak_kgcm"]
    lt = r["log"]
    r = job_back((REC["Q_TILT_RATE_UP"], 6.0, mass, {"_cfg": cfg}))
    out["back_tailwind"] = r["metrics"]["servo_torque_peak_kgcm"]
    lb = r["log"]
    r = job_hover_gust((mass, {"_cfg": cfg}))
    out["hover_gust"] = r["metrics"]["servo_torque_peak_kgcm"]
    lg = r["log"]
    v = Vehicle(Config(mass=mass, **cfg))
    out["hover_static_kgcm"] = float(abs(ha.hover_trim(v)["T_front"] * v.e) * KGCM)
    return dict(e_mm=e_mm, rcg_mm=rcg_mm, mass=mass, peaks=out, logs=dict(trans=lt, back=lb, gust=lg))


# ------------------------------------------------------------------------------------------------
def main():
    t0 = time.time()
    out = {"_doc": "Flight-dynamics & control study of the tilt-tri VTOL. Generated by sim/run_all.py. "
                   "SI units unless *_kgcm / *_deg. Body FRD about CG x=63 mm (geometry X), z=-15 mm.",
           "assumptions": {}}
    v = Vehicle()
    out["assumptions"] = dict(
        propulsion=v.propulsion_src, motor=v.cfg.motor.__dict__, prop=v.cfg.prop_file, rear_prop=v.cfg.rear_prop_file, rear_motor=v.cfg.rear_motor.__dict__,
        battery="6S Li-ion 3.7 V/cell loaded, R_pack 0.05 ohm", aero=v.aero.src,
        inertia_2p6kg=dict(Ixx=v.I[0, 0], Iyy=v.I[1, 1], Izz=v.I[2, 2], Ixz=-v.I[0, 2]),
        mass_properties=v.mp,
        cg_note=("Mass/CG from design/mass_cg.py (empty 1460 g; battery at the mass_cg mark for CG x=63). "
                 "Dynamics reference CG x=63 (cruise config); with the pods tilted up the CG moves ~+4 mm aft."),
        front_pod=dict(e_thrust_mm=v.cfg.e_thrust_mm, h_axial_mm=v.cfg.h_axial_mm, r_podcg_ax_mm=v.cfg.r_podcg_ax_mm,
                       interpretation="v0.3: thrust line through the pivot, prop plane 76 mm along the axis, "
                                      "motor CG 50 mm; tilt range 0..105 deg; KST X10 via 1.5:1 spur pair (z16/z24)"),
        spins=dict(front_left=v.cfg.spin_L, front_right=v.cfg.spin_R, rear=v.cfg.spin_B,
                   convention="+1 = CCW seen from above in hover (= CW seen from behind in cruise)"),
        stall_speed_ms={m: float(np.sqrt(2 * m * G / (1.225 * v.geom["S"] * 1.2))) for m in (2.6, 3.0)},
        recommended_ap=REC)

    # ---------------- 2. hover controllability ----------------
    hv = ha.run()
    out["hover_authority"] = {k: {kk: vv for kk, vv in a.items()} for k, a in hv.items() if k.startswith("m") and "nominal" in k}
    out["rotation_direction_study"] = hv["rotation_study"]

    jobs_cross = [(m, d, 8.0, 15.0, 0.0) for m in (2.6, 3.0) for d in (0, 90, 180, 270)] + \
        [(m, 270, 8.0, 15.0, g) for m in (2.6, 3.0) for g in (0.1, 0.3)]
    jobs_trans = [(tm, r, 2.6, None) for tm in (50.0, 60.0, 70.0) for r in (40.0, 50.0, 60.0)]
    jobs_trans += [(45.0, 50.0, 2.6, None), (45.0, 50.0, 3.0, None), (50.0, 50.0, 3.0, None), (60.0, 50.0, 3.0, None)]
    jobs_back = [(ru, w, 2.6, None) for ru in (40.0, 60.0, 90.0) for w in (0.0, 6.0)] + [(60.0, 6.0, 3.0, None), (60.0, 0.0, 3.0, None)]
    with Pool(min(os.cpu_count() or 4, 12)) as pool:
        r_cross = pool.map_async(job_crosswind, jobs_cross)
        r_trans = pool.map_async(job_transition, jobs_trans)
        r_back = pool.map_async(job_back, jobs_back)
        r_gust = pool.map_async(job_hover_gust, [(2.6, None), (3.0, None)])
        r_cru = pool.map_async(job_cruise, [(36.0, 2.6, 3.7), (22.0, 2.6, 3.7), (36.0, 3.0, 3.7)] +
                               [(V, 2.6, vc) for V in (36.0, 40.0, 42.0, 45.0) for vc in (4.2, 3.7)])
        r_mo = pool.map_async(job_motor_out, [(2.6, 2), (2.6, 0)])
        r_geo = pool.map_async(job_servo_geom, [(0.0, 50.0, 3.0), (0.0, 50.0, 2.6), (0.0, 0.0, 3.0), (20.0, 50.0, 3.0)])
        cross, trans, back, gust, cru, mo, geo = (r.get() for r in (r_cross, r_trans, r_back, r_gust, r_cru, r_mo, r_geo))
    print(f"sims done in {time.time() - t0:.0f} s")

    out["crosswind_8ms"] = [dict(mass=c["mass"], wind_towards_deg_rel_nose=c["dir"], note="direction the wind blows TOWARDS rel. nose: 90 = from the left (port), 270 = from the right (worst, adds to rear-torque trim)", **c["res"]) for c in cross]
    out["motor_out_hover"] = mo
    out["motor_out_cruise"] = motor_out_cruise(v)
    out["scenario_a_takeoff_hover_gusts"] = [dict(mass=g["mass"], **g["metrics"]) for g in gust]
    out["scenario_b_transition_sweep"] = [dict(Q_TILT_MAX=t["tilt_max"], Q_TILT_RATE_DN=t["rate_dn"], mass=t["mass"],
                                               **t["metrics"]) for t in trans]
    out["scenario_c_back_transition"] = [dict(Q_TILT_RATE_UP=b["rate_up"], tailwind_ms=b["wind"], mass=b["mass"],
                                              **b["metrics"]) for b in back]
    out["scenario_d_cruise"] = [c["res"] for c in cru]
    out["servo_geometry_study"] = [dict(e_thrust_mm=g["e_mm"], pivot_to_podcg_mm=g["rcg_mm"], mass=g["mass"], **g["peaks"])
                                   for g in geo]
    out["servo_sizing"] = servo_sizing(v, geo)
    out["throttle_vs_speed"] = thr_max_study(cru)
    out["rear_torque_cancel"] = {k: dict(Q_rear_Nm=a["trim"]["Q_rear"], delta_tilt_deg=a["trim"]["delta_yaw_trim_deg"],
                                         yaw_range_used_pct=a["yaw_trim_usage_pct"])
                                 for k, a in out["hover_authority"].items()}
    out["recommended_params"] = dict(REC, THR_MAX=out["throttle_vs_speed"]["THR_MAX_recommended"],
                                     AIRSPEED_MAX=40.0, note="tilt range 0..105 mech -> Q_TILT_YAW_ANGLE 15 + weathervane")
    out["runtime_s"] = time.time() - t0

    make_plots(hv, cross, trans, back, gust, cru, geo)
    with open(os.path.join(HERE, "out_sim.json"), "w") as f:
        json.dump(out, f, indent=1, default=_js)
    print(f"total {time.time() - t0:.0f} s")
    return out


RATE_LIMITS_DPS = dict(Q_A_RATE_R_MAX=120.0, Q_A_RATE_P_MAX=120.0, Q_A_RATE_Y_MAX=60.0, FW_YAW_RATE=30.0)


def servo_sizing(v, geo, gear=1.5, eta_gear=0.9, servo_kgcm_7v2=9.0):
    """Pivot torque demand vs KST X10 through the 1.5:1 spur pair on the 7.2 V rail."""
    cap_pivot = servo_kgcm_7v2 * gear * eta_gear
    nmax = v.n_max(0.0, 6 * 4.2, "front")               # fresh pack, full throttle
    h = v.cfg.motor.J_rot * 2 * np.pi * nmax              # prop+bell angular momentum [N m s]
    # servo (pitch) axis sees  (w x h)_y : hover (h vertical) -> roll rate p; cruise (h fwd) -> yaw rate r
    gyro_hover = h * RATE_LIMITS_DPS["Q_A_RATE_R_MAX"] * D2R
    gyro_cruise = h * RATE_LIMITS_DPS["FW_YAW_RATE"] * D2R
    base = [g for g in geo if g["e_mm"] == 0.0 and g["rcg_mm"] == 50.0]
    sim_peak = max(max(g["peaks"].values()) for g in base)
    worst = sim_peak + gyro_hover * KGCM               # sim peak + gyro at the roll-rate limit, in phase
    return dict(
        drive="KST X10 -> z16 pinion / z24 sector on the tilt head (1.5:1), 5 mm shaft in 2x 695", rail_V=7.2,
        servo_kgcm_at_7V2=servo_kgcm_7v2, gear_ratio=gear, gear_efficiency=eta_gear,
        pivot_capacity_kgcm=cap_pivot, pivot_capacity_ideal_kgcm=servo_kgcm_7v2 * gear,
        rate_limits_dps=RATE_LIMITS_DPS, prop_angular_momentum_Nms=h, rpm_max=nmax * 60,
        gyro_pivot_at_Q_A_RATE_R_MAX_kgcm=gyro_hover * KGCM, gyro_pivot_FW_yaw_kgcm=gyro_cruise * KGCM,
        sim_peak_pivot_kgcm=sim_peak, worst_case_pivot_kgcm=worst, margin_worst=cap_pivot / worst,
        hover_holding_pivot_kgcm=max(g["peaks"]["hover_static_kgcm"] for g in base),
        margin_sim_peak=cap_pivot / sim_peak,
        pivot_rate_dps_est=v.cfg.tilt_servo_rate,
        rule="want >= 2x on the worst transient; holding torque ~0 with the thrust line through the pivot")


def thr_max_study(cru):
    rows = [c["res"] for c in cru if c["res"]["mass"] == 2.6 and c["res"]["V"] >= 36]
    tab = {}
    for r in rows:
        tab.setdefault(r["v_cell"], []).append((r["V"], r["duty"], r["I_batt_A"], r["P_batt_W"]))
    out = {f"vcell_{k}": sorted(v) for k, v in tab.items()}
    full = sorted(tab[4.2])
    Vs, du = np.array([x[0] for x in full]), np.array([x[1] for x in full])
    thr42 = float(np.interp(42.0, Vs, du))
    out["duty_at_42ms_full_pack"] = thr42
    out["THR_MAX_recommended"] = int(np.floor(thr42 * 100 / 5) * 5)
    nom = sorted(tab[3.7])
    out["throttle_at_36ms_nominal_pct"] = 100 * float(np.interp(36.0, [x[0] for x in nom], [x[1] for x in nom]))
    out["throttle_at_36ms_full_pack_pct"] = 100 * float(np.interp(36.0, Vs, du))
    out["note"] = ("ArduPlane FW throttle ~ ESC duty (linear). THR_MAX set from the full-pack (4.2 V/cell) duty at 42 m/s "
                   "so level speed cannot exceed V_D=42 m/s; a sagging pack only lowers it. Dives still need "
                   "AIRSPEED_MAX/TECS (pitch-limit) protection.")
    return out


def motor_out_cruise(v):
    """One front motor out at 22 m/s: yaw moment from the other motor vs rudder authority."""
    res = {}
    for V in (16.0, 22.0):
        D = 0.5 * 1.225 * V * V * v.geom["S"] * 0.045
        N = D * v.y_front  # remaining motor must provide all the thrust
        qSb = 0.5 * 1.225 * V * V * v.geom["S"] * v.geom["b"]
        dr = np.degrees(N / (qSb * v.aero.Cn_dr))
        res[f"V{V:.0f}"] = dict(thrust_one_motor_N=D, yaw_moment_Nm=N, rudder_needed_deg=dr)
    return res


def _js(o):
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    if isinstance(o, np.bool_):
        return bool(o)
    return str(o)


# ------------------------------------------------------------------------------------------------
def make_plots(hv, cross, trans, back, gust, cru, geo):
    # hover authority
    fig, axs = plt.subplots(1, 3, figsize=(10, 3.2))
    cases = [k for k in hv if k.startswith("m") and "nominal" in k]
    labels = [k.replace("_nominal_3.7V", "").replace("m", "", 1).replace("_cg", " kg, CG ") for k in cases]
    for ax, axis, col in zip(axs, ("roll", "pitch", "yaw"), (C1, C2, C3)):
        if axis == "yaw":
            vals = [min(abs(x) for x in hv[k]["yaw_max_Nm"]) for k in cases]
            use = [abs(hv[k]["trim"]["N_rear"]) for k in cases]
        else:
            vals = [min(abs(x) for x in hv[k][f"{axis}_max_Nm"]) for k in cases]
            use = [0] * len(cases)
        y = np.arange(len(cases))
        ax.barh(y, vals, color=col, height=0.6, label="authority (weaker direction)")
        if axis == "yaw":
            ax.barh(y, use, color=MUTED, height=0.6, label="used by rear-prop torque")
            ax.legend(loc="lower right", fontsize=7)
        ax.set_yticks(y, labels if axis == "roll" else [""] * len(y))
        ax.set_title(f"{axis} moment at hover thrust [N m]")
    fig.suptitle("Hover control authority (6S, 2812-900Kv @49.6 A, 10x8E front / 12x6E rear, Q_TILT_YAW_ANGLE 15 deg, thrust line through pivot)", fontsize=10)
    fig.tight_layout()
    fig.savefig(os.path.join(PLOTS, "hover_authority.png"), dpi=130)
    plt.close(fig)

    # scenario a
    g = gust[0]["log"]
    fig, axs = plt.subplots(4, 1, figsize=(9, 8), sharex=True)
    axs[0].plot(g["t"], -g["pos"][:, 2], color=C1); axs[0].set_ylabel("altitude [m]")
    axs[1].plot(g["t"], np.degrees(g["euler"][:, 0]), color=C1, label="roll")
    axs[1].plot(g["t"], np.degrees(g["euler"][:, 1]), color=C2, label="pitch"); axs[1].legend(ncol=2); axs[1].set_ylabel("deg")
    for i, (lab, col) in enumerate((("front L", C1), ("front R", C2), ("rear", C3))):
        axs[2].plot(g["t"], g["T"][:, i], color=col, label=lab)
    axs[2].legend(ncol=3); axs[2].set_ylabel("thrust [N]")
    axs[3].plot(g["t"], g["delta"], color=C3); axs[3].set_ylabel("yaw diff. tilt [deg]"); axs[3].set_xlabel("t [s]")
    axs[0].set_title("(a) take-off to 10 m + hover: 3 m/s crosswind, 1.5 m/s turbulence, 5 m/s side / head / 3 m/s vertical gusts (2.6 kg)")
    fig.tight_layout(); fig.savefig(os.path.join(PLOTS, "a_takeoff_hover_gusts.png"), dpi=130); plt.close(fig)

    # transition sweep heatmaps
    tr26 = [t for t in trans if t["mass"] == 2.6 and t["tilt_max"] >= 50]
    tms, rts = sorted({t["tilt_max"] for t in tr26}), sorted({t["rate_dn"] for t in tr26})
    fields = [("t_transition_s", "time to FW [s]"), ("alt_loss_m", "peak alt loss [m]"), ("I_batt_peak_A", "peak battery current [A]"),
              ("servo_torque_peak_kgcm", "peak tilt-servo torque [kg cm]")]
    fig, axs = plt.subplots(1, 4, figsize=(12, 3))
    for ax, (f, lab) in zip(axs, fields):
        Z = np.array([[next(t for t in tr26 if t["tilt_max"] == tm and t["rate_dn"] == r)["metrics"][f] or np.nan for r in rts] for tm in tms])
        im = ax.imshow(Z, cmap="Blues", origin="lower", aspect="auto")
        for i in range(len(tms)):
            for j in range(len(rts)):
                ax.text(j, i, f"{Z[i, j]:.1f}", ha="center", va="center", fontsize=8,
                        color="white" if Z[i, j] > np.nanmean(Z) else INK)
        ax.set_xticks(range(len(rts)), [f"{r:.0f}" for r in rts]); ax.set_yticks(range(len(tms)), [f"{t:.0f}" for t in tms])
        ax.set_xlabel("Q_TILT_RATE_DN [deg/s]"); ax.set_title(lab); ax.grid(False)
    axs[0].set_ylabel("Q_TILT_MAX [deg]")
    fig.suptitle("(b) forward transition sweep, 2.6 kg, hover at 30 m -> 22 m/s", fontsize=10)
    fig.tight_layout(); fig.savefig(os.path.join(PLOTS, "b_transition_sweep.png"), dpi=130); plt.close(fig)

    # transition time history (recommended + extremes)
    sel = [(50.0, 50.0, 2.6, C1), (60.0, 50.0, 2.6, C2), (70.0, 60.0, 2.6, C3), (50.0, 50.0, 3.0, C4)]
    fig, axs = plt.subplots(5, 1, figsize=(9, 10), sharex=True)
    for tm, r, m, col in sel:
        t = next(x for x in trans if x["tilt_max"] == tm and x["rate_dn"] == r and x["mass"] == m)["log"]
        lab = f"TILT_MAX {tm:.0f}, RATE_DN {r:.0f}, {m} kg"
        axs[0].plot(t["t"], -t["pos"][:, 2] - 30, color=col, label=lab)
        axs[1].plot(t["t"], t["airspeed"], color=col)
        axs[2].plot(t["t"], t["tilt"][:, 0], color=col)
        axs[3].plot(t["t"], t["I_batt"], color=col)
        axs[4].plot(t["t"], t["T"][:, 2], color=col)
    axs[0].legend(fontsize=7); axs[0].set_ylabel("alt change [m]"); axs[1].set_ylabel("airspeed [m/s]")
    axs[2].set_ylabel("tilt [deg, 90=up]"); axs[3].set_ylabel("battery I [A]"); axs[4].set_ylabel("rear thrust [N]")
    axs[4].set_xlabel("t [s] (transition starts at 2 s)")
    axs[0].set_title("(b) forward transition time histories")
    fig.tight_layout(); fig.savefig(os.path.join(PLOTS, "b_transition_time.png"), dpi=130); plt.close(fig)

    # back transition
    fig, axs = plt.subplots(5, 1, figsize=(9, 10), sharex=True)
    for (ru, w, m), col in zip(((60.0, 0.0, 2.6), (60.0, 6.0, 2.6), (40.0, 6.0, 2.6), (90.0, 0.0, 2.6), (60.0, 6.0, 3.0)), (C1, C2, C3, C4, C5)):
        b = next(x for x in back if x["rate_up"] == ru and x["wind"] == w and x["mass"] == m)["log"]
        lab = f"RATE_UP {ru:.0f}, tailwind {w:.0f} m/s, {m} kg"
        axs[0].plot(b["t"], -b["pos"][:, 2] - 50, color=col, label=lab)
        axs[1].plot(b["t"], np.linalg.norm(b["vel_ned"][:, :2], axis=1), color=col)
        axs[2].plot(b["t"], np.degrees(b["euler"][:, 1]), color=col)
        axs[3].plot(b["t"], b["tilt"][:, 0], color=col)
        axs[4].plot(b["t"], b["I_batt"], color=col)
    axs[0].legend(fontsize=7); axs[0].set_ylabel("alt change [m]"); axs[1].set_ylabel("ground speed [m/s]")
    axs[2].set_ylabel("pitch [deg]"); axs[3].set_ylabel("tilt [deg]"); axs[4].set_ylabel("battery I [A]")
    axs[4].set_xlabel("t [s] (QHOVER at 4 s from 25 m/s airspeed)")
    axs[0].set_title("(c) back-transition")
    fig.tight_layout(); fig.savefig(os.path.join(PLOTS, "c_back_transition.png"), dpi=130); plt.close(fig)

    # cruise
    c = cru[0]["log"]
    fig, axs = plt.subplots(3, 1, figsize=(8, 6), sharex=True)
    axs[0].plot(c["t"], c["airspeed"], color=C1); axs[0].set_ylabel("airspeed [m/s]")
    axs[1].plot(c["t"], -c["pos"][:, 2] - 100, color=C1); axs[1].set_ylabel("alt change [m]")
    axs[2].plot(c["t"], c["T"][:, 0], color=C1, label="front thrust each [N]"); axs[2].set_ylabel("thrust [N]")
    axs[2].set_xlabel("t [s]"); axs[0].set_title("(d) 36 m/s level flight, tilt 0 deg, 2.6 kg")
    fig.tight_layout(); fig.savefig(os.path.join(PLOTS, "d_cruise_36ms.png"), dpi=130); plt.close(fig)

    # servo torque by geometry
    fig, axs = plt.subplots(1, 3, figsize=(12, 3.4), sharey=True)
    for gg, col in zip(geo, (C1, C2, C3, C4)):
        lab = f"e={gg['e_mm']:.0f} mm, pivot->pod CG {gg['rcg_mm']:.0f} mm, {gg['mass']} kg"
        for ax, key, ttl in zip(axs, ("trans", "back", "gust"), ("forward transition", "back-transition, 6 m/s tailwind", "hover in gusts")):
            lg = gg["logs"][key]
            ax.plot(lg["t"], np.abs(lg["servo_torque"]).max(1) * KGCM, color=col, label=lab, lw=1.2)
            ax.set_title(ttl)
    for ax in axs:
        ax.axhline(16.2, color=INK, lw=0.8, ls="--")
        ax.set_xlabel("t [s]")
    axs[0].text(0.5, 16.6, "pivot capacity: X10 9 kg cm @7.2 V x 1.5:1 x 0.9", fontsize=7, color=INK)
    axs[0].set_ylim(0, 18.5)
    axs[0].set_ylabel("|pivot torque| [kg cm]"); axs[2].legend(fontsize=7)
    fig.tight_layout(); fig.savefig(os.path.join(PLOTS, "servo_torque_geometry.png"), dpi=130); plt.close(fig)


if __name__ == "__main__":
    main()
