"""Hover controllability of the tilt-tri: control allocation, authority, margins, CG shifts,
crosswind, rotation-direction choice, motor-out.  Results -> dict (used by run_all.py)."""
from __future__ import annotations

import numpy as np
from scipy.optimize import linprog

from vtol_model import D2R, G, Config, Vehicle, tdir, tperp, cross
from controller import Controller, Sim


def front_hub(v: Vehicle, i, tau):
    return v.pivot[i] + v.h_ax * tdir(tau) + v.e * tperp(tau)


def effectiveness(v: Vehicle, tau=90.0):
    """Linearised hover control-effectiveness matrix B: [Fz_up, L, M, N] = B @ [T_L, T_R, T_B, delta(rad)]
    at collective tilt tau, about equal hover thrust (delta column evaluated at trim front thrust)."""
    cols = []
    for i in range(2):
        d = tdir(tau)
        h = front_hub(v, i, tau)
        F = d
        Mo = cross(h, F) - v.spins[i] * v.cq_over_ct * d
        cols.append([-F[2], *Mo])
    d = np.array([0, 0, -1.0])
    Mo = cross(v.r_rear, d) - v.spins[2] * v.cq_over_ct_rear * d
    cols.append([1.0, *Mo])
    return np.array(cols).T  # 4x3


def hover_trim(v: Vehicle):
    """Static hover trim: thrusts and differential tilt that cancel the rear-prop torque."""
    W = v.m * G
    B = effectiveness(v)
    # solve Fz=W, L=0, M=0 with T_L=T_R (symmetry) -> unknowns SF, TB
    A = np.array([[B[0, 0] + B[0, 1], B[0, 2]], [B[2, 0] + B[2, 1], B[2, 2]]])
    TF, TB = np.linalg.solve(A, [W, 0.0])
    SF = 2 * TF
    QB = v.cq_over_ct_rear * TB
    # yaw: thrust-vectoring N = -2 y TF sin(delta) (+ small reaction terms); rear reaction = s_B*QB
    N_rear = v.spins[2] * QB
    delta = np.degrees(np.arcsin(N_rear / (2 * v.y_front * TF)))
    return dict(T_front=TF, T_rear=TB, Q_rear=QB, N_rear=N_rear, delta_yaw_trim_deg=delta, W=W,
                share_front_pct=100 * SF / W, share_rear_pct=100 * TB / W)


def t_max_static(v: Vehicle, Vbat, key="front"):
    n = v.n_max(0.0, Vbat, key)
    prop, D, _ = v.pk(key)
    ct, cp = prop.coeffs(0.0, n * 60)
    return ct * 1.225 * n * n * D ** 4, n * 60


def authority(v: Vehicle, Vbat, yaw_angle=15.0):
    tr = hover_trim(v)
    W = tr["W"]
    TmF, rpmF = t_max_static(v, Vbat, "front")
    TmB, rpmB = t_max_static(v, Vbat, "rear")
    Tmin = 0.05 * TmF
    B = effectiveness(v)
    res = {"T_max_front_N": TmF, "T_max_rear_N": TmB, "rpm_max": rpmF, "T_hover_front_N": tr["T_front"],
           "T_hover_rear_N": tr["T_rear"], "thrust_ratio_front": TmF / tr["T_front"],
           "thrust_ratio_rear": TmB / tr["T_rear"], "T_W_total": (2 * TmF + TmB) / W}
    bounds = [(Tmin, TmF), (Tmin, TmF), (Tmin, TmB)]
    for ax, name in ((1, "roll"), (2, "pitch")):
        out = []
        for sgn in (+1, -1):
            # maximise sgn*moment while Fz = W and the other in-plane moment = 0
            other = 2 if ax == 1 else 1
            r = linprog(-sgn * B[ax], A_eq=np.array([B[0], B[other]]), b_eq=[W, 0.0], bounds=bounds)
            out.append(sgn * float(B[ax] @ r.x) if r.success else 0.0)
        res[f"{name}_max_Nm"] = out
    # yaw: differential tilt +-yaw_angle at trim thrust; lost vertical thrust made up by collective
    TF = tr["T_front"]
    Nmax = 2 * v.y_front * TF * np.sin(yaw_angle * D2R)
    res["yaw_max_Nm"] = [Nmax - tr["N_rear"], -Nmax - tr["N_rear"]]
    res["yaw_max_Nm_raw"] = Nmax
    res["yaw_trim_usage_pct"] = 100 * abs(tr["delta_yaw_trim_deg"]) / yaw_angle
    Iv = np.diag(v.I)
    res["ang_acc_max_dps2"] = {
        "roll": float(np.degrees(min(abs(x) for x in res["roll_max_Nm"]) / Iv[0])),
        "pitch": float(np.degrees(min(abs(x) for x in res["pitch_max_Nm"]) / Iv[1])),
        "yaw": float(np.degrees(min(abs(x) for x in res["yaw_max_Nm"]) / Iv[2]))}
    res["trim"] = tr
    return res


def rotation_direction_study(Q=0.16, T=8.0, J_rot=1.2e-4, Omega=760.0):
    """Couplings for the two counter-rotating choices.  s=+1: spin vector along +thrust axis
    (CCW seen from above in hover / CW seen from behind in cruise)."""
    out = {}
    for sL in (+1, -1):
        sR = -sL
        # hover: differential tilt delta for yaw (left tilts aft by delta) -> roll from reaction torques
        delta = 15 * D2R
        L_react = (sL - sR) * Q * np.sin(delta)
        N_thrust = -2 * 0.27 * T * np.sin(delta)
        # gyroscopic roll from differential tilt rate 60 deg/s
        L_gyro = (sL - sR) * J_rot * Omega * 60 * D2R
        # cruise roll-vectoring (Q_TILT_FIX_GAIN): left tilts up by delta -> roll right; yaw from reaction
        dfw = 5 * D2R
        N_fw = (sL - sR) * Q * np.sin(dfw)   # + = nose right
        L_fw = 2 * 0.27 * T * np.sin(dfw)
        out[f"sL={sL:+d}"] = dict(hover_roll_from_yaw_cmd_Nm=L_react, hover_yaw_cmd_Nm=N_thrust,
                                  hover_roll_gyro_at_60dps_tilt_Nm=L_gyro,
                                  fw_yaw_per_roll_vectoring=N_fw / L_fw,
                                  fw_yaw_is_proverse=bool(N_fw * L_fw > 0))
    return out


# ----------------------------------------------------------------------------------------------
def closed_loop_hover(mass=2.6, wind=(0, 0, 0), cg_dx=0.0, T_end=10.0, events=(), yaw_angle=15.0, gust=None,
                      dt=0.004, log_every=5, wvane=0.0):
    v = Vehicle(Config(mass=mass, cg_dx_mm=cg_dx))
    c = Controller(v, dict(Q_TILT_YAW_ANGLE=yaw_angle, Q_WVANE_GAIN=wvane))
    s = Sim(v, c, dt=dt)
    s.init_hover(alt=20.0)
    w = np.array(wind, float)
    if gust is None:
        s.wind_fn = lambda t: w * min(1.0, t / 2.0)
    else:
        s.wind_fn = gust
    L = s.run(T_end, events, log_every=log_every)
    return v, L


def summarize_steady(L, t0):
    m = L["t"] >= t0
    eu = np.degrees(L["euler"][m])
    return dict(roll_deg=float(eu[:, 0].mean()), pitch_deg=float(eu[:, 1].mean()),
                yaw_err_deg=float(np.abs(eu[:, 2]).max()),
                T_N=L["T"][m].mean(0).round(2).tolist(), delta_tilt_deg=float(L["delta"][m].mean()),
                duty=L["duty"][m].max(0).round(3).tolist(), I_batt_A=float(L["I_batt"][m].mean()),
                pos_err_m=float(np.linalg.norm(L["pos"][m][-1, :2])), sat_frac=float(L["sat"][m].mean()),
                n_sat_any=bool(L["n_sat"][m].any()))


def motor_out(mass=2.6, idx=2, t_fail=1.0, T_end=3.0):
    """Hover at 50 m, motor idx stops at t_fail (controller unaware, keeps commanding it)."""
    v = Vehicle(Config(mass=mass))
    c = Controller(v)
    s = Sim(v, c)
    s.init_hover(alt=50.0)
    upd = c.update

    def upd_fail(t, x, aux, dt, Vbat):
        n_cmd, tilt, surf = upd(t, x, aux, dt, Vbat)
        if t >= t_fail:
            n_cmd = n_cmd.copy()
            n_cmd[idx] = 0.0
        return n_cmd, tilt, surf
    c.update = upd_fail
    L = s.run(T_end)
    eu = np.degrees(L["euler"])
    alt = -L["pos"][:, 2]
    m = L["t"] >= t_fail
    k45 = np.where(np.abs(eu[:, :2]).max(1) > 45)[0]
    t45 = float(L["t"][k45[0]] - t_fail) if len(k45) else None
    i0, i1 = np.searchsorted(L["t"], t_fail), np.searchsorted(L["t"], t_fail + 1.0)
    return dict(motor=["front-left", "front-right", "rear"][idx], time_to_45deg_s=t45,
                alt_loss_1s_m=float(alt[i0] - alt[min(i1, len(alt) - 1)]),
                max_att_deg=float(np.abs(eu[m, :2]).max()), log=L)


def run(verbose=True):
    res = {}
    for mass in (2.6, 3.0):
        for Vcell, tag in ((3.7, "nominal_3.7V"), (3.3, "low_3.3V_loaded")):
            for dx in (0.0, -15.0, 15.0):
                v = Vehicle(Config(mass=mass, cg_dx_mm=dx, v_cell=Vcell))
                Vb = 6 * Vcell
                a = authority(v, Vb)
                key = f"m{mass}_{tag}_cg{dx:+.0f}"
                tr = a["trim"]
                roll_need = 0.0
                pitch_trim_use = 0.0  # moment trim is via thrust split (no moment usage), report shares
                hr = {}
                for ax in ("roll", "pitch"):
                    mx = min(abs(x) for x in a[f"{ax}_max_Nm"])
                    hr[ax] = mx
                hr["yaw"] = min(abs(x) for x in a["yaw_max_Nm"])
                a["headroom"] = {
                    "thrust_front_pct": 100 * (1 - tr["T_front"] / a["T_max_front_N"]),
                    "thrust_rear_pct": 100 * (1 - tr["T_rear"] / a["T_max_rear_N"]),
                    "yaw_pct_after_rear_torque": 100 * (1 - abs(tr["N_rear"]) / a["yaw_max_Nm_raw"]),
                }
                a["inertia"] = dict(Ixx=v.I[0, 0], Iyy=v.I[1, 1], Izz=v.I[2, 2], Ixz=-v.I[0, 2])
                res[key] = a
    res["rotation_study"] = rotation_direction_study()
    return res


if __name__ == "__main__":
    import json
    r = run()
    print(json.dumps(r, indent=1, default=float)[:6000])
