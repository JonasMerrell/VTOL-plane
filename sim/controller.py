"""Simplified ArduPilot-QuadPlane-like controller + closed-loop simulation driver.

Not a port of ArduPilot -- it reproduces the structure that matters for sizing:
  * VTOL: position/velocity -> lean angle -> angle P -> rate PID -> moment demand -> tri mixer
    (front pair roll/pitch/throttle, rear motor pitch/throttle, yaw by differential tilt limited to
    Q_TILT_YAW_ANGLE), tilt compensation (front throttle scaled by 1/sin(tilt)), attitude priority
    over throttle on saturation (like AP_Motors' thrust boost / throttle reduction).
  * Q_TILT logic: tilt slews at Q_TILT_RATE_DN to Q_TILT_MAX while airspeed < ARSPD_FBW_MIN,
    then to fully forward; VTOL assist ramps out over Q_TRANSITION_MS; back-transition tilts up at
    Q_TILT_RATE_UP and decelerates at Q_TRANS_DECEL with the pitch limit ramped over Q_BACKTRANS_MS.
  * FW: TECS-lite (pitch from height error, front-motor thrust from speed/energy error), surface
    PID with speed scaling, yaw damper.  Q_ASSIST_SPEED: VTOL motors assist when airspeed is low.
"""
from __future__ import annotations

import numpy as np

from vtol_model import D2R, G, Vehicle, quat_to_euler, euler_to_quat

AP_DEFAULTS = dict(
    Q_TILT_MAX=70.0,        # deg from vertical allowed before ARSPD_FBW_MIN is reached
    Q_TILT_RATE_UP=60.0,    # deg/s towards vertical
    Q_TILT_RATE_DN=45.0,    # deg/s towards forward
    Q_TILT_YAW_ANGLE=15.0,  # deg of differential tilt for vectored yaw
    Q_TRANSITION_MS=3000.0,
    Q_BACKTRANS_MS=4000.0,
    Q_TRANS_DECEL=2.0,      # m/s^2
    Q_ANGLE_MAX=25.0,
    Q_TRAN_PIT_MAX=3.0,
    ARSPD_FBW_MIN=16.0,
    AIRSPEED_CRUISE=22.0,
    Q_ASSIST_SPEED=13.0,
    Q_TRANS_FAIL=15.0,      # s
    Q_WVANE_GAIN=0.0,       # weathervane: yaw rate [deg/s] per deg of lean (simplified AP behaviour)
)


class Controller:
    def __init__(self, veh: Vehicle, ap: dict | None = None):
        self.v = veh
        self.ap = dict(AP_DEFAULTS, **(ap or {}))
        m, I = veh.m, veh.I
        self.mode = "QHOVER"
        self.phase = ""
        self.t_phase = 0.0
        # targets
        self.pos_t = np.zeros(3)
        self.alt_t = 0.0
        self.psi_t = 0.0
        self.V_t = self.ap["AIRSPEED_CRUISE"]
        # integrators
        self.i_rate = np.zeros(3)
        self.i_vel = np.zeros(2)
        self.i_alt = 0.0
        self.i_spd = 0.0
        self.i_pitch_fw = 0.0
        # gains (angle -> rate in 1/s, rate -> angular accel in 1/s)
        self.k_ang = np.array([5.0, 5.0, 2.5])
        self.k_rate_p = np.array([14.0, 14.0, 5.0])
        self.k_rate_i = np.array([8.0, 8.0, 3.0])
        self.k_rate_d = np.array([0.25, 0.25, 0.0])
        self.rate_max = np.array([120, 120, 60]) * D2R
        self.tilt_cmd = 90.0      # collective tilt (tau, 90 = up)
        self.surf = np.zeros(3)
        self.prev_rate_err = np.zeros(3)
        self.vel_t_ned = np.zeros(3)
        self.back_v0 = None
        self.assist = 1.0
        self.log_extra = {}
        self.T_front_fw = 0.0

    # ------------------------------------------------------------------ helpers
    def set_mode(self, mode, t):
        if mode == self.mode:
            return
        self.mode = mode
        self.t_phase = t
        if mode == "TRANS":
            self.phase = "airspeed_wait"
        elif mode == "QHOVER":
            self.phase = "back" if self.airspeed > 6 else "hover"
            self.back_t0 = t
            self.i_vel[:] = 0
        elif mode == "FW":
            self.phase = "fw"

    def tilt_rate_limits(self):
        up = self.ap["Q_TILT_RATE_UP"]
        dn = self.ap["Q_TILT_RATE_DN"] or up
        return up, dn

    def slew_tilt(self, target_tau, dt):
        up, dn = self.tilt_rate_limits()
        d = target_tau - self.tilt_cmd
        lim = up if d > 0 else dn
        self.tilt_cmd += np.clip(d, -lim * dt, lim * dt)

    # ------------------------------------------------------------------ VTOL attitude core
    def attitude_moments(self, att_t, att, rates, dt, yaw_rate_ff=0.0):
        phi_t, th_t, psi_t = att_t
        phi, th, psi = att
        e_ang = np.array([phi_t - phi, th_t - th, (psi_t - psi + np.pi) % (2 * np.pi) - np.pi])
        rate_t = np.clip(self.k_ang * e_ang, -self.rate_max, self.rate_max)
        rate_t[2] += yaw_rate_ff
        # body-rate targets (small-angle Euler->body ok for the excursions here)
        err = rate_t - rates
        self.i_rate += err * dt
        self.i_rate = np.clip(self.i_rate, [-0.8, -0.8, -1.5], [0.8, 0.8, 1.5])
        derr = (err - self.prev_rate_err) / dt
        self.prev_rate_err = err
        acc = self.k_rate_p * err + self.k_rate_i * self.i_rate + self.k_rate_d * derr
        return self.v.I @ acc

    # ------------------------------------------------------------------ tri mixer
    def mix(self, F_up, Mcmd, tau_c, Vax, Vbat, assist=1.0, T_front_min=0.0, sF_floor=0.342):
        """Return (n_cmd[3], tilt_L, tilt_R, info).  F_up: vertical (body -z) force demand [N]."""
        v = self.v
        xF = v.pivot[0][0]
        xB = v.r_rear[0]
        y = v.y_front
        nmaxF = v.n_max(max(Vax[0], Vax[1]), Vbat, "front")
        nmaxB = v.n_max(Vax[2], Vbat, "rear")
        # thrust ceilings from rpm ceiling at current inflow
        def Tmax(nmax, vax, key):
            prop, D, _ = v.pk(key)
            ct, _ = prop.coeffs(vax / (nmax * D), nmax * 60)
            return max(ct, 0) * 1.225 * nmax ** 2 * D ** 4
        TmF, TmB = Tmax(nmaxF, max(Vax[0], Vax[1]), "front"), Tmax(nmaxB, Vax[2], "rear")
        sF = max(np.sin(tau_c * D2R), sF_floor)   # tilt compensation (boost capped like AP's tilt_compensate)
        Tmin = 0.3 * assist
        L, M, N = Mcmd

        def solve(F, L, M):
            SF = (M - xB * F) / (xF - xB)
            TB = F - SF
            VL = 0.5 * (SF + L / y)
            VR = 0.5 * (SF - L / y)
            return np.array([VL / sF, VR / sF, TB])

        T = solve(F_up, L, M)
        T[:2] = np.maximum(T[:2], T_front_min)
        Tcap = np.array([TmF, TmF, TmB])
        sat = False
        if np.any(T > Tcap) or np.any(T < Tmin):
            sat = True
            # 1) reduce collective (attitude priority) by bisection on F
            lo, hi = 0.0, F_up
            if np.any(solve(0.0, L, M) > Tcap):
                # even attitude alone saturates -> scale attitude demand
                k = 1.0
                for _ in range(20):
                    Tk = solve(F_up * k, L * k, M * k)
                    if np.all(Tk <= Tcap):
                        break
                    k *= 0.9
                T = solve(F_up * k, L * k, M * k)
            elif np.any(T > Tcap):
                for _ in range(25):
                    mid = 0.5 * (lo + hi)
                    if np.all(solve(mid, L, M) <= Tcap):
                        lo = mid
                    else:
                        hi = mid
                T = solve(lo, L, M)
            T = np.clip(T, Tmin, Tcap)
            T[:2] = np.maximum(T[:2], min(T_front_min, TmF))
        # vectored yaw: N = -2 y T sin(tau_c) sin(delta)
        Tf = max(0.5 * (T[0] + T[1]), 0.5)
        # vectored yaw only makes yaw while the motors are well up; fade it out below 30 deg tilt
        # (at low tilt differential tilt gives roll, and the rudder has authority anyway)
        fade = np.clip((tau_c - 30.0) / 30.0, 0.0, 1.0)
        sd = -N / (2 * y * Tf * max(np.sin(tau_c * D2R), 0.5))
        ymax = self.ap["Q_TILT_YAW_ANGLE"]
        delta = fade * np.clip(np.degrees(np.arcsin(np.clip(sd, -1, 1))), -ymax, ymax)
        tL, tR = tau_c + delta, tau_c - delta
        n_cmd = np.array([v.n_for_thrust(T[0], Vax[0]), v.n_for_thrust(T[1], Vax[1]), v.n_for_thrust(T[2], Vax[2], key="rear")])
        return n_cmd, tL, tR, dict(T_cmd=T, Tcap=Tcap, sat=sat, delta=delta)

    # ------------------------------------------------------------------ main update
    def update(self, t, x, aux_prev, dt, Vbat):
        v = self.v
        ap = self.ap
        q = x[6:10]
        phi, th, psi = quat_to_euler(q)
        rates = x[10:13]
        C = aux_prev["C"]
        vel_ned = C @ x[3:6]
        pos = x[0:3]
        alt = -pos[2]
        u_air = aux_prev.get("u_air_b", np.zeros(3))
        self.airspeed = airspeed = max(0.0, -u_air[0])
        Vax = aux_prev["Vax"]
        assist = 1.0
        mode = self.mode
        T_front_min = 0.0
        fw_active = False
        # ---------------- mode logic ----------------
        if mode == "TRANS":
            tp = t - self.t_phase
            if self.phase == "airspeed_wait":
                self.slew_tilt(90.0 - ap["Q_TILT_MAX"], dt)
                if airspeed >= ap["ARSPD_FBW_MIN"]:
                    self.phase = "timer"
                    self.t_timer = t
            if self.phase == "timer":
                self.slew_tilt(0.0, dt)
                assist = max(0.0, 1.0 - (t - self.t_timer) / (ap["Q_TRANSITION_MS"] / 1e3))
                fw_active = True
                if assist <= 0 and self.tilt_cmd <= 0.01:
                    self.set_mode("FW", t)
                    self.t_transition_done = t
                    mode = "FW"
        if mode == "FW":
            self.tilt_cmd = 0.0
            fw_active = True
            assist = 0.0
            if airspeed < ap["Q_ASSIST_SPEED"]:
                assist = 1.0
        if mode == "QHOVER":
            self.slew_tilt(90.0, dt)
        tau_c = self.tilt_cmd

        # ---------------- outer loops ----------------
        # altitude -> vertical accel
        h_err = self.alt_t - alt
        vz_t = np.clip(1.0 * h_err, -1.5, 2.5)
        az = 2.5 * (vz_t - (-vel_ned[2]))
        self.i_alt = np.clip(self.i_alt + h_err * dt * 0.5, -3, 3)
        az += self.i_alt
        # horizontal: position / velocity (heading frame)
        cpsi, spsi = np.cos(psi), np.sin(psi)
        v_fwd = cpsi * vel_ned[0] + spsi * vel_ned[1]
        v_rgt = -spsi * vel_ned[0] + cpsi * vel_ned[1]
        pitch_t = 0.0
        roll_t = 0.0
        if mode == "QHOVER":
            if self.phase == "back":
                if self.back_v0 is None:
                    self.back_v0 = np.array(vel_ned[:2])
                    self.back_dir = self.back_v0 / max(np.linalg.norm(self.back_v0), 1e-3)
                    self.back_speed = np.linalg.norm(self.back_v0)
                gs = float(np.linalg.norm(vel_ned[:2]))
                # never ask to re-accelerate if drag already slows us faster than Q_TRANS_DECEL
                self.back_speed = max(0.0, min(self.back_speed - ap["Q_TRANS_DECEL"] * dt, gs + 0.3))
                vt = self.back_dir * self.back_speed
                if self.back_speed <= 0.0:
                    self.phase = "hover"
                    self.pos_t = np.array([pos[0], pos[1], self.pos_t[2]])
                ang_lim = ap["Q_ANGLE_MAX"] * min(1.0, (t - self.back_t0) / (ap["Q_BACKTRANS_MS"] / 1e3))
            else:
                pe = self.pos_t[:2] - pos[:2]
                vt = np.clip(0.8 * pe, -5, 5)
                ang_lim = ap["Q_ANGLE_MAX"]
            vt_f = cpsi * vt[0] + spsi * vt[1]
            vt_r = -spsi * vt[0] + cpsi * vt[1]
            ev = np.array([vt_f - v_fwd, vt_r - v_rgt])
            self.i_vel = np.clip(self.i_vel + ev * dt * 0.8, -3, 3)
            a_cmd = 1.6 * ev + self.i_vel
            pitch_t = np.clip(-np.arctan2(a_cmd[0], G), -ang_lim * D2R, ang_lim * D2R)
            roll_t = np.clip(np.arctan2(a_cmd[1], G), -ap["Q_ANGLE_MAX"] * D2R, ap["Q_ANGLE_MAX"] * D2R)
            if ap["Q_WVANE_GAIN"] > 0 and self.phase != "back" and abs(phi) > 1.0 * D2R:
                # turn the nose into the wind: wind from the left -> left lean -> yaw left
                self.psi_t += ap["Q_WVANE_GAIN"] * np.degrees(phi) * D2R * dt
        # ---------------- fixed-wing loops (TECS-lite) ----------------
        hdot = -vel_ned[2]
        th_trim = 1.0 * D2R
        pitch_fw = np.clip(th_trim + 0.06 * h_err - 0.08 * hdot, -10 * D2R, 15 * D2R)
        roll_fw = np.clip(1.2 * ((self.psi_t - psi + np.pi) % (2 * np.pi) - np.pi), -30 * D2R, 30 * D2R)
        if mode == "TRANS":
            pitch_t = np.clip(pitch_fw, -ap["Q_TRAN_PIT_MAX"] * D2R, ap["Q_TRAN_PIT_MAX"] * D2R)
            roll_t = 0.0
        elif mode == "FW":
            pitch_t, roll_t = pitch_fw, roll_fw
        # FW throttle: speed + energy, front motors along their (forward) thrust axis
        if fw_active:
            e_spd = self.V_t - airspeed
            if assist < 0.5:
                self.i_spd = np.clip(self.i_spd + e_spd * dt, -20, 20)
            D_est = 0.5 * 1.225 * airspeed ** 2 * v.geom["S"] * 0.045
            T_fw = D_est + v.m * (1.0 * e_spd + 0.3 * self.i_spd) + v.m * G * np.clip(0.04 * h_err + 0.05 * (-hdot) * 0, -0.2, 0.3)
            self.T_front_fw = np.clip(T_fw, 0.0, 60.0)
            T_front_min = 0.5 * self.T_front_fw / max(np.cos(tau_c * D2R), 0.3)
        else:
            self.T_front_fw = 0.0

        # ---------------- attitude ----------------
        Mcmd = self.attitude_moments((roll_t, pitch_t, self.psi_t), (phi, th, psi), rates, dt)
        F_up = v.m * (G + az) / max(np.cos(phi) * np.cos(th), 0.6)
        if mode == "FW" and assist == 0.0:
            # motors purely FW: no VTOL moments from rotors
            nT = v.n_for_thrust(0.5 * self.T_front_fw, Vax[0])
            nmax = v.n_max(Vax[0], Vbat, "front")
            n_cmd = np.array([min(nT, nmax), min(nT, nmax), 0.0])
            tL = tR = 0.0
            info = dict(T_cmd=np.array([0.5 * self.T_front_fw] * 2 + [0.0]), sat=nT > nmax, delta=0.0,
                        Tcap=np.zeros(3))
            self.i_rate *= 0.98
        else:
            F_up_a = F_up * assist
            M_a = Mcmd * max(assist, 0.0)
            if mode == "QHOVER" and self.phase == "back":
                # wing still carries weight early in the back-transition; AP's altitude I-term learns
                # this within ~1 s -- modelled as a lift estimate so the VTOL motors are not over-driven
                a_est = float(np.clip(aux_prev.get("alpha", 0.0), -0.2, 0.2))
                CLe = float(np.interp(a_est, v.aero.a_tab, v.aero.CL_tab))
                F_up_a = max(0.0, F_up - 0.5 * 1.225 * airspeed ** 2 * v.geom["S"] * CLe)
            if mode == "FW":                      # Q_ASSIST in FW: tilt stays forward, rear + front help
                F_up_a = max(0.0, F_up - 0.5 * 1.225 * airspeed ** 2 * v.geom["S"] * 0.9)
            n_cmd, tL, tR, info = self.mix(F_up_a, M_a, max(tau_c, 0.0) if tau_c > 1 else 1.0, Vax, Vbat,
                                           assist=assist, T_front_min=T_front_min,
                                           sF_floor=0.5 if self.phase in ("timer", "back") else 0.342)
            if tau_c <= 1.0:
                tL = tR = tau_c
        # ---------------- control surfaces (always active above ~6 m/s) ----------------
        Vs = max(airspeed, 6.0)
        sc = np.clip((15.0 / Vs) ** 2, 0.25, 2.5)
        if airspeed > 5:
            ph_t = roll_t
            da = sc * (0.9 * (ph_t - phi) - 0.10 * rates[0])
            self.i_pitch_fw = np.clip(self.i_pitch_fw + (pitch_t - th) * dt, -0.3, 0.3)
            de = -sc * (1.2 * (pitch_t - th) + 0.6 * self.i_pitch_fw - 0.12 * rates[1])
            beta = aux_prev.get("beta", 0.0)
            # yaw damper (washed-out) + turn coordination
            r_t = G / max(airspeed, 8) * np.sin(phi) if mode == "FW" else 0.0
            dr = sc * (-0.5 * (rates[2] - r_t) + 0.0 * beta)
            self.surf = np.clip(np.array([da, de, dr]), -25 * D2R, 25 * D2R)
        else:
            self.surf = np.zeros(3)
            self.i_pitch_fw = 0.0
        self.last = dict(roll_t=roll_t, pitch_t=pitch_t, F_up=F_up, assist=assist, tau_c=tau_c, **info)
        return n_cmd, np.array([tL, tR]), self.surf


# =====================================================================================
class Sim:
    def __init__(self, veh: Vehicle, ctl: Controller, dt=0.004):
        self.v, self.c, self.dt = veh, ctl, dt
        cfg = veh.cfg
        self.x = np.zeros(13)
        self.x[6] = 1.0
        self.n = np.zeros(3)
        self.tilt = np.array([90.0, 90.0])
        self.tilt_rate = np.zeros(2)
        self.tilt_acc = np.zeros(2)
        self.surf = np.zeros(3)
        self.I_batt = 0.0
        self.wind_fn = lambda t: np.zeros(3)

    def init_hover(self, alt=10.0, psi=0.0):
        v = self.v
        self.x[:] = 0
        self.x[2] = -alt
        self.x[6:10] = euler_to_quat(0, 0, psi)
        self.c.alt_t = alt
        self.c.pos_t = np.array([0, 0, -alt])
        self.c.psi_t = psi
        # hover trim guess
        W = v.m * G
        xF, xB = v.pivot[0][0], v.r_rear[0]
        SF = (-xB * W) / (xF - xB)
        self.n = np.array([v.n_for_thrust(SF / 2, 0), v.n_for_thrust(SF / 2, 0), v.n_for_thrust(W - SF, 0, key="rear")])

    def init_fw(self, V, alt=50.0, alpha=1.0, psi=0.0):
        v = self.v
        self.x[:] = 0
        self.x[2] = -alt
        th = alpha * D2R
        self.x[6:10] = euler_to_quat(0, th, psi)
        self.x[3:6] = [V * np.cos(th), 0, V * np.sin(th)]
        self.tilt[:] = 0.0
        self.c.tilt_cmd = 0.0
        self.c.alt_t = alt
        self.c.pos_t = np.array([0, 0, -alt])
        self.c.psi_t = psi
        self.c.V_t = V
        self.c.mode = "FW"
        self.c.phase = "fw"
        D = 0.5 * 1.225 * V * V * v.geom["S"] * 0.04
        nn = v.n_for_thrust(D / 2, V)
        self.n = np.array([nn, nn, 0.0])

    def act(self, ndot=None):
        return dict(n=self.n, tilt=self.tilt, tilt_rate=self.tilt_rate, surf=self.surf,
                    ndot=np.zeros(3) if ndot is None else ndot)

    def run(self, T_end, events=(), log_every=5):
        v, c, dt = self.v, self.c, self.dt
        cfg = v.cfg
        ev = sorted(events, key=lambda e: e[0])
        logs = {k: [] for k in ("t", "pos", "vel_ned", "euler", "rates", "airspeed", "alpha", "tilt", "tilt_cmd",
                                "T", "n", "I_motor", "duty", "I_batt", "Vbat", "surf", "servo_torque", "mode",
                                "assist", "sat", "blown_dL", "delta", "F_up", "wind", "Tcap", "n_sat", "spec_force")}
        Vbat = v.v_pack_oc()
        _, aux = v.deriv(self.x, self.act(), self.wind_fn(0.0))
        aux["u_air_b"] = aux["C"].T @ self.wind_fn(0.0) - self.x[3:6]
        k = 0
        t = 0.0
        ndot = np.zeros(3)
        while t < T_end - 1e-9:
            while ev and ev[0][0] <= t:
                _, fn = ev.pop(0)
                fn(self, t)
            Vbat = v.v_pack_oc() - cfg.r_pack * self.I_batt
            n_cmd, tilt_cmd, surf_cmd = c.update(t, self.x, aux, dt, Vbat)
            # ---- actuators ----
            nmax = np.array([v.n_max(aux["Vax"][0], Vbat, "front"), v.n_max(aux["Vax"][1], Vbat, "front"),
                             v.n_max(aux["Vax"][2], Vbat, "rear")])
            n_target = np.minimum(np.maximum(n_cmd, 0.0), nmax)
            n_new = n_target + (self.n - n_target) * np.exp(-dt / cfg.motor.tau)
            ndot = (n_new - self.n) / dt
            self.n = n_new
            tc = np.clip(tilt_cmd, cfg.tilt_min, cfg.tilt_max)
            # servo: first-order lag on command, mechanical rate limit
            des_rate = (tc - self.tilt) / cfg.tilt_servo_tau
            new_rate = np.clip(des_rate, -cfg.tilt_servo_rate, cfg.tilt_servo_rate)
            self.tilt_acc = (new_rate - self.tilt_rate) / dt
            self.tilt_rate = new_rate
            self.tilt = self.tilt + new_rate * dt
            sd = np.clip((surf_cmd - self.surf) / cfg.surf_tau, -cfg.surf_rate * D2R, cfg.surf_rate * D2R)
            self.surf = self.surf + sd * dt
            # ---- rigid body RK4 ----
            wind = self.wind_fn(t)
            a = self.act(ndot)
            k1, aux = v.deriv(self.x, a, wind)
            k2, _ = v.deriv(self.x + 0.5 * dt * k1, a, self.wind_fn(t + dt / 2))
            k3, _ = v.deriv(self.x + 0.5 * dt * k2, a, self.wind_fn(t + dt / 2))
            k4, _ = v.deriv(self.x + dt * k3, a, self.wind_fn(t + dt))
            wdot = k1[10:13]
            self.x = self.x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            self.x[6:10] /= np.linalg.norm(self.x[6:10])
            aux["u_air_b"] = aux["C"].T @ wind - self.x[3:6]
            # electrical
            I_m, duty, I_b = np.zeros(3), np.zeros(3), np.zeros(3)
            for i in range(3):
                ms = cfg.motor if i < 2 else cfg.rear_motor
                I_m[i], duty[i], I_b[i] = v.motor_electrical(self.n[i], aux["Q"][i], Vbat, ms)
            self.I_batt = I_b.sum() + 1.0  # + avionics/servos
            if k % log_every == 0:
                st = [v.servo_torque(i, self.x, a, aux, wdot, self.tilt_acc[i]) for i in range(2)]
                L = logs
                L["t"].append(t); L["pos"].append(self.x[0:3].copy()); L["vel_ned"].append(aux["C"] @ self.x[3:6])
                L["euler"].append(quat_to_euler(self.x[6:10])); L["rates"].append(self.x[10:13].copy())
                L["airspeed"].append(-aux["u_air_b"][0]); L["alpha"].append(aux["alpha"])
                L["tilt"].append(self.tilt.copy()); L["tilt_cmd"].append(c.tilt_cmd)
                L["T"].append(aux["T"].copy()); L["n"].append(self.n.copy()); L["I_motor"].append(I_m)
                L["duty"].append(duty); L["I_batt"].append(self.I_batt); L["Vbat"].append(Vbat)
                L["surf"].append(self.surf.copy()); L["servo_torque"].append(st); L["mode"].append(c.mode + ":" + c.phase)
                L["assist"].append(c.last["assist"]); L["sat"].append(c.last["sat"]); L["blown_dL"].append(aux["blown_dL"])
                L["delta"].append(c.last["delta"]); L["F_up"].append(c.last["F_up"]); L["wind"].append(wind)
                L["Tcap"].append(c.last["Tcap"]); L["n_sat"].append(self.n >= 0.985 * nmax)
                L["spec_force"].append(aux["spec_force"])
            t += dt
            k += 1
        out = {kk: np.array(vv) for kk, vv in logs.items() if kk != "mode"}
        out["mode"] = logs["mode"]
        return out
