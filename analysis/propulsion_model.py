"""
Propulsion component models for the VTOL tilt-tricopter (6S).

    import propulsion_model as pm
    prop  = pm.load_prop("10x8")                  # APC PER3 table -> interpolated prop model
    mot   = pm.load_motors()["Avenger 3110 730KV"]
    bat   = pm.BATTERIES["liion_6s2p_p45b"]
    op    = pm.op_for_thrust(prop, mot, T=8.5, V=0, bat=bat, soc=0.5, n_motors=3)
    full  = pm.op_full_throttle(prop, mot, V=30, bat=bat, soc=0.5, n_motors=2)
    D     = pm.drag(V, mass_kg)                    # airframe drag (out_aero.json if present, else polar)

Models
    Prop     APC PER3 tables (Ct, Cp vs J at RPM = 1000..N000). Bilinear in (J, RPM); outside the
             table J range Ct/Cp are extrapolated linearly from the last two points (windmill side).
             Max RPM for APC "E" props: 145000 / D[in] (APC published limit).
             Static correction Ct x0.90, Cp x1.08 at J=0 fading to 1 at J=0.5 (see CT_STATIC).
    Motor    DC equivalent of a BLDC with trapezoidal/120 deg commutation:
                 Vm = I * Rm_eff + rpm / Kv,  I = Q / Kt + Io(rpm),  Kt = 60 / (2 pi Kv) [Nm/A]
             Rm in motors.json is line-to-line (phase-to-phase) -- that IS the resistance the DC model
             sees (two phases conduct), so it is used directly; an entry noted "per phase" would be x2.
             Rm_eff = Rm * 1.14 (copper at ~60 C) + 5 mOhm (ESC FETs + phase/ESC leads).
             Io scales with speed: Io(rpm) = Io_test * sqrt(rpm / (Kv * V_test)).
    ESC      3 % loss on electrical power (eta = 0.97); throttle = duty = Vm / Vbat (max 0.98).
    Battery  OCV(SoC) curve per chemistry, pack R = cell_R * S / P + interconnects; R rises at low SoC.
             Terminal voltage solved exactly from Vbat^2 - OCV Vbat + R P = 0.
"""
from __future__ import annotations

import functools
import json
import math
import os
import re

import numpy as np
from scipy.optimize import brentq

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
APC_DIR = os.path.join(ROOT, "data", "apc")
RHO = 1.225
G = 9.80665
MPH = 0.44704
IN = 0.0254

ETA_ESC = 0.97
DUTY_MAX = 0.98
RM_HOT = 1.14
R_LEADS = 0.005
# APC PER3 static correction, faded out linearly by J = CORR_J_FADE. Calibrated against motors.json
# full-throttle rows using APC E props (SII-3020 9x6E/10x5E/11x7E, AT2820 11x7, AT2814 10x5):
# raw PER3 overpredicted g/A by 4-26 %; with these factors thrust and current land within ~+-7 %.
CT_STATIC = 0.90
CP_STATIC = 1.08
CORR_J_FADE = 0.5
# hover download / blockage (extra thrust needed): front discs barely overlap the wing LE,
# rear disc sits over the pod end and boom.
DOWNLOAD_FRONT = 1.03
DOWNLOAD_REAR = 1.06

# ---------------------------------------------------------------------------------------- props

PROP_FILES = {
    "8x6": "PER3_8x6E.dat", "8x8": "PER3_8x8E.dat",
    "9x6": "PER3_9x6E.dat", "9x7.5": "PER3_9x75E.dat", "9x9": "PER3_9x9E.dat",
    "10x5": "PER3_10x5E.dat", "10x7": "PER3_10x7E.dat", "10x8": "PER3_10x8E.dat", "10x10": "PER3_10x10E.dat",
    "11x7": "PER3_11x7E.dat", "11x8": "PER3_11x8E.dat",
    "12x6": "PER3_12x6E.dat", "12x8": "PER3_12x8E.dat", "13x6.5": "PER3_13x65E.dat",
}


class Prop:
    def __init__(self, name, D_in, pitch_in, blocks):
        self.name = name
        self.D_in = D_in
        self.pitch_in = pitch_in
        self.D = D_in * IN
        self.rpm_max = 145000.0 / D_in
        self.rpms = np.array(sorted(blocks))
        self.blocks = {r: blocks[r] for r in self.rpms}   # rpm -> (J, Ct, Cp) arrays
        self.mass_g = {8: 12, 9: 15, 10: 20, 11: 25, 12: 30, 13: 36}.get(int(D_in), 20)  # APC E approx

    @staticmethod
    def _interp_J(J_arr, y, J):
        if J <= J_arr[-1]:
            return float(np.interp(J, J_arr, y))
        # linear extrapolation (windmilling side)
        s = (y[-1] - y[-2]) / (J_arr[-1] - J_arr[-2])
        return float(y[-1] + s * (J - J_arr[-1]))

    def coeffs(self, rpm, J):
        r = np.clip(rpm, self.rpms[0], self.rpms[-1])
        i = int(np.searchsorted(self.rpms, r))
        i = min(max(i, 1), len(self.rpms) - 1)
        r0, r1 = self.rpms[i - 1], self.rpms[i]
        w = (r - r0) / (r1 - r0)
        out = []
        for rr in (r0, r1):
            Ja, Ct, Cp = self.blocks[rr]
            out.append((self._interp_J(Ja, Ct, J), self._interp_J(Ja, Cp, J)))
        Ct = (1 - w) * out[0][0] + w * out[1][0]
        Cp = (1 - w) * out[0][1] + w * out[1][1]
        # static/low-J correction (APC PER3 is optimistic static): calibrated on motors.json test rows
        f = max(0.0, 1.0 - J / CORR_J_FADE)
        return Ct * (1 - (1 - CT_STATIC) * f), Cp * (1 + (CP_STATIC - 1) * f)

    def perf(self, rpm, V):
        """thrust N, shaft power W, torque Nm, prop efficiency (axial inflow V m/s)."""
        n = rpm / 60.0
        J = V / (n * self.D) if n > 0 else 0.0
        Ct, Cp = self.coeffs(rpm, J)
        T = Ct * RHO * n**2 * self.D**4
        P = Cp * RHO * n**3 * self.D**5
        Q = P / (2 * math.pi * n) if n > 0 else 0.0
        eta = T * V / P if P > 0 and V > 0 else 0.0
        return T, P, Q, eta

    def fom(self, rpm):
        T, P, _, _ = self.perf(rpm, 0.0)
        A = math.pi * self.D**2 / 4
        return T**1.5 / math.sqrt(2 * RHO * A) / P


def parse_per3(path):
    blocks = {}
    rpm = None
    rows = []
    with open(path, errors="ignore") as f:
        for line in f:
            m = re.search(r"PROP RPM\s*=\s*(\d+)", line)
            if m:
                if rpm is not None and rows:
                    blocks[rpm] = rows
                rpm = int(m.group(1))
                rows = []
                continue
            if rpm is None:
                continue
            parts = line.split()
            if len(parts) >= 15:
                try:
                    vals = [float(p) for p in parts[:15]]
                except ValueError:
                    continue
                rows.append(vals)
    if rpm is not None and rows:
        blocks[rpm] = rows
    out = {}
    for r, rr in blocks.items():
        a = np.array(rr)
        J, Ct, Cp = a[:, 1], a[:, 3], a[:, 4]
        order = np.argsort(J)
        out[r] = (J[order], Ct[order], Cp[order])
    return out


@functools.lru_cache(maxsize=None)
def load_prop(name):
    fn = PROP_FILES[name]
    D, p = name.split("x")
    return Prop(name, float(D), float(p), parse_per3(os.path.join(APC_DIR, fn)))


# ---------------------------------------------------------------------------------------- motors

class Motor:
    def __init__(self, d):
        self.d = d
        self.name = d["name"]
        self.kv = float(d["kv"])
        self.kt = 60.0 / (2 * math.pi * self.kv)
        notes = (d.get("notes") or "").lower()
        rm = float(d["rm_ohm"])
        self.rm_basis = "line-to-line"
        if "per phase" in notes or "per-phase" in notes or "phase-to-neutral" in notes:
            rm *= 2.0
            self.rm_basis = "per-phase x2"
        self.rm_ll = rm
        self.rm_eff = rm * RM_HOT + R_LEADS
        self.est = list(d.get("estimates") or [])
        io, vt = d.get("io_a"), d.get("io_test_v")
        if io is None:
            io, vt = 1.5, 24.0
            self.est.append("io_a (assumed 1.5 A @ 24 V)")
        self.io_test, self.io_v = float(io), float(vt)
        w = d.get("weight_g")
        if w is None:
            w = 200.0
            self.est.append("weight_g (assumed 200 g)")
        self.mass_g = float(w)
        self.i_max = float(d.get("max_current_a") or 30.0)
        self.p_max = d.get("max_power_w")
        cells = str(d.get("cells", ""))
        self.rated_6s = ("6S" in cells or "8S" in cells) and "NOT rated" not in (d.get("notes") or "")
        if "data to 5S" in cells:
            self.rated_6s = False
        self.unverified = "UNVERIFIED" in (d.get("notes") or "")
        self.role = d.get("role")

    def io(self, rpm):
        return self.io_test * math.sqrt(max(rpm, 1.0) / (self.kv * self.io_v))

    def electrical(self, rpm, Q):
        I = Q / self.kt + self.io(rpm)
        Vm = I * self.rm_eff + rpm / self.kv
        return I, Vm


def load_motors():
    d = json.load(open(os.path.join(ROOT, "data", "motors.json")))
    return {m["name"]: Motor(m) for m in d["motors"]}


# ---------------------------------------------------------------------------------------- batteries

SOC_PTS = np.array([0.0, 0.05, 0.10, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 1.00])
OCV_LIION = np.array([3.00, 3.22, 3.34, 3.46, 3.55, 3.62, 3.70, 3.79, 3.88, 3.97, 4.07, 4.18])  # NCA/NMC 21700, low C
OCV_LIPO = np.array([3.30, 3.55, 3.65, 3.72, 3.76, 3.80, 3.84, 3.88, 3.94, 4.02, 4.10, 4.20])

CELLS = {
    "P45B": {"chem": "liion", "ah": 4.5, "mass_g": 70.0, "r_ohm": 0.016, "i_cont": 45.0, "i_note": "Molicel P45B 45 A cont"},
    "P50B": {"chem": "liion", "ah": 5.0, "mass_g": 70.0, "r_ohm": 0.015, "i_cont": 60.0, "i_note": "Molicel P50B 60 A cont"},
}


class Battery:
    def __init__(self, key, label, chem, S, P, ah_cell, r_cell, mass_g, i_cont_pack, extra_r=0.004):
        self.key, self.label, self.chem, self.S, self.P = key, label, chem, S, P
        self.ah = ah_cell * P
        self.r0 = r_cell * S / P + 0.0006 * S + extra_r     # cells + series links + leads/connector
        self.mass_g = mass_g
        self.i_cont = i_cont_pack
        self.ocv_tab = OCV_LIION if chem == "liion" else OCV_LIPO
        self.v_cut_cell = 3.0 if chem == "liion" else 3.4    # loaded-voltage floor used in checks
        self.wh_nom = self.ah * S * float(np.trapezoid(self.ocv_tab, SOC_PTS))

    def ocv(self, soc):
        return self.S * float(np.interp(np.clip(soc, 0, 1), SOC_PTS, self.ocv_tab))

    def r(self, soc):
        return self.r0 * (1.0 + 0.6 * math.exp(-max(soc, 0) / 0.12))

    def terminal(self, P, soc):
        """terminal voltage and current for battery power P (W)."""
        E, R = self.ocv(soc), self.r(soc)
        disc = E * E - 4 * R * P
        if disc < 0:
            return float("nan"), float("nan")
        V = 0.5 * (E + math.sqrt(disc))
        return V, P / V


def _liion(key, cell, P):
    c = CELLS[cell]
    mass = 6 * P * c["mass_g"] + (60 if P == 2 else 90)
    return Battery(key, f"Li-ion 6S{P}P {cell}", "liion", 6, P, c["ah"], c["r_ohm"], mass, c["i_cont"] * P)


BATTERIES = {
    "liion_6s2p_p45b": _liion("liion_6s2p_p45b", "P45B", 2),
    "liion_6s2p_p50b": _liion("liion_6s2p_p50b", "P50B", 2),
    "liion_6s3p_p45b": _liion("liion_6s3p_p45b", "P45B", 3),
    "liion_6s3p_p50b": _liion("liion_6s3p_p50b", "P50B", 3),
    # LiPo: ~3 mOhm/cell (5 Ah), ~2 mOhm/cell (8 Ah); masses typical 6S 25-35C packs
    "lipo_6s_5000": Battery("lipo_6s_5000", "LiPo 6S 5000", "lipo", 6, 1, 5.0, 0.003, 750, 5.0 * 30),
    "lipo_6s_8000": Battery("lipo_6s_8000", "LiPo 6S 8000", "lipo", 6, 1, 8.0, 0.002, 1150, 8.0 * 25),
}

# ---------------------------------------------------------------------------------------- operating points


def _op_dict(prop, mot, rpm, V, bat, soc, n_motors, p_other):
    T, Psh, Q, eta_p = prop.perf(rpm, V)
    I, Vm = mot.electrical(rpm, Q)
    Pm_in = I * Vm
    Pesc_in = Pm_in / ETA_ESC
    Ptot = n_motors * Pesc_in + p_other
    Vb, Ib = bat.terminal(Ptot, soc)
    duty = Vm / Vb if Vb == Vb else float("nan")
    cu = I**2 * mot.rm_ll * RM_HOT
    iron = mot.io(rpm) * (rpm / mot.kv)
    return {
        "rpm": rpm, "V": V, "thrust_N": T, "thrust_g": T / G * 1000, "shaft_W": Psh, "torque_Nm": Q,
        "eta_prop": eta_p, "I_motor": I, "V_motor": Vm, "P_motor_in": Pm_in, "P_esc_in": Pesc_in,
        "eta_motor": Psh / Pm_in if Pm_in > 0 else 0.0, "throttle": duty, "V_bat": Vb, "I_bat": Ib,
        "P_bat": Ptot, "I_esc_in": Pesc_in / Vb if Vb == Vb else float("nan"),
        "loss_cu_W": cu, "loss_total_W": Pm_in - Psh, "loss_W_per_g": (Pm_in - Psh) / mot.mass_g,
        "J": V / (rpm / 60 * prop.D) if rpm > 0 else 0.0, "pitch_speed": rpm / 60 * prop.pitch_in * IN,
    }


def rpm_for_thrust(prop, T, V):
    lo, hi = 200.0, prop.rpms[-1] * 1.0
    f = lambda r: prop.perf(r, V)[0] - T
    if f(hi) < 0:
        return float("nan")
    # thrust may be negative at low rpm in forward flight -> bracket from lowest rpm with T<target
    return brentq(f, lo, hi, xtol=0.5)


def op_for_thrust(prop, mot, T, V, bat, soc=0.5, n_motors=1, p_other=0.0):
    """Operating point where each of n identical motors makes thrust T (N). p_other: other battery loads (W)."""
    rpm = rpm_for_thrust(prop, T, V)
    if rpm != rpm:
        return None
    return _op_dict(prop, mot, rpm, V, bat, soc, n_motors, p_other)


def op_full_throttle(prop, mot, V, bat, soc=0.5, n_motors=1, p_other=0.0, i_limit=None, enforce_rpm=True):
    """Max-thrust point: full duty, clipped by motor/ESC current limit and APC prop RPM limit.
    p_other may be a callable(Vbat) -> W or a number. Returns op dict with 'limit' field."""
    i_lim = mot.i_max if i_limit is None else i_limit
    Vb = bat.ocv(soc)
    rpm = None
    for _ in range(30):
        Vm = DUTY_MAX * Vb

        def f(r):
            Q = prop.perf(r, V)[2]
            I, vm = mot.electrical(r, Q)
            return vm - Vm
        hi = min(Vm * mot.kv, 60000)
        try:
            rpm_new = brentq(f, 100.0, hi, xtol=0.5)
        except ValueError:
            rpm_new = hi
        po = p_other if not callable(p_other) else 0.0
        op = _op_dict(prop, mot, rpm_new, V, bat, soc, n_motors, po)
        if op["V_bat"] != op["V_bat"]:
            Vb *= 0.95
            continue
        if rpm is not None and abs(rpm_new - rpm) < 1:
            break
        Vb = 0.5 * Vb + 0.5 * op["V_bat"]
        rpm = rpm_new
    limit = "throttle"
    r_op = rpm_new
    # current limit
    Q = prop.perf(r_op, V)[2]
    if mot.electrical(r_op, Q)[0] > i_lim:
        r_op = brentq(lambda r: mot.electrical(r, prop.perf(r, V)[2])[0] - i_lim, 100.0, r_op, xtol=0.5)
        limit = "current"
    if enforce_rpm and r_op > prop.rpm_max:
        r_op = prop.rpm_max
        limit = "prop_rpm"
    op = _op_dict(prop, mot, r_op, V, bat, soc, n_motors, p_other if not callable(p_other) else 0.0)
    op["limit"] = limit
    op["rpm_full_throttle"] = rpm_new
    return op


# ---------------------------------------------------------------------------------------- airframe drag

S_REF = 0.281
AR = 8.0
SPAN = 1.5
CD0_DEFAULT = 0.033
REAR_STOP_CDA = 0.0013    # m^2, stopped rear prop + motor at random angle (aero agent's value)
E_DEFAULT = 0.80
_AERO = None


def _load_aero():
    global _AERO
    if _AERO is not None:
        return _AERO
    path = os.path.join(HERE, "out_aero.json")
    _AERO = {"source": f"parabolic polar CD0={CD0_DEFAULT}, e={E_DEFAULT}, AR={AR}, S={S_REF}"}
    if os.path.exists(path):
        try:
            a = json.load(open(path))
            _AERO = _aero_from_json(a) or _AERO
        except Exception as ex:  # noqa: BLE001
            _AERO["error"] = str(ex)
    return _AERO


def _aero_from_json(a):
    """Drag table D(V) at 2.6 and 3.0 kg from out_aero.json 'polar_vs_speed' (trimmed AeroBuildup incl.
    stopped rear prop, nacelles, misc + allowance). Returns None if the layout isn't recognised."""
    pol = a.get("polar_vs_speed")
    if not pol:
        return None
    tabs = {}
    for key, rows in pol.items():
        m = float(key.replace("kg", ""))
        pts = sorted((r["V"], r["CD"]) for r in rows if r.get("feasible") and "CD" in r)
        if pts:
            tabs[m] = (np.array([p[0] for p in pts]), np.array([p[1] for p in pts]))
    if len(tabs) < 2:
        return None
    vs = a.get("stall", {}).get("cg63", {})
    return {"source": "out_aero.json polar_vs_speed (trimmed, CD vs V at 2.6/3.0 kg; D interpolated in m^2)",
            "tabs": tabs, "Vs": {2.6: vs.get("Vs_2.6kg"), 3.0: vs.get("Vs_3.0kg")},
            "CLmax_trim": vs.get("CLmax_trim")}


def _cd_tab(tab, V):
    Va, CD = tab
    if V >= Va[-1]:
        return float(CD[-1] + (CD[-1] - CD[-2]) / (Va[-1] - Va[-2]) * (V - Va[-1]) * 0.5)
    return float(np.interp(V, Va, CD))


def vstall(mass_kg):
    a = _load_aero()
    clmax = a.get("CLmax_trim") or 1.1
    return math.sqrt(2 * mass_kg * G / (RHO * S_REF * clmax))


def polar_params(cd0=None, e=None):
    """(CD0, k) of the parabolic fallback polar."""
    return (cd0 if cd0 is not None else CD0_DEFAULT), 1.0 / (math.pi * (e or E_DEFAULT) * AR)


def drag(V, mass_kg, cd0=None, e=None, n_load=1.0):
    """Airframe drag (N) in level flight (rear prop stopped). Uses out_aero.json if present unless cd0/e
    are given (then the parabolic polar CD0 + CL^2/(pi e AR) + stopped-rear-prop CdA 0.0013 m^2)."""
    a = _load_aero()
    q = 0.5 * RHO * V * V
    if cd0 is None and e is None and "tabs" in a and n_load == 1.0:
        (m0, t0), (m1, t1) = sorted(a["tabs"].items())
        V_ = max(V, max(t0[0][0], t1[0][0]))
        D0 = q * S_REF * _cd_tab(t0, V_)
        D1 = q * S_REF * _cd_tab(t1, V_)
        if V < V_:      # below the table: parabolic-like growth of induced drag
            D0 *= (V_ / V) ** 2; D1 *= (V_ / V) ** 2
        return D0 + (D1 - D0) * (mass_kg**2 - m0**2) / (m1**2 - m0**2)
    cd0_, k = polar_params(cd0, e)
    CL = n_load * mass_kg * G / (q * S_REF)
    # parabolic cases: add the stopped rear prop (random angle) explicitly; out_aero.json already has it
    return q * S_REF * (cd0_ + k * CL * CL) + q * REAR_STOP_CDA
