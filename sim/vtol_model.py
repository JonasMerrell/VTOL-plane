"""6-DOF flight model of the 1.5 m tilt-rotor tricopter VTOL (ArduPilot Q_FRAME_CLASS=7, Q_TILT_TYPE=2).

Frames
    Geometry (params.json): origin wing-root LE, +X aft, +Y right, +Z up, mm.
    Body (this file):       FRD, origin at the CG, metres:  x_b = -(X-Xcg), y_b = Y, z_b = -(Z-Zcg).
    Earth:                  NED.
Tilt convention: tau = angle of the front thrust axis from the body x axis in the x-z plane,
    0 deg = thrust forward (cruise), 90 deg = thrust straight up (hover), >90 = tilted back.
    Thrust direction d(tau) = (cos tau, 0, -sin tau).  ArduPilot's tilt (0=up, 90=fwd) = 90 - tau.

Components
    * rotors: APC PER3 tables Ct(J,rpm), Cp(J,rpm) on the axial inflow, Glauert induced velocity with
      edgewise flow, in-plane "H" force (ram drag of the disc mass flow), motor first-order lag on rpm,
      rpm ceiling from the motor/ESC/battery model (Kv, Rm, I0, current limit, pack sag),
      gyroscopic + spin-up torques, prop torque reaction.
    * tilt servos: software rate limit (in the controller), mechanical rate limit 300 deg/s
      (90 deg / 0.3 s), first-order lag, mechanical range.
    * aero: whole-aircraft coefficient table from the aero agent's AeroBuildup model
      (sim/aero_coeffs.json, extracted by extract_aero.py) with a smooth stall blend to a flat-plate
      model valid through +-180 deg, lateral derivatives, rate damping, control-surface derivatives;
      plus prop-wash increments on the wing panels behind the front props.
"""
from __future__ import annotations

import json
import os
from dataclasses import dataclass, field

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
G = 9.80665
RHO = 1.225
D2R = np.pi / 180


def load_json(*p):
    with open(os.path.join(ROOT, *p)) as f:
        return json.load(f)


# ----------------------------------------------------------------------------------------------
# Propeller tables
class PropTable:
    """APC PER3 *.dat -> Ct(J, rpm), Cp(J, rpm) bilinear lookup."""

    def __init__(self, path, diameter_in=10.0, ct_static=0.9, cp_static=1.08, fade_J=0.5):
        # static correction as used by the propulsion agent (APC PER3 over-predicts static thrust)
        self.ct_static, self.cp_static, self.fade_J = ct_static, cp_static, fade_J
        self.D = diameter_in * 0.0254
        tables = {}
        rpm = None
        with open(path) as f:
            for line in f:
                s = line.split()
                if "PROP RPM" in line:
                    rpm = float(s[-1])
                    tables[rpm] = []
                    continue
                if rpm is None or len(s) < 5:
                    continue
                try:
                    vals = [float(x) for x in s[:5]]
                except ValueError:
                    continue
                tables[rpm].append((vals[1], vals[3], vals[4]))
        self.rpms = np.array(sorted(r for r in tables if len(tables[r]) > 5))
        # common J grid: 0..Jmax of the shortest table, then extended to windmill with linear tail
        self.J = np.linspace(0.0, 1.0, 101)
        ct, cp = [], []
        for r in self.rpms:
            a = np.array(tables[r])
            j, c_t, c_p = a[:, 0], a[:, 1], a[:, 2]
            # extend beyond table end linearly (windmilling) using last two points
            sl_t = (c_t[-1] - c_t[-2]) / (j[-1] - j[-2])
            sl_p = (c_p[-1] - c_p[-2]) / (j[-1] - j[-2])
            ext_t = np.where(self.J > j[-1], c_t[-1] + sl_t * (self.J - j[-1]), np.interp(self.J, j, c_t))
            ext_p = np.where(self.J > j[-1], c_p[-1] + sl_p * (self.J - j[-1]), np.interp(self.J, j, c_p))
            ct.append(np.maximum(ext_t, -0.05))
            cp.append(np.maximum(ext_p, -0.03))
        self.CT = np.array(ct)
        self.CP = np.array(cp)
        self.dJ = self.J[1] - self.J[0]

    def coeffs(self, J, rpm):
        rpm = min(max(rpm, self.rpms[0]), self.rpms[-1])
        k = int(np.searchsorted(self.rpms, rpm) - 1)
        k = min(max(k, 0), len(self.rpms) - 2)
        wr = (rpm - self.rpms[k]) / (self.rpms[k + 1] - self.rpms[k])
        if J < 0.0:
            # descending into own wake: mild thrust increase, no vortex-ring model
            Jc = 0.0
        else:
            Jc = min(J, self.J[-1] - 1e-9)
        i = int(Jc / self.dJ)
        wj = (Jc - self.J[i]) / self.dJ
        def bil(T):
            a = T[k, i] * (1 - wj) + T[k, i + 1] * wj
            b = T[k + 1, i] * (1 - wj) + T[k + 1, i + 1] * wj
            return a * (1 - wr) + b * wr
        ct, cp = bil(self.CT), bil(self.CP)
        if J < 0.0:
            ct = ct * (1 - 0.3 * max(J, -0.3))
        f = min(max(J / self.fade_J, 0.0), 1.0)
        ct *= self.ct_static + (1 - self.ct_static) * f
        cp *= self.cp_static + (1 - self.cp_static) * f
        return ct, cp


# ----------------------------------------------------------------------------------------------
@dataclass
class MotorSpec:
    name: str = "XRotor 2812 900KV (analysis/out_propulsion.json recommendation)"
    kv: float = 900.0
    rm: float = 0.078          # 0.0639 line-line x1.14 hot + 5 mOhm leads/FETs (as propulsion agent)
    i0: float = 1.5
    i_limit: float = 49.6      # motor max current (~10 s rating) used as authority ceiling [A]
    tau: float = 0.040         # rpm time constant [s]
    J_rot: float = 1.2e-4      # prop (10" ~20 g) + bell rotational inertia [kg m^2]
    mass_pod: float = 0.125    # tilting mass: motor 83 g + prop 20 g + mount 20 g [kg]


@dataclass
class Config:
    mass: float = 2.6
    prop_file: str = "PER3_10x8E.dat"
    prop_in: float = 10.0
    rear_prop_file: str = "PER3_12x6E.dat"
    rear_prop_in: float = 12.0
    motor: MotorSpec = field(default_factory=MotorSpec)
    rear_motor: MotorSpec = field(default_factory=lambda: MotorSpec(J_rot=2.0e-4, mass_pod=0.0))
    cells: int = 6
    v_cell: float = 3.7        # loaded-rest Li-ion cell voltage [V]
    r_pack: float = 0.050      # 6S2P 21700 pack + wiring [ohm]
    cg_dx_mm: float = 0.0      # CG shift (+aft) relative to params cg_target_x
    cg_z_mm: float = -15.0
    # front pod geometry relative to the tilt pivot (motor-only tilt)
    e_thrust_mm: float = 0.0   # perpendicular thrust-line offset from pivot (v0.3: axis passes through pivot)
    h_axial_mm: float = 76.0   # pivot -> prop plane along thrust axis
    r_podcg_ax_mm: float = 50.0  # pivot -> motor+prop CG along thrust axis (mass_cg: motor at 50, prop at 76)
    tilt_min: float = 0.0      # mechanical tilt range [deg, tau convention]: 0..105 (prop/nacelle clearance)
    tilt_max: float = 105.0
    tilt_gear: float = 1.5     # KST X10 z16 pinion -> z24 sector on the tilt head
    tilt_servo_rate: float = 330.0  # deg/s at the pivot: X10 ~0.12 s/60 deg at 7.2 V (estimate) / 1.5
    tilt_servo_tau: float = 0.03
    surf_tau: float = 0.03
    surf_rate: float = 400.0
    surf_max: float = 25.0      # deg
    # rotation: +1 = spin vector along +thrust axis d (CCW seen from behind the disc looking along d)
    spin_L: int = +1
    spin_R: int = -1
    spin_B: int = +1
    kH: float = 0.30            # in-plane force factor (fraction of disc mass flow x in-plane speed)
    wash_k: float = 1.5         # slipstream velocity at the wing = V + wash_k * v_i
    use_asb_table: bool = True
    wind_ned: np.ndarray = field(default_factory=lambda: np.zeros(3))


# ----------------------------------------------------------------------------------------------
def _import_mass_cg():
    import importlib.util
    spec = importlib.util.spec_from_file_location("mass_cg", os.path.join(ROOT, "design", "mass_cg.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _spread_y(name, P):
    """mass_cg.py lists items at y=0 (it only needs x/z). For Ixx/Izz assign spanwise positions:
    returns a list of (fraction, y_mm)."""
    n = name.lower()
    ym = P["front_motors"]["y"]
    b2 = P["wing"]["span"] / 2
    if n.startswith("wing panels"):      # area-weighted strips over |y| 46..750
        ys = np.linspace(46, b2, 15)
        yc = 0.5 * (ys[1:] + ys[:-1])
        ch = P["wing"]["root_chord"] - (P["wing"]["root_chord"] - P["wing"]["tip_chord"]) * yc / b2
        w = ch / ch.sum() / 2
        return [(wi, s * y) for wi, y in zip(w, yc) for s in (1, -1)]
    if n.startswith("main spar"):
        return [(0.25, s * y) for y in (112, 337) for s in (1, -1)]
    if n.startswith("outer spars"):
        return [(0.5, s * 530) for s in (1, -1)]
    if n.startswith("aileron servos"):
        return [(0.5, s * 450) for s in (1, -1)]
    if any(n.startswith(k) for k in ("front motors", "front props", "front escs", "tilt servos",
                                     "tilt pods", "esc + servo covers", "tilt heads", "tilt shafts")):
        return [(0.5, s * ym) for s in (1, -1)]
    if n.startswith("h-stab"):
        return [(0.5, s * 100) for s in (1, -1)]
    if n.startswith("landing skids"):
        return [(0.5, s * 150) for s in (1, -1)]
    return [(1.0, 0.0)]


def mass_properties(P, mass_kg, battery=None):
    """Itemised mass/CG from design/mass_cg.py (empty ~1.46 kg).  The battery sits where mass_cg puts it
    for CG x = cg_target_x; any mass above empty+battery up to mass_kg is payload at the target CG.
    Front motors/props are taken in the hover position (pod rotated 90 deg about the pivot)."""
    mc = _import_mass_cg()
    battery = battery or ("6S2P P50B 21700" if mass_kg < 2.8 else "6S3P P50B 21700")
    me, xe, ze = mc.cg(mc.ITEMS)
    mb = mc.BATTS[battery]
    tgt = P["cg_target_x"]
    xb = (tgt * (me + mb) - xe * me) / mb
    pts = []
    px = P["front_motors"]["pivot_x"]
    for name, m, x, y, z in mc.ITEMS:
        if name.startswith(("front motors", "front props")):   # hover: axis vertical through the pivot
            z, x = z + (px - x), px
        for f, yy in _spread_y(name, P):
            pts.append((m * f, x, yy, z))
    pts.append((mb, xb, 0.0, mc.BATT_Z))
    extra = mass_kg * 1e3 - me - mb
    if extra > 0:
        pts.append((extra, tgt, 0.0, -15.0))
    a = np.array(pts, float)
    m = a[:, 0] / 1e3
    xyz = a[:, 1:] / 1e3
    M = m.sum()
    cg = (m[:, None] * xyz).sum(0) / M
    r = xyz - cg
    k = 1.05   # self-inertia of distributed parts (panels, boom, shell)
    Ixx = (m * (r[:, 1] ** 2 + r[:, 2] ** 2)).sum() * k
    Iyy = (m * (r[:, 0] ** 2 + r[:, 2] ** 2)).sum() * k
    Izz = (m * (r[:, 0] ** 2 + r[:, 1] ** 2)).sum() * k
    Ixz = (m * r[:, 0] * r[:, 2]).sum()
    return dict(mass=M, empty_g=me, battery=battery, battery_x_mm=xb, payload_g=max(extra, 0.0),
                cg_mm=(cg * 1e3).tolist(), Ixx=Ixx, Iyy=Iyy, Izz=Izz, Ixz=Ixz,
                source="design/mass_cg.py ITEMS (+ spanwise spread for Ixx/Izz, fronts in hover position)")


# ----------------------------------------------------------------------------------------------
class Aero:
    """Whole-aircraft aero coefficients (body FRD, standard signs):
    da>0 -> roll right, de>0 (TE down) -> nose down, dr>0 (TE right) -> nose right."""

    def __init__(self, cfg: Config, geom):
        self.S, self.c, self.b = geom["S"], geom["c"], geom["b"]
        path = os.path.join(HERE, "aero_coeffs.json")
        if cfg.use_asb_table and os.path.exists(path):
            A = json.load(open(path))
            sw = A["alpha_sweep"]
            self.src = A["source"]
            self.a_tab = np.array(sw["alpha_deg"]) * D2R
            self.CL_tab = np.array(sw["CL"])
            self.CD_tab = np.array(sw["CD"])
            self.Cm_tab = np.array(sw["Cm"])
            st = A["stab_alpha2"]
            self.CL_de, self.Cm_de = A["d_de"]["CL"], A["d_de"]["Cm"]
            self.Cl_da, self.Cn_da = -A["d_da"]["Cl"], -A["d_da"]["Cn"]   # asb +da = roll left
            self.CY_dr, self.Cn_dr, self.Cl_dr = A["d_dr"]["CY"], A["d_dr"]["Cn"], A["d_dr"]["Cl"]
            self.CYb, self.Clb, self.Cnb = st["CYb"], st["Clb"], st["Cnb"]
            self.Clp, self.Cnp, self.Clr, self.Cnr = st["Clp"], st["Cnp"], st["Clr"], st["Cnr"]
            self.Cmq, self.CLq = st["Cmq"], st["CLq"]
            self.CYp, self.CYr = st.get("CYp", 0.0), st.get("CYr", 0.0)
        else:  # textbook fallback: CD0 0.032, e 0.8, SM 10 %, Vh 0.5
            self.src = "fallback textbook model"
            AR = self.b ** 2 / self.S
            a = np.radians(np.arange(-8, 19, 2.0))
            CLa = 2 * np.pi * AR / (2 + np.sqrt(AR ** 2 + 4))
            CL = np.clip(CLa * (a + 2.6 * D2R), -0.6, 1.2)
            self.a_tab, self.CL_tab = a, CL
            self.CD_tab = 0.032 + CL ** 2 / (np.pi * 0.8 * AR)
            self.Cm_tab = 0.0 - 0.10 * (CL - 0.3)
            self.CL_de, self.Cm_de = 0.45, -1.9
            self.Cl_da, self.Cn_da = 0.45, -0.02
            self.CY_dr, self.Cn_dr, self.Cl_dr = -0.25, 0.12, 0.01
            self.CYb, self.Clb, self.Cnb = -0.2, -0.03, 0.07
            self.Clp, self.Cnp, self.Clr, self.Cnr = -0.55, -0.08, 0.12, -0.09
            self.Cmq, self.CLq = -15.0, 4.0
            self.CYp = self.CYr = 0.0
        # flat-plate / high-alpha model
        self.S_side = 0.12      # m^2 projected side area (pod 0.08, fin 0.018, boom, nacelles)
        self.CN90 = 1.15        # whole-aircraft normal-force coefficient at 90 deg (wing+tail planform)
        self.Cm90 = -0.45       # nose-down moment at 90 deg (H-tail planform aft of CG)
        self.Cn90 = 0.05        # weathervane at 90 deg sideslip (fin flat plate)

    def _tab(self, a):
        aa = min(max(a, self.a_tab[0]), self.a_tab[-1])
        return (np.interp(aa, self.a_tab, self.CL_tab), np.interp(aa, self.a_tab, self.CD_tab),
                np.interp(aa, self.a_tab, self.Cm_tab))

    def coeffs(self, alpha, beta, phat, qhat, rhat, da, de, dr):
        # stall blend on alpha (positive stall ~13 deg, negative ~ -9 deg)
        sp = 1 / (1 + np.exp(-(alpha - 14.5 * D2R) / (1.8 * D2R)))
        sn = 1 / (1 + np.exp((alpha + 10 * D2R) / (1.8 * D2R)))
        sig = min(1.0, sp + sn)
        CLt, CDt, Cmt = self._tab(alpha)
        sa, ca = np.sin(alpha), np.cos(alpha)
        CN = self.CN90 * sa
        CL_fp = CN * ca
        CD_fp = 0.035 + CN * sa
        Cm_fp = self.Cm90 * sa
        CL = (1 - sig) * CLt + sig * CL_fp + self.CL_de * de + self.CLq * qhat
        CD = (1 - sig) * CDt + sig * CD_fp + 0.6 * abs(de) * 0.05 + 0.02 * (abs(da) + abs(dr))
        Cm = (1 - sig) * Cmt + sig * Cm_fp + self.Cm_de * de * (1 - 0.5 * sig) + self.Cmq * qhat
        # lateral: linear derivatives, blended to flat plate for large sideslip
        sb = 1 / (1 + np.exp(-(abs(beta) - 25 * D2R) / (4 * D2R)))
        CY = (1 - sb) * self.CYb * beta - sb * (self.S_side / self.S) * np.sin(beta) * abs(np.sin(beta)) * 1.1 \
            + self.CY_dr * dr + self.CYp * phat + self.CYr * rhat
        Cl = (1 - sb) * self.Clb * beta + self.Clp * phat + self.Clr * rhat + self.Cl_da * da + self.Cl_dr * dr
        Cn = (1 - sb) * self.Cnb * beta + sb * self.Cn90 * np.sin(beta) + self.Cnp * phat + self.Cnr * rhat \
            + self.Cn_da * da + self.Cn_dr * dr
        # reverse flow (|alpha|>90): control surfaces lose most effectiveness, already via (1-sig)
        return CL, CD, CY, Cl, Cm, Cn

    def wing_section_CL(self, a):
        """Lift curve of the (blown) wing panel alone: 3D-ish slope, zero lift at -2.6 deg, stall 13."""
        s = 1 / (1 + np.exp(-(abs(a) - 13 * D2R) / (1.5 * D2R)))
        lin = 4.6 * (a + 2.6 * D2R)
        return (1 - s) * lin + s * 1.1 * np.sin(2 * a) * 0.9, 0.012 + (1 - s) * 0.02 * lin ** 2 + s * 1.1 * np.sin(a) ** 2


# ----------------------------------------------------------------------------------------------
def quat_to_dcm(q):
    """Body->NED rotation matrix from quaternion (w,x,y,z)."""
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def euler_to_quat(phi, theta, psi):
    cr, sr = np.cos(phi / 2), np.sin(phi / 2)
    cp, sp = np.cos(theta / 2), np.sin(theta / 2)
    cy, sy = np.cos(psi / 2), np.sin(psi / 2)
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def quat_to_euler(q):
    w, x, y, z = q
    phi = np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    theta = np.arcsin(np.clip(2 * (w * y - z * x), -1, 1))
    psi = np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return phi, theta, psi


def cross(a, b):
    """Fast 3-vector cross product (np.cross is slow for single vectors)."""
    return np.array([a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]])


def tdir(tau_deg):
    t = tau_deg * D2R
    return np.array([np.cos(t), 0.0, -np.sin(t)])


def tdir_dtau(tau_deg):
    t = tau_deg * D2R
    return np.array([-np.sin(t), 0.0, -np.cos(t)])  # per rad


def tperp(tau_deg):
    t = tau_deg * D2R
    return np.array([np.sin(t), 0.0, np.cos(t)])


# ----------------------------------------------------------------------------------------------
class Vehicle:
    """Model container.  State x = [pN,pE,pD, u,v,w, qw,qx,qy,qz, p,q,r] (13).
    Actuator state (discrete, updated with exact first-order steps): n[3] rev/s (L,R,B),
    tilt[2] deg (L,R), surf[3] rad (da,de,dr)."""

    def __init__(self, cfg: Config | None = None):
        self.cfg = cfg = cfg or Config()
        P = load_json("design", "params.json")
        self.P = P
        try:
            pr = load_json("analysis", "out_propulsion.json")
            self.propulsion_src = "analysis/out_propulsion.json: XRotor 2812 900KV, APC 10x8E front / 12x6E rear (motor constants copied into MotorSpec defaults)"
            self.propulsion_json = pr
        except Exception:
            self.propulsion_src = "out_propulsion.json absent; using MotorSpec defaults (2812 900KV, 10x8E/12x6E)"
            self.propulsion_json = None
        self.prop = PropTable(os.path.join(ROOT, "data", "apc", cfg.prop_file), cfg.prop_in)
        self.prop_rear = PropTable(os.path.join(ROOT, "data", "apc", cfg.rear_prop_file), cfg.rear_prop_in)
        self.D = self.prop.D
        self.D_rear = self.prop_rear.D
        self.A_disc = np.pi * self.D ** 2 / 4
        self.A_disc_rear = np.pi * self.D_rear ** 2 / 4
        w = P["wing"]
        b, cr, ct = w["span"] / 1e3, w["root_chord"] / 1e3, w["tip_chord"] / 1e3
        lam = ct / cr
        S = b * (cr + ct) / 2
        mac = 2 / 3 * cr * (1 + lam + lam ** 2) / (1 + lam)
        self.geom = dict(S=S, c=mac, b=b)
        self.aero = Aero(cfg, self.geom)
        # mass properties
        mp = mass_properties(P, cfg.mass)
        self.mp = mp
        self.m = cfg.mass
        I = np.array([[mp["Ixx"], 0, -mp["Ixz"]], [0, mp["Iyy"], 0], [-mp["Ixz"], 0, mp["Izz"]]])
        self.I = I
        self.Iinv = np.linalg.inv(I)
        # positions (body FRD, m)
        self.Xcg = P["cg_target_x"] + cfg.cg_dx_mm
        Zcg = cfg.cg_z_mm
        fm = P["front_motors"]
        def b_(X, Y, Z):
            return np.array([-(X - self.Xcg) / 1e3, Y / 1e3, -(Z - Zcg) / 1e3])
        self.pivot = [b_(fm["pivot_x"], -fm["y"], fm.get("pivot_z", 0)), b_(fm["pivot_x"], fm["y"], fm.get("pivot_z", 0))]
        self.r_rear = b_(P["rear_motor"]["x"], 0, 90.0)
        self.r_wing_ac = b_(0.25 * cr, 0, 0)
        self.y_front = fm["y"] / 1e3
        self.spins = np.array([cfg.spin_L, cfg.spin_R, cfg.spin_B], float)
        self.e = cfg.e_thrust_mm / 1e3
        self.h_ax = cfg.h_axial_mm / 1e3
        self.r_podcg = cfg.r_podcg_ax_mm / 1e3
        self.I_pod = cfg.motor.mass_pod * (self.r_podcg ** 2 + self.e ** 2) + 1.5e-4
        self.c_wing_at_motor = cr - (cr - ct) * fm["y"] / 1e3 / (b / 2)
        self._build_motor_tables()
        ct0, cp0 = self.prop.coeffs(0.0, 7000)
        self.cq_over_ct = cp0 / (2 * np.pi * ct0) * self.D   # hover torque/thrust [m]
        ct0, cp0 = self.prop_rear.coeffs(0.0, 6000)
        self.cq_over_ct_rear = cp0 / (2 * np.pi * ct0) * self.D_rear

    # ---------------- motor / ESC / battery ----------------
    def v_pack_oc(self):
        return self.cfg.cells * self.cfg.v_cell

    def pk(self, key):
        return (self.prop, self.D, self.A_disc) if key == "front" else (self.prop_rear, self.D_rear, self.A_disc_rear)

    def q_prop(self, n, Vax, key="front"):
        prop, D, _ = self.pk(key)
        J = Vax / max(n * D, 1e-3)
        ct, cp = prop.coeffs(J, n * 60)
        return cp / (2 * np.pi) * RHO * n * n * D ** 5, ct * RHO * n * n * D ** 4

    def n_max_solve(self, Vax, Vbat, ms: MotorSpec, key="front"):
        """Max rev/s at full throttle limited by back-EMF and by the ESC current limit."""
        kt = 60 / (2 * np.pi * ms.kv)
        lo, hi = 1.0, Vbat * ms.kv / 60
        for _ in range(40):
            n = 0.5 * (lo + hi)
            I = (Vbat - 60 * n / ms.kv) / ms.rm
            Ilim = min(I, ms.i_limit)
            Qm = kt * (Ilim - ms.i0)
            Qp, _ = self.q_prop(n, Vax, key)
            if Qm > Qp:
                lo = n
            else:
                hi = n
        return 0.5 * (lo + hi)

    def _build_motor_tables(self):
        self.tab_vax = np.linspace(-10, 50, 31)
        self.tab_vb = np.linspace(17.0, 26.0, 10)
        self.tab_nmax = {}
        for key, ms in (("front", self.cfg.motor), ("rear", self.cfg.rear_motor)):
            t = np.zeros((len(self.tab_vax), len(self.tab_vb)))
            for i, va in enumerate(self.tab_vax):
                for j, vb in enumerate(self.tab_vb):
                    t[i, j] = self.n_max_solve(va, vb, ms, key)
            self.tab_nmax[key] = t

    def n_max(self, Vax, Vbat, key="front"):
        t = self.tab_nmax[key]
        x = np.clip((Vax - self.tab_vax[0]) / (self.tab_vax[1] - self.tab_vax[0]), 0, len(self.tab_vax) - 1.0001)
        y = np.clip((Vbat - self.tab_vb[0]) / (self.tab_vb[1] - self.tab_vb[0]), 0, len(self.tab_vb) - 1.0001)
        i, j = int(x), int(y)
        fx, fy = x - i, y - j
        return (t[i, j] * (1 - fx) * (1 - fy) + t[i + 1, j] * fx * (1 - fy) + t[i, j + 1] * (1 - fx) * fy
                + t[i + 1, j + 1] * fx * fy)

    def motor_electrical(self, n, Q, Vbat, ms: MotorSpec):
        kt = 60 / (2 * np.pi * ms.kv)
        I = max(Q, 0) / kt + ms.i0 * (n > 1)
        u = min(1.0, (60 * n / ms.kv + I * ms.rm) / max(Vbat, 1))
        return I, u, u * I / 0.96   # phase current, duty, battery current (ESC 96 %)

    def n_for_thrust(self, T, Vax, n_guess=150.0, key="front"):
        """Invert thrust -> rev/s at given axial inflow (3 fixed-point iterations)."""
        if T <= 0:
            return 0.0
        prop, D, _ = self.pk(key)
        n = max(n_guess, 30.0)
        for _ in range(3):
            J = Vax / (n * D)
            ct, _ = prop.coeffs(J, n * 60)
            ct = max(ct, 0.01)
            n = np.sqrt(T / (ct * RHO * D ** 4))
        return n

    # ---------------- rotor forces ----------------
    def rotor(self, n, d, u_air_hub, key="front"):
        """Return thrust vector force, H force, aero torque magnitude Q, thrust T, induced v_i, Vax."""
        Vax = -float(u_air_hub @ d)
        vip_vec = u_air_hub + Vax * d
        Vip = float(np.linalg.norm(vip_vec))
        if n < 1.0:
            # stopped/windmilling prop: drag only (rear prop in cruise is modelled in airframe CD)
            return np.zeros(3), np.zeros(3), 0.0, 0.0, 0.0, Vax
        prop, D, A = self.pk(key)
        J = Vax / (n * D)
        ct, cp = prop.coeffs(J, n * 60)
        mu = Vip / (np.pi * n * D)
        T = ct * RHO * n * n * D ** 4 * (1 + 0.5 * mu * mu)
        Q = cp / (2 * np.pi) * RHO * n * n * D ** 5 * (1 + 0.5 * mu * mu)
        # induced velocity (Glauert) -- only for wash / H force
        vi = np.sqrt(max(T, 0) / (2 * RHO * A)) if T > 0 else 0.0
        for _ in range(4):
            Vt = np.sqrt((max(Vax, 0) + vi) ** 2 + Vip ** 2)
            vi = max(T, 0) / (2 * RHO * A * max(Vt, 0.5))
        mdot = RHO * A * np.sqrt((max(Vax, 0) + vi) ** 2 + Vip ** 2)
        H = self.cfg.kH * mdot * vip_vec
        return T * d, H, Q, T, vi, Vax

    # ---------------- full derivative ----------------
    def forces_moments(self, x, act, wind_ned, out=None):
        """Return (F_body, M_body, aux).  act = dict(n[3], tilt[2], tilt_rate[2], surf[3], ndot[3])."""
        cfg = self.cfg
        vb = x[3:6]
        q = x[6:10]
        w = x[10:13]
        C = quat_to_dcm(q)
        wind_b = C.T @ wind_ned
        u_air = wind_b - vb               # air velocity relative to aircraft (at CG)
        F = np.zeros(3)
        M = np.zeros(3)
        Vair = float(np.linalg.norm(u_air))
        aux = {}
        # -------- rotors --------
        T_all, Q_all, Vax_all, vi_all = np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3)
        H_all = []
        dirs, hubs = [], []
        for i in range(3):
            if i < 2:
                tau = act["tilt"][i]
                d = tdir(tau)
                hub = self.pivot[i] + self.h_ax * d + self.e * tperp(tau)
            else:
                d = np.array([0.0, 0.0, -1.0])
                hub = self.r_rear
            u_hub = u_air - cross(w, hub)
            Tv, H, Qa, T, vi, Vax = self.rotor(act["n"][i], d, u_hub, "front" if i < 2 else "rear")
            Jr = (self.cfg.motor if i < 2 else self.cfg.rear_motor).J_rot
            s = self.spins[i]
            Ff = Tv + H
            F += Ff
            M += cross(hub, Ff)
            M += -s * Qa * d                       # prop aero torque reaction (through motor)
            h = Jr * 2 * np.pi * act["n"][i] * s * d
            # gyroscopic: - w x h ; spin-up and tilt-induced change of h
            M += -cross(w, h)
            M += -Jr * 2 * np.pi * act["ndot"][i] * s * d
            if i < 2:
                M += -self.cfg.motor.J_rot * 2 * np.pi * act["n"][i] * s * tdir_dtau(act["tilt"][i]) * act["tilt_rate"][i] * D2R
            T_all[i], Q_all[i], Vax_all[i], vi_all[i] = T, Qa, Vax, vi
            H_all.append(H)
            dirs.append(d)
            hubs.append(hub)
        # -------- airframe aero --------
        da, de, dr = act["surf"]
        if Vair > 0.3:
            ua = -u_air                            # aircraft velocity relative to air
            alpha = np.arctan2(ua[2], ua[0])
            beta = np.arcsin(np.clip(ua[1] / Vair, -1, 1))
            qd = 0.5 * RHO * Vair ** 2
            Vs = max(Vair, 1.0)
            b, c, S = self.geom["b"], self.geom["c"], self.geom["S"]
            CL, CD, CY, Cl, Cm, Cn = self.aero.coeffs(alpha, beta, w[0] * b / (2 * Vs), w[1] * c / (2 * Vs),
                                                      w[2] * b / (2 * Vs), da, de, dr)
            # Longitudinal (lift/drag/pitch) act on the flow component in the aircraft x-z plane
            # (strip/crossflow idea: spanwise flow makes no lift); lateral terms use full q.
            Vxz2 = ua[0] ** 2 + ua[2] ** 2
            qxz = 0.5 * RHO * Vxz2
            ca, sa = np.cos(alpha), np.sin(alpha)
            Fa = np.array([qxz * S * (-CD * ca + CL * sa), qd * S * CY, qxz * S * (-CD * sa - CL * ca)])
            Ma = np.array([qd * S * b * Cl, qxz * S * c * Cm, qd * S * b * Cn])
            F += Fa
            M += Ma
            aux.update(alpha=alpha, beta=beta, CL=CL, qbar=qd)
        else:
            aux.update(alpha=0.0, beta=0.0, CL=0.0, qbar=0.0)
        # -------- prop-wash increment on the wing behind each front prop --------
        dL_tot = 0.0
        aux_Vax = Vax_all
        for i in range(2):
            d = dirs[i]
            if T_all[i] <= 0.5:
                continue
            ws = u_air + self.cfg.wash_k * vi_all[i] * (-d)
            if ws[0] > -0.5:                       # slipstream not moving aft -> misses the wing
                continue
            hub = hubs[i]
            dx = hub[0] - self.r_wing_ac[0]
            zc = hub[2] + dx * ws[2] / (-ws[0])
            rs = 0.42 * self.D
            hit = float(np.clip(1.0 - abs(zc - self.r_wing_ac[2]) / (rs + 0.03), 0.0, 1.0))
            if hit <= 0:
                continue
            Sb = 2 * rs * self.c_wing_at_motor * hit
            # lift/drag on the blown panel with slipstream minus the same panel in freestream
            dF = np.zeros(3)
            for vel, sign in ((ws, 1.0), (u_air, -1.0)):
                V2 = vel[0] ** 2 + vel[2] ** 2
                if V2 < 0.25:
                    continue
                a = np.arctan2(-vel[2], -vel[0])
                cl, cd = self.aero.wing_section_CL(a)
                qd = 0.5 * RHO * V2
                ca_, sa_ = np.cos(a), np.sin(a)
                # lift perpendicular to local flow (up), drag along flow
                dF += sign * qd * Sb * np.array([-cd * ca_ + cl * sa_, 0.0, -cd * sa_ - cl * ca_])
            # momentum cap: the wing can at most turn the intercepted slipstream parallel to its chord,
            # so |dFz| <= mdot_hit * |w_z| (and likewise for the x component of the blown increment)
            mdot_hit = RHO * self.A_disc * (max(aux_Vax[i], 0.0) + vi_all[i]) * hit
            capz = mdot_hit * abs(ws[2]) + 0.5 * RHO * Sb * u_air[0] ** 2 * 0.3
            capx = mdot_hit * self.cfg.wash_k * vi_all[i]
            dF[2] = np.clip(dF[2], -capz, capz)
            dF[0] = np.clip(dF[0], -capx, capx)
            r = np.array([self.r_wing_ac[0], self.pivot[i][1], self.r_wing_ac[2]])
            F += dF
            M += cross(r, dF)
            dL_tot += -dF[2]
        aux["blown_dL"] = dL_tot
        aux.update(T=T_all, Q=Q_all, Vax=Vax_all, vi=vi_all, H=H_all, dirs=dirs, hubs=hubs, Vair=Vair, C=C)
        return F, M, aux

    def deriv(self, x, act, wind_ned):
        F, M, aux = self.forces_moments(x, act, wind_ned)
        vb, q, w = x[3:6], x[6:10], x[10:13]
        C = aux["C"]
        g_b = C.T @ np.array([0, 0, G])
        vdot = F / self.m + g_b - cross(w, vb)
        hsum = np.zeros(3)  # rotor h already handled as moment terms
        wdot = self.Iinv @ (M - cross(w, self.I @ w + hsum))
        pdot = C @ vb
        qw, qx, qy, qz = q
        p_, q_, r_ = w
        qdot = 0.5 * np.array([-qx * p_ - qy * q_ - qz * r_, qw * p_ + qy * r_ - qz * q_,
                               qw * q_ - qx * r_ + qz * p_, qw * r_ + qx * q_ - qy * p_])
        aux["F"] = F
        aux["M"] = M
        aux["spec_force"] = F / self.m
        return np.concatenate([pdot, vdot, qdot, wdot]), aux

    # ---------------- tilt-servo hinge torque ----------------
    def servo_torque(self, i, x, act, aux, wdot, tilt_acc):
        """Torque [N m] the tilt servo i must deliver about the pivot (body +y axis; + = tilting aft/up)."""
        tau = act["tilt"][i]
        d, pp = tdir(tau), tperp(tau)
        w = x[10:13]
        r_hub = self.h_ax * d + self.e * pp           # relative to pivot
        r_cg = self.r_podcg * d + self.e * pp
        Fp = aux["T"][i] * d + aux["H"][i]
        M_ext = cross(r_hub, Fp)
        # inertial + gravity on pod: specific force at the pivot
        f_piv = aux["spec_force"] + cross(wdot, self.pivot[i]) + cross(w, cross(w, self.pivot[i]))
        M_ext += cross(r_cg, -self.cfg.motor.mass_pod * f_piv)
        h = self.cfg.motor.J_rot * 2 * np.pi * act["n"][i] * self.spins[i] * d
        M_ext += -cross(w, h)
        # servo torque = I_pod*(q_dot + tilt_acc) - external moments (y component)
        return self.I_pod * (wdot[1] + tilt_acc * D2R) - M_ext[1]
