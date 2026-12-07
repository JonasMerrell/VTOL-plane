"""Tilt-motor nacelle: rotor inertia, gyroscopic & thrust moments during fast tilt (load case d),
nacelle-to-wing joint loads and hard-point sizing (saddle, ribs, anti-rotation rod, bolts, tilt shaft).
Writes analysis/out_structures_nacelle.json.

Run:  python3 analysis/structures_nacelle.py
"""
import os, re
import numpy as np
import structures_common as sc
import structures_wing as sw

APC = os.path.join(sc.ROOT, "data", "apc", "PER3_10x8E.dat")   # front prop APC 10x8E


def apc_static(path=APC):
    """Static (V=0) thrust [N] and torque [N m] vs rpm from an APC PER3 file."""
    rpm, T, Q = [], [], []
    cur = None
    for line in open(path, errors="ignore"):
        m = re.search(r"PROP RPM =\s+(\d+)", line)
        if m:
            cur = int(m.group(1)); continue
        p = line.split()
        if cur and len(p) >= 12:
            try:
                v = float(p[0])
            except ValueError:
                continue
            if v == 0.0:
                rpm.append(cur); Q.append(float(p[9])); T.append(float(p[10])); cur = None
    return np.array(rpm), np.array(T), np.array(Q)


def rotor_inertia(m_prop=0.018, R=0.127, k_prop=0.28, m_bell=0.045, r_in=0.0145, r_out=0.0175):
    I_prop = k_prop * m_prop * R ** 2           # tapered blades + hub: ~0.28 m R^2 (slender rod would be 0.33)
    I_bell = 0.5 * m_bell * (r_in ** 2 + r_out ** 2)
    return I_prop, I_bell, I_prop + I_bell


def main():
    rpm, T, Q = apc_static()
    W = sc.MASS * sc.G0
    T_hover = W / 3
    rpm_hover = float(np.interp(T_hover, T, rpm))
    rpm_max18 = float(np.interp(1.8 * sc.G0, T, rpm))
    Q_max = float(np.interp(1.8 * sc.G0, T, Q))
    Ip, Ib, Ir = rotor_inertia()
    Ir_design = 1.2 * Ir                       # +20 % for heavier props / spinner / prop adapter
    w12 = 12000 * 2 * np.pi / 60
    H = Ir_design * w12
    tilt_rate = (np.pi / 2) / 0.3               # 90 deg in 0.3 s
    body_rate = np.radians(300)                 # aggressive roll/yaw rate in hover or transition
    M_gyro_tilt = H * tilt_rate
    M_gyro_body = H * body_rate
    # moment components (nacelle axes: tilt axis = y).  Tilt rate about y -> gyro moment about x/z (into bearings,
    # nacelle boom and wing); body roll in hover / body yaw in cruise -> gyro moment ABOUT the tilt axis (servo!)
    M_bearings = M_gyro_tilt + M_gyro_body     # worst vector sum (aligned, conservative)
    M_servo_gyro = M_gyro_body
    # tilting-mass inertia (motor + prop + mount about pivot), servo reaching full rate in 40 ms
    I_tilt = 0.110 * 0.025 ** 2 + 0.020 * 0.045 ** 2 + Ip / 2 + 0.03 * 0.010 ** 2 + 0.11 * (0.0175 ** 2 / 4 + 0.03 ** 2 / 12)
    M_tilt_inertia = I_tilt * tilt_rate / 0.04
    e_thrust = 0.003                            # thrust line through the pivot (params), 3 mm tolerance
    M_thrust_offset = 1.8 * sc.G0 * e_thrust
    # prop normal (in-plane) force in transition at 15 m/s, 45 deg: N ~ 0.25 T, acting 40 mm from pivot
    M_prop_normal = 0.25 * 1.8 * sc.G0 * 0.040
    M_servo_lim = M_servo_gyro + M_tilt_inertia + M_thrust_offset + M_prop_normal
    X10_stall = 9.5 * 0.0981                    # N m at ~7.2 V (10.8 kg cm at 8.4 V)
    ratio = 2.0
    servo = dict(drive="KST X10 + 2:1 spur gear", X10_stall_at_7V2_Nm=X10_stall, shaft_torque_available_Nm=ratio * X10_stall,
                 MS_vs_limit=ratio * X10_stall / M_servo_lim - 1 if False else None,
                 gyro_from_body_rate_Nm=M_servo_gyro, tilt_inertia_Nm=M_tilt_inertia, thrust_offset_Nm=M_thrust_offset,
                 prop_normal_force_Nm=M_prop_normal, total_limit_Nm=M_servo_lim,
                 required_stall_torque_Nm=2.0 * M_servo_lim,
                 recommend="")
    servo["MS_vs_limit"] = servo["shaft_torque_available_Nm"] / M_servo_lim - 1
    servo["recommend"] = ("X10 via 2:1 gives %.2f N m at the shaft vs %.2f N m limit demand (stall margin %.0f %%); "
                          "the 300 deg/s body-rate gyro term dominates, so keep Q roll/yaw rate limits <= 300 deg/s"
                          % (servo["shaft_torque_available_Nm"], M_servo_lim, 100 * servo["MS_vs_limit"]))

    # ------------------------------------------------ joint design loads (ultimate = 1.5 x limit)
    rows = sw.build_wing(sw.REC, sw.REC_LAYUP, "XPS_33")
    i = int(np.argmin([abs(r["y"] - sc.Y_NAC) for r in rows]))
    x_ea = rows[i]["xsc"]; c_nac = rows[i]["c"]; x_spar = rows[i]["x_spar"]
    arm_pivot = (x_ea - sc.X_PIVOT) / 1000
    arm_cg = (x_ea - sw.X_NAC_CG) / 1000
    mN = sw.M_NAC
    L = {}
    L["hover_max_thrust"] = dict(Fz=1.8 * sc.G0, My_torsion=1.8 * sc.G0 * arm_pivot, Mx=M_gyro_body, Mz=Q_max)
    L["hover_2x_dynamic"] = dict(Fz=2 * T_hover, My_torsion=2 * T_hover * arm_pivot, Mx=0.0, Mz=0)
    L["fast_tilt_12000rpm"] = dict(Fz=1.8 * sc.G0, My_torsion=1.8 * sc.G0 * arm_pivot * 0.7, Mx=M_bearings, Mz=Q_max)
    L["flight_6g_inertia"] = dict(Fz=-6 / 1.5 * mN * sc.G0, My_torsion=-6 / 1.5 * mN * sc.G0 * arm_cg, Mx=0, Mz=0)
    L["landing_8g"] = dict(Fz=-8 / 1.5 * mN * sc.G0, My_torsion=-8 / 1.5 * mN * sc.G0 * arm_cg, Mx=0, Mz=0)
    L["crash_10g_fwd"] = dict(Fx=10 / 1.5 * mN * sc.G0, Fz=0.0, My_torsion=10 / 1.5 * mN * sc.G0 * 0.02, Mx=0,
                              Mz=10 / 1.5 * mN * sc.G0 * 0.0)
    for k in L:
        L[k] = {kk: 1.5 * v for kk, v in L[k].items()}         # -> ultimate
    env = dict(Fz_up=max(v.get("Fz", 0) for v in L.values()), Fz_down=-min(v.get("Fz", 0) for v in L.values()),
               Fx=max(v.get("Fx", 0) for v in L.values()),
               T_noseup=max(v["My_torsion"] for v in L.values()), T_nosedown=-min(v["My_torsion"] for v in L.values()),
               Mx=max(v["Mx"] for v in L.values()), Mz=max(v["Mz"] for v in L.values()))
    Tmax = max(env["T_noseup"], env["T_nosedown"])

    # ------------------------------------------------ hard point
    # saddle: printed PA-CF block, 12.2 mm sliding bore for the 12x10 main tube (NOT bonded to the tube: the
    # panel slides on/off), 50 mm long spanwise, bonded between two 1.5 mm birch-ply ribs that are bonded to
    # both skins; torque goes saddle -> ribs -> glass D-box -> root rib -> 4 mm pin.  Aft, a 3 mm CF rod at
    # ~55 % chord through both ribs (60 mm long) stops the rib pair rotating about the tube.
    L_s = 50.0
    rib_t = 1.5
    x_rod = 0.55 * c_nac
    couple_arm = (x_rod - x_spar) / 1000
    F_rod = Tmax / couple_arm
    rod_bearing = F_rod / (3.0 * 2 * rib_t)                 # MPa on ply (2 ribs)
    rod_bend = (F_rod / 2) * (L_s / 2) / (np.pi * 3 ** 3 / 32)
    # rib-to-skin bond: torque as shear flow q = T/(2A) acting on rib periphery bond line
    A_enc = rows[i]["A_enc"]
    q_skin = Tmax * 1000 / (2 * A_enc)                       # N/mm
    rib_bond = q_skin / 5.0                                  # 5 mm epoxy/micro fillet
    # saddle-to-rib bond (2 faces, ~ 30x20 mm each): torque couple + Fz
    saddle_face = 2 * 30 * 20
    saddle_bond = (Fz := env["Fz_up"]) / saddle_face + Tmax * 1000 / (saddle_face * 15)
    # tube bearing in saddle bore (Fz spread over L_s)
    bore_bearing = env["Fz_up"] / (12 * L_s)
    # nacelle boom -> saddle bolts: 2x M3 in line along x, 25 mm apart, heat-set inserts in PA-CF
    pitch = 25.0
    F_bolt_shear = env["Fz_up"] / 2 + env["Mz"] * 1000 / pitch
    F_bolt_tension = env["Mx"] * 1000 / 20.0 / 2 + Tmax * 1000 / pitch / 2   # moments as prying couples
    As_M3, As_M4 = 5.03, 8.78
    bolts = dict(M3_steel_8_8=dict(shear_cap_N=sc.MAT["steel_8.8"]["tau_u"] * As_M3,
                                   tension_cap_N=sc.MAT["steel_8.8"]["sig_u"] * As_M3),
                 heat_set_insert_M3_pullout_N=400.0, heat_set_insert_M4_pullout_N=650.0,
                 F_shear_per_bolt_N=F_bolt_shear, F_tension_per_bolt_N=F_bolt_tension)
    bolts["MS_insert_pullout_M3"] = bolts["heat_set_insert_M3_pullout_N"] / F_bolt_tension - 1
    bolts["recommend"] = ("4x M3 steel (8.8 / A2-70) into brass heat-set inserts in the PA-CF saddle, 2 rows 25x20 mm; "
                          "M3 insert pull-out ~400 N; use M4 if the nacelle boom is a separate printed part")
    # tilt shaft: 5 mm steel in 2x MR105 52 mm apart; driven gear (30T m1 -> d=30) next to the inboard bearing
    b_sp = 0.052
    # gear tooth force: servo stall through the 15T pinion (d=15 mm) is the worst (servo can always apply it)
    z_p, z_g, mod, face = 15, 30, 1.0, 5.0
    Ft_stall = X10_stall / (z_p * mod / 2 / 1000)
    Ft_ext = 1.5 * M_servo_lim / (z_g * mod / 2 / 1000)          # back-driven by gyro/aero, ult
    Ft = max(Ft_stall, Ft_ext)
    Fr = Ft * np.tan(np.radians(20))
    Y = {15: 0.289, 30: 0.358}                                     # Lewis form factors, 20 deg full depth
    gear = {}
    for lab, zz, f_, m_ in (("m1 5 mm face (as specified)", z_p, 5.0, 1.0), ("m1 8 mm face", z_p, 8.0, 1.0),
                            ("m1.5 6 mm face (15T/30T, d 22.5/45)", z_p, 6.0, 1.5)):
        Ft_ = X10_stall / (zz * m_ / 2 / 1000)
        sig = Ft_ / (f_ * m_ * Y[zz])
        gear[lab] = dict(Ft_N=Ft_, sigma_pinion_MPa=sig, sigma_gear30T_MPa=Ft_ / (f_ * m_ * Y[30]),
                         MS_static_PA_CF=60.0 / sig - 1, MS_fatigue_PA_CF_25MPa=25.0 / sig - 1)
    gear["note"] = ("Lewis, load at the tooth tip, servo stall torque %.2f N m through the 15T pinion. Printed PA-CF teeth: "
                    "~60 MPa static, ~25 MPa for repeated stall/vibration. Use a steel/brass m1 pinion on the X10 spline and "
                    "a printed 30T gear, or go to m1.5." % X10_stall)
    F_brg = (env["Fz_up"] / 2) + env["Mx"] / b_sp + Fr / 2 + Ft / 2
    shaft_bend = (env["Mx"] * 1000 / 2 + env["Fz_up"] / 2 * 8 + np.hypot(Ft, Fr) * 6) / (np.pi * 5 ** 3 / 32)
    shaft = dict(bearing_spacing_mm=52, bearing_load_N=F_brg, MR105_static_rating_N=160.0, MS_bearing=160.0 / F_brg - 1,
                 shaft_bending_MPa=shaft_bend, MS_shaft_steel=sc.MAT["steel_8.8"]["sig_u"] / shaft_bend - 1,
                 gear_tooth_Ft_N=Ft, gear_radial_N=Fr, gear=gear,
                 recommend="5 mm steel shaft, 2x MR105ZZ at 52 mm OK; gear: see 'gear'")
    out = dict(
        rotor=dict(I_prop_kgm2=Ip, I_bell_kgm2=Ib, I_total_kgm2=Ir, I_design_kgm2=Ir_design, H_12000rpm_Nms=H,
                   hover_rpm=rpm_hover, rpm_for_1p8kg=rpm_max18, prop_torque_at_1p8kg_Nm=Q_max,
                   assumptions="10in prop 18 g (k=0.28 m R^2), 2814 bell 45 g ring r=14.5-17.5 mm, +20 % margin"),
        case_d=dict(tilt_rate_rad_s=tilt_rate, gyro_moment_fast_tilt_Nm=M_gyro_tilt,
                    gyro_moment_body_rate_300dps_Nm=M_gyro_body, M_into_bearings_and_wing_limit_Nm=M_bearings,
                    note="tilt-rate gyro moment acts about the axis normal to tilt axis and rotor axis -> nacelle "
                         "boom/bearings/wing (in-plane or rolling), NOT on the servo; body roll (hover) or yaw (cruise) "
                         "rate gives a gyro moment ABOUT the tilt axis -> on the servo"),
        tilt_servo=servo,
        joint_ultimate_loads=L, joint_envelope_ult=env,
        hardpoint=dict(x_EA_mm=x_ea, chord_mm=c_nac, torsion_arm_pivot_to_EA_mm=arm_pivot * 1000,
                       saddle="PA-CF printed, 50 mm span, 12.2 mm lined bore (sliding on the 12x10 tube), bonded to 2 ribs",
                       ribs="2x 1.5 mm birch ply ribs at y=245 and y=295, bonded to both skins with micro-balloon fillets",
                       rod="3 mm CF rod at x=%.0f mm (55%% chord) through both ribs, 60 mm long" % x_rod,
                       local_glass="+1x80 g/m2 +-45 patch y=210..330 on both surfaces, wrapped onto the LE",
                       F_rod_N=F_rod, rod_bearing_ply_MPa=rod_bearing, rod_bending_MPa=rod_bend,
                       skin_shear_flow_N_per_mm=q_skin, rib_bond_shear_MPa=rib_bond,
                       saddle_bond_shear_MPa=saddle_bond, bore_bearing_MPa=bore_bearing,
                       MS_rod_bearing_ply=sc.MAT["birch_ply"]["sig_u"] / rod_bearing - 1,
                       MS_saddle_bond=sc.MAT["epoxy_bond"]["tau_u"] / saddle_bond - 1,
                       MS_skin_shear=50.0 / (q_skin / sw.skin_at(sw.REC_LAYUP, "XPS_33", 270)["t"]) - 1,
                       est_mass_per_side_g=22.0),
        bolts=bolts, tilt_shaft=shaft,
        landing_leg_note="Do NOT put landing legs under the nacelles: 8 g landing would put ~%.0f N and %.1f N m torsion "
                         "through this joint (see wing case c_land_8g_nacelle_legs)." % (0, 0))
    wc = sw.check_config(sw.REC)[0]["cases"]["c_land_8g_nacelle_legs"]
    out["landing_leg_note"] = ("Do NOT put landing legs under the nacelles: 8 g landing would add %.1f N m torsion at the "
                               "root and roughly double the joint torque (leg reaction ~%.0f N)." %
                               (wc["T_root_Nm"], sw.load_cases(rows)[1]["R_leg"]))
    sc.save_json("out_structures_nacelle.json", sc.rnd(out))
    return out


if __name__ == "__main__":
    import json
    print(json.dumps(sc.rnd(main()), indent=1))
