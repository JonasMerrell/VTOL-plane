"""VTOL hardware as modelled in cad/build_airframe.py (v0.5): tilt head, 5 mm shaft in 2x 695, z16/z24 m1.5 gear,
KST X10, printed tilt pod on the wing, rear motor pylon.  Loads use the largest thrust the motors can really make
(sc.T_FRONT_MAX / T_REAR_MAX), gyroscopic moments at full rpm, servo stall; ultimate = 1.5 x limit.
FEA of the two printed tilt parts was run in rCAD (see "fea" in the output).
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


def ms(allow, actual):
    return allow / actual - 1 if actual > 0 else float("inf")


def main():
    rpm, T, Q = apc_static()
    PA, ASA = sc.MAT["pet_cf_print"], sc.MAT["abs_print"]      # the materials Jonas prints: PET-CF heads, ABS pods
    Tmax = sc.T_FRONT_MAX                                # limit: full throttle, full pack
    rpm_max = sc.RPM_FRONT_MAX
    Q_max = float(np.interp(rpm_max, rpm, Q))
    rpm_hover = float(np.interp(sc.MASS_MAX * sc.G0 / 3, T, rpm))
    Ip, Ib, Ir = rotor_inertia()
    Ir_design = 1.2 * Ir                                 # +20 % for heavier props / prop adapter
    H = Ir_design * rpm_max * 2 * np.pi / 60
    tilt_rate = np.radians(330.0)                        # servo-limited tilt rate at the pivot (X10 through 1.5:1)
    body_rate = np.radians(300.0)                        # structural limit; ArduPilot rate limits are set to 120 deg/s
    M_gyro_tilt = H * tilt_rate                          # about the axis normal to tilt axis and rotor axis -> bearings
    M_gyro_body = H * body_rate                          # hover roll rate / cruise yaw rate -> about the tilt axis (servo)
    # tilting mass about the pivot (CAD): motor 83 g at 50 mm, prop + adapter 25 g at 73 mm, head 15 g at 20 mm
    I_tilt = 0.083 * 0.050 ** 2 + 0.025 * 0.073 ** 2 + 0.015 * 0.020 ** 2 + Ip / 2
    M_tilt_inertia = I_tilt * tilt_rate / 0.04           # servo reaches full rate in 40 ms
    M_thrust_offset = Tmax * 0.003                       # thrust line through the pivot, 3 mm build tolerance
    M_prop_normal = 0.25 * Tmax * 0.073                  # in-plane prop force in transition, prop plane 73 mm out
    M_cruise_4g = (0.083 * 0.050 + 0.025 * 0.073 + 0.015 * 0.020) * sc.G0 * 4.0   # pull-up, head in cruise position
    M_servo_lim = M_gyro_body + M_tilt_inertia + M_thrust_offset + M_prop_normal
    ratio, eta = 24 / 16, 0.9
    stall = {"7.2 V": 9.5 * 0.0981, "8.4 V": 10.8 * 0.0981}                       # KST X10, N m
    servo = dict(drive="KST X10 -> z16 pinion -> z24 sector on the tilt head (1.5:1), efficiency 0.9",
                 gyro_from_300dps_body_rate_Nm=M_gyro_body, tilt_inertia_Nm=M_tilt_inertia,
                 thrust_offset_Nm=M_thrust_offset, prop_normal_force_Nm=M_prop_normal, cruise_4g_pullup_Nm=M_cruise_4g,
                 total_limit_Nm=M_servo_lim,
                 pivot_torque_available_Nm={k: v * ratio * eta for k, v in stall.items()},
                 ratio_available_to_limit={k: v * ratio * eta / M_servo_lim for k, v in stall.items()},
                 travel_needed_deg=105 * ratio,
                 note="300 deg/s is a structural allowance; at the ArduPilot limit of 120 deg/s the sim gives the "
                      "margins in sim/out_sim.json servo_sizing. 157 deg of servo travel needs the X10 programmed wide.")

    # ------------------------------------------------ pivot loads, ultimate
    Fz = 1.5 * Tmax
    Mx = 1.5 * (M_gyro_tilt + M_gyro_body)               # worst vector sum, into bearings / tongue / pod
    Mq = 1.5 * Q_max                                     # prop torque about the rotor axis
    loads = dict(T_front_max_limit_N=Tmax, rpm_max=rpm_max, prop_torque_limit_Nm=Q_max, H_Nms=H,
                 gyro_fast_tilt_limit_Nm=M_gyro_tilt, gyro_body_rate_limit_Nm=M_gyro_body,
                 ult=dict(F_thrust_N=Fz, M_normal_to_tilt_axis_Nm=Mx, M_prop_torque_Nm=Mq,
                          M_about_tilt_axis_Nm=stall["8.4 V"] * ratio))

    # ------------------------------------------------ gear (Lewis, load at the tip), face 6 mm, module 1.5
    Y = {16: 0.296, 24: 0.337}
    gear = {}
    for volt, tq in stall.items():
        Ft = tq / (16 * 1.5 / 2 / 1000)
        gear[volt] = dict(Ft_N=Ft, sigma_pinion_MPa=Ft / (6 * 1.5 * Y[16]), sigma_sector_MPa=Ft / (6 * 1.5 * Y[24]),
                          MS_pinion_static_60MPa=ms(60.0, Ft / (6 * 1.5 * Y[16])),
                          MS_sector_static_60MPa=ms(60.0, Ft / (6 * 1.5 * Y[24])),
                          MS_pinion_repeated_25MPa=ms(25.0, Ft / (6 * 1.5 * Y[16])),
                          MS_sector_repeated_25MPa=ms(25.0, Ft / (6 * 1.5 * Y[24])))
    Ft = stall["8.4 V"] / 0.012
    Fg = float(np.hypot(Ft, Ft * np.tan(np.radians(20))))
    gear["note"] = ("servo stall is the largest tooth load. Printed PET-CF: ~60 MPa once, ~25 MPa for repeated stall. "
                    "The z24 sector on the head is fine printed; the z16 pinion is marginal for repeated stall -> "
                    "brass/steel/aluminium pinion (aluminium can be cut on the 3-axis mill, the spline socket then needs a servo-horn adapter), or print it and treat it as a wear part")

    # ------------------------------------------------ shaft, bearings, tilt head cheeks
    b_sp = 0.021                                         # 695 centres at yl +-10.5
    F_brg = Fz / 2 + Mx / b_sp + Fg                      # gear mesh force all on the outboard bearing (conservative)
    Zs = np.pi * 5 ** 3 / 32
    shaft_b = F_brg * 5.5 / Zs                           # bearing centre -> cheek centre 5.5 mm
    shaft = dict(bearing="695ZZ 5x13x4, static rating 430 N", bearing_load_ult_N=F_brg, MS_bearing_static=ms(430.0, F_brg),
                 shaft_bending_MPa=shaft_b, MS_shaft_bending=ms(sc.MAT["steel_8.8"]["sig_u"], shaft_b),
                 shaft_shear_MPa=F_brg / (np.pi * 2.5 ** 2), cheek_bore_bearing_MPa=F_brg / (5 * 6),
                 MS_cheek_bore=ms(PA["sig_bearing"], F_brg / (5 * 6)),
                 seat_wall_bearing_MPa=F_brg / (13 * 4), MS_seat_ABS=ms(ASA["sig_bearing"], F_brg / (13 * 4)))
    # motor plate spans the two cheeks (26 mm) across the print layers (head printed on its side): the moment normal
    # to the tilt axis bends it across the layers.  Section 30 x 6 mm at the cheeks.
    plate_sig = (Mx * 1000 + Fz / 2 * 6.3) / (30 * 6 ** 2 / 6)
    head = dict(cheek_axial_MPa=(Mx / 0.032 + Fz / 2) / (17 * 6), plate_bending_across_layers_MPa=plate_sig,
                MS_plate_interlayer=ms(0.5 * PA["sig_u"], plate_sig),
                motor_screw_N_each=Fz / 4 + Mx / 0.0134 / 2,
                note="plate bending across the layers is the governing hand check: print the head with >= 4 walls / "
                     "60 % infill, or lay it so the plate is in the layer plane if the gear teeth still print clean")

    # ------------------------------------------------ pod: tongue root, ESC-bay shell, pod on the wing
    tongue = dict(section="25 x 20 mm at x=-95", bending_MPa=Fz * 15 / (25 * 20 ** 2 / 6),
                  torsion_MPa=Mx * 1000 / (0.246 * 25 * 20 ** 2))
    # ESC bay x -52..2: the only structure between the nose and the part that grips the wing is the 1.6 mm shell
    # (oval ~54 x 42 mm) with the 40 x 18.6 mm hatch opening in the floor
    a_, b_, t_ = 27.0, 21.0, 1.6
    I_shell = np.pi / 4 * t_ * b_ ** 2 * (3 * a_ + b_) - 18.6 * t_ * b_ ** 2
    M_shell = Fz * (2 - sc.X_PIVOT)                      # at x = 2, N mm
    shell = dict(wall_mm=t_, M_ult_Nm=M_shell / 1000, bending_MPa=M_shell * b_ / I_shell,
                 MS_bending_ABS_interlayer=ms(0.5 * ASA["sig_u"], M_shell * b_ / I_shell),
                 torsion_closed_MPa=Mx * 1000 / (2 * np.pi * a_ * b_ * t_),
                 note="closed-section value; the hatch opening is short (40 mm of 54) and closed by solid ends, FEA "
                      "confirms no hot spot there. Keep the wall at 4 perimeters (1.6 mm), no thinner.")
    rows = sw.build_wing(sw.REC, sw.REC_LAYUP, "XPS_33")
    i = int(np.argmin([abs(r["y"] - sc.Y_NAC) for r in rows]))
    x_ea, c_nac, A_enc = rows[i]["xsc"], rows[i]["c"], rows[i]["A_enc"]
    x_le = 0.25 * (sc.W["root_chord"] - c_nac)
    Lw, bw = 66.0 - x_le, 44.0                           # pod grips the wing from the LE to x = 66, ~44 mm wide
    M_w = Fz * ((x_le + 66.0) / 2 - sc.X_PIVOT)          # about the middle of the grip, N mm
    p_unbonded = 6 * M_w / (bw * Lw ** 2) + Fz / (bw * Lw)
    t_wing = 0.085 * c_nac
    tau_bond = M_w / t_wing / (bw * Lw)
    T_wing = Fz * (x_ea - sc.X_PIVOT) / 1000
    q_skin = T_wing * 1000 / (2 * A_enc)
    pod_wing = dict(grip_length_mm=Lw, grip_width_mm=bw, M_ult_Nm=M_w / 1000,
                    bearing_pressure_if_not_bonded_MPa=p_unbonded,
                    MS_foam_crush_if_not_bonded=ms(sc.FOAM["XPS_33"]["sig_c"], p_unbonded),
                    bond_shear_if_bonded_MPa=tau_bond, MS_bond=ms(sc.MAT["epoxy_bond"]["tau_u"], tau_bond),
                    wing_torsion_ult_Nm=T_wing, skin_shear_flow_N_per_mm=q_skin,
                    MS_skin_shear=ms(50.0, q_skin / sw.skin_at(sw.REC_LAYUP, "XPS_33", 270)["t"]),
                    note="the pod MUST be bonded to the glass skin (epoxy + micro-balloons over the whole grip): dry, the "
                         "peak pressure is close to the foam crush strength. The 2x M3 through-bolts only stop it "
                         "sliding; sleeve them (6 mm CF/ply tube bonded through the wing) so they cannot crush the foam.")

    # ------------------------------------------------ rear motor pylon (hollow, 2 mm wall, on the boom)
    Tr = 1.5 * sc.T_REAR_MAX
    I_r = 1.2 * (0.28 * 0.024 * 0.1524 ** 2 + Ib)        # 12 in prop 24 g
    M_r = 1.5 * I_r * 10500 * 2 * np.pi / 60 * body_rate
    Zp = (56 * 22 ** 3 - 52 * 18 ** 3) / 12 / 11         # lateral bending of the 56 x 22 mm tube section
    A_bond = 2 * 2.0 * 58                                # two 2 mm walls on the boom, 58 mm long
    sig_bond = Tr / A_bond + M_r * 1000 / (8 * A_bond)
    pylon = dict(T_rear_ult_N=Tr, gyro_ult_Nm=M_r, wall_bending_MPa=M_r * 1000 / Zp,
                 MS_wall_ABS_interlayer=ms(0.5 * ASA["sig_u"], M_r * 1000 / Zp),
                 boom_bond_stress_MPa=sig_bond, MS_boom_bond=ms(sc.MAT["epoxy_bond"]["tau_u"], sig_bond),
                 motor_screw_N_each=Tr / 4 + M_r / 0.0134 / 2,
                 note="thrust pulls the pylon up off the boom, so the bond works in tension/peel: sand the boom, fillet "
                      "the joint and add one wrap of glass tow or a 20 mm glass strap over the keel ends; the foam "
                      "around the pylon is a second load path. M3 screws from below need washers under the heads.")

    # ------------------------------------------------ tilt-axis wobble mode (head held by the servo through the gears)
    wob = {}
    for k_servo in (20.0, 40.0, 80.0):                   # N m/rad at the servo output: assumed range, not measured
        wob["k_servo_%d_Nm_per_rad" % k_servo] = float(np.sqrt(k_servo * ratio ** 2 / I_tilt) / (2 * np.pi))
    dyn = dict(I_tilt_kgm2=I_tilt, tilt_mode_Hz=wob, rotor_1P_hover_Hz=rpm_hover / 60, rotor_1P_max_Hz=rpm_max / 60,
               backlash_at_head_deg=float(np.degrees(0.12 / 18.0)),
               note="servo stiffness is an assumption: the tilt mode may sit near the hover 1/rev. Balance the props and "
                    "do a tied-down run-up sweep at hover tilt before the first flight; if the head buzzes, add a "
                    "friction washer on the shaft or tighten the mesh.")

    fea = dict(tool="rCAD linear FEA, 10-node tets, ultimate loads, solid isotropic material (print layers not modelled)",
               tilt_head=dict(material="run as PA6-CF (humid), yield 55 MPa; PET-CF is at least as strong and takes up no water", loads="37 N thrust + 2.2 N m + 0.7 N m prop torque "
                              "+ 1.4 N m about the tilt axis, shaft bores fixed", mesh_mm=2.0, max_von_mises_MPa=13.2,
                              where="edge of the shaft bore (fixed support)", factor_of_safety=4.2,
                              elsewhere="factor of safety > 10", deflection_mm=0.10),
               tilt_pod=dict(material="run as ASA, yield 44 MPa; ABS is equivalent", loads="37 N thrust + 2.2 N m + 0.7 N m at the pivot via the "
                             "bearing seats, wing slot fixed", mesh_mm=1.5, tongue_tip_deflection_mm=0.27,
                             general_factor_of_safety="> 8 everywhere, including the ESC-bay shell",
                             peak_note="64 MPa at one node on the feather edge where the pod skin meets the wing "
                                       "leading edge: a fixed-support singularity; the real wing is foam and gives"),
               knockdown="halve the factors for layer adhesion: head > 2 at the bore, > 5 elsewhere; pod > 4")
    out = dict(rotor=dict(I_prop_kgm2=Ip, I_bell_kgm2=Ib, I_design_kgm2=Ir_design, hover_rpm_3kg=rpm_hover),
               loads=loads, tilt_servo=servo, gear=gear, shaft_and_bearings=shaft, tilt_head=head, pod_tongue=tongue,
               pod_esc_bay_shell=shell, pod_on_wing=pod_wing, rear_pylon=pylon, tilt_dynamics=dyn, fea=fea)
    sc.save_json("out_structures_nacelle.json", sc.rnd(out))
    return out


if __name__ == "__main__":
    import json
    print(json.dumps(sc.rnd(main()), indent=1))
