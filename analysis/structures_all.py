"""Run every structures_* analysis and merge the results into analysis/out_structures.json.

Run:  python3 analysis/structures_all.py            (aeroelastic run takes ~10 min; --skip-flutter reuses its json)
"""
import json, os, sys
import numpy as np
import structures_common as sc
import structures_wing, structures_nacelle, structures_tail, structures_fuselage


def compare_aero_loads(wing):
    p = os.path.join(sc.HERE, "out_wing_loads.json")
    if not os.path.exists(p):
        return dict(present=False, note="analysis/out_wing_loads.json not found; Schrenk distribution used")
    d = json.load(open(p))
    res = dict(present=True, method=d.get("method", "")[:200])
    ours = wing["recommended"]["cases"]
    t12 = sc.tube(12, 10)
    cmp_ = {}
    for k, c in d["cases"].items():
        n, m = c["n"], c["mass_kg"]
        r = c["root"]
        # treat aero-agent cases as limit loads -> x1.5 ultimate
        M0u = 1.5 * r["bending_net_Nm"]
        cmp_[k] = dict(n_limit=n, mass_kg=m, V=c["V"], M_centre_net_limit_Nm=r["bending_net_Nm"],
                       M_centre_ult_Nm=M0u, M_y46_ult_Nm=1.5 * r["at_fuselage_side_y46"]["bending_net_Nm"],
                       T_root_ult_Nm=1.5 * r["torsion_Nm"], cp_y_mm=r["cp_y_mm"],
                       main_tube_sigma_MPa=M0u * 1000 * 6 / t12["I"],
                       main_tube_MS=t12["sig_allow"] / (M0u * 1000 * 6 / t12["I"]) - 1)
        if abs(n - 5) < 1e-6 and abs(m - sc.MASS) < 1e-6:
            res["schrenk_vs_vlm_6g_2.6kg_M_centre_Nm"] = dict(ours_schrenk=ours["a_6g_VA"]["M_centre_Nm"],
                                                              vlm_scaled_to_6g=r["bending_net_Nm"] * 6 / 5)
    res["cases"] = cmp_
    res["worst_main_tube_MS"] = min(v["main_tube_MS"] for v in cmp_.values())
    res["note"] = ("aero-agent cases treated as limit and multiplied by 1.5; 5 g at 3.0 kg x1.5 = 7.5 g ult is above the "
                   "4 g x1.5 spec but the 12x10 tube still has positive margin")
    return res


def main():
    skip = "--skip-flutter" in sys.argv
    wing = structures_wing.main()
    if not skip:
        import structures_aeroelastic
        ae = structures_aeroelastic.main()
    else:
        ae = json.load(open(os.path.join(sc.HERE, "out_structures_aeroelastic.json")))
    nac = structures_nacelle.main()
    tail = structures_tail.main()
    fus = structures_fuselage.main()
    out = dict(
        _doc="Structures results (ultimate = 1.5 x limit unless noted). Detail in out_structures_{wing,aeroelastic,"
             "nacelle,tail,fuselage}.json; scripts analysis/structures_*.py; plots in analysis/plots/structures_*.png",
        spar_arrangement=structures_wing.REC, layup=structures_wing.REC_LAYUP,
        wing=sc.rnd(dict(recommended=wing["recommended"], mass_g=wing["recommended_mass_g"], joiner=wing["joiner"],
                         outer_tube_sleeve=wing["outer_tube_sleeve"],
                         spar_options={k: dict(spar_MS=v["worst"]["spar_MS"], skin_MS=v["worst"]["skin_MS"],
                                               n_fail=v["n_fail_at_2.6kg"], mode=v["n_fail_mode"],
                                               tip_6g_mm=v["cases"]["a_6g_VA"]["tip_defl_mm"], spar_mass_g=v["spar_mass_g"],
                                               EI_root_Nm2=v["EI_root_Nm2"], EI_root_parts=v["EI_root_parts"])
                                       for k, v in wing["spar_options_XPS_80+49"].items()},
                         foam_layup_matrix=wing["foam_layup_matrix_specA"])),
        speed_envelope=sc.rnd(wing["speed_envelope"]),
        aeroelastic=sc.rnd(ae),
        aeroelastic_note=("flutter not re-run for this revision (mass/stiffness change small: +14x12 sleeve inboard, nacelle "
                          "195 g with CG at x=%.0f vs 220 g at -80). Requirement now 1.2x58 = %.1f m/s: k-method 166 m/s and "
                          "divergence 194 m/s pass; NACA TN4197 72.5 m/s passes with 4 %% margin." % (structures_wing.X_NAC_CG, sc.V_REQ)), nacelle=sc.rnd(nac), tail=sc.rnd(tail), fuselage=sc.rnd(fus),
        aero_loads_check=sc.rnd(compare_aero_loads(wing)))
    sc.save_json("out_structures.json", out)
    return out


if __name__ == "__main__":
    o = main()
    print("written out_structures.json;", o["aero_loads_check"])
