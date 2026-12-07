"""Itemised mass & CG model (x aft of wing-root LE, z up; mm, g). Solves the battery position for the target CG."""
import json, sys, os
HERE = os.path.dirname(os.path.abspath(__file__))
P = json.load(open(os.path.join(HERE, "params.json")))
PX, RX = P["front_motors"]["pivot_x"], P["rear_motor"]["x"]

ITEMS = [  # name, mass g, x, y, z
    ("wing panels (XPS, glass, sleeves, hardpoints, ribs) x2", 328, 95, 0, 3),
    ("main spar 12x10 CF 900 mm", 45, 64, 0, 4),
    ("outer spars 10x8 CF x2", 30, 64, 0, 4),
    ("aileron servos x2", 30, 109, 0, 0),
    ("fuselage shell + bulkheads + hatch", 150, -20, 0, -25),
    ("tail boom 16x14 roll-wrapped", 52, 615, 0, -5),
    ("H-stab + elevator", 45, 815, 0, 4),
    ("fin + rudder + ventral skid", 45, 820, 0, 60),
    ("tail mount (printed)", 15, 822, 0, -8),
    ("elevator + rudder servos at the tail", 22, 800, 0, 0),
    ("front motors XRotor 2812 x2", 166, PX - 50, 0, 0),
    ("front props 10x8E + adapters x2", 34, PX - 76, 0, 0),
    ("front ESCs 60A x2 (in nacelles)", 30, -40, 0, 0),
    ("tilt servos x2", 60, PX + 46, 0, 0),
    # printed nacelle parts: masses from the CAD volumes/areas (2 walls of 0.4 mm + 10 % infill, ASA 1.1 g/cm3;
    # heads PA-CF with 40 % infill; pinions solid) - see cad/build_airframe.py, studio "Tilt nacelles"
    ("tilt pods (printed) x2", 116, -28, 0, 0),
    ("ESC + servo covers, nacelle tail fairings (printed) x2", 27, 133, 0, 0),
    ("tilt heads (PA-CF) + pinions x2", 35, PX - 12, 0, 0),
    ("tilt shafts 5 mm, 695 bearings, screws x2", 34, PX, 0, 0),
    ("rear motor XRotor 2812", 83, RX, 0, 68),
    ("rear prop 12x6E + adapter", 22, RX, 0, 90),
    ("rear ESC 60A", 15, RX - 20, 0, 10),
    ("rear pylon / mount plate", 20, RX, 0, 25),
    ("landing skids (6 mm CF bow + ply plate + clamps)", 40, -150, 0, -100),
    ("battery spacer (printed)", 12, -113, 0, -45),
    ("FC Matek H743-WING V3", 30, 120, 0, -12),
    ("GPS M10Q + mast", 15, 235, 0, 50),
    ("RX RP4TD + antennas", 4, 212, 0, -38),
    ("VTX Avatar HD Pro + antennas", 20, -283, 0, -6),
    ("camera Avatar Pro + mount", 14, -340, 0, -18),
    ("airspeed DLVR + pitot + tube", 10, 100, 0, -34),
    ("wiring, XT90, caps, 14/10 AWG", 90, 30, 0, -20),
]
BATTS = {"6S2P P50B 21700": 900, "6S3P P50B 21700": 1350, "LiPo 6S 5000": 750, "LiPo 6S 8000": 1150}
BATT_Z = -42

def cg(items):
    m = sum(i[1] for i in items)
    return m, sum(i[1]*i[2] for i in items)/m, sum(i[1]*i[4] for i in items)/m

if __name__ == "__main__":
    me, xe, ze = cg(ITEMS)
    tgt = P["cg_target_x"]
    print(f"empty: {me} g, CG x={xe:.1f} z={ze:.1f}")
    out = {"empty_g": me, "empty_cg": [round(xe,1), round(ze,1)], "target_cg_x": tgt, "batteries": {}}
    for n, mb in BATTS.items():
        xb = (tgt*(me+mb) - xe*me)/mb
        m, x, z = cg(ITEMS + [(n, mb, xb, 0, BATT_Z)])
        out["batteries"][n] = {"mass_g": mb, "auw_g": m, "battery_cg_x_for_target": round(xb,1), "cg_z": round(z,1)}
        print(f"{n:18s} AUW {m} g -> battery CG must be at x={xb:.1f} mm (cg z {z:.1f})")
    json.dump(out, open(os.path.join(HERE, "out_mass_cg.json"), "w"), indent=1)
