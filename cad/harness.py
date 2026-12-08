"""Electrical parts, wiring, fasteners, linkages and the cut-outs they need.

One data module used by
  * cad/build_airframe.py   - builds the parts, sweeps the wires, cuts the channels and holes, inserts the screws
  * tests/check_harness.py  - checks every wire path and every screwdriver path against the built model

Axes: X aft from the wing-root leading edge, Y starboard, Z up, mm.
Everything is written for the PORT side (y < 0) or the centreline; items with `mirror=True` are copied to starboard.

Primitives (axis-aligned, so both rCAD and the checker can handle them exactly):
    ("box", x0, x1, y0, y1, z0, z1)
    ("cyl", axis, a, b, r, t0, t1)      axis "x": centre (y=a, z=b), from x=t0..t1;  "y": centre (x=a, z=b);  "z": (x=a, y=b)
"""
import json, os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
P = json.load(open(os.path.join(HERE, "..", "design", "params.json")))
NY = -P["front_motors"]["y"]            # port nacelle axis
PX = P["front_motors"]["pivot_x"]
PIN_X = PX + 30.0                       # tilt servo output axis
RX = P["rear_motor"]["x"]
BZ = -5.0                               # boom axis height
SPAR_X, SPAR_Z = 64.0, 3.06
Y_ROOT = 46.0
MB = 19 / 2 * np.sqrt(0.5)              # motor screws: 4x M3 on a 19 mm circle at 45 deg
RPZ = 55.0                              # rear motor base plane (on the 3 mm motor plate)


def box(x0, x1, y0, y1, z0, z1):
    return ("box", min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1), min(z0, z1), max(z0, z1))


def cyl(axis, a, b, r, t0, t1):
    return ("cyl", axis, a, b, r, min(t0, t1), max(t0, t1))


def mirror_prim(p):
    if p[0] == "box":
        return ("box", p[1], p[2], -p[4], -p[3], p[5], p[6])
    _, ax, a, b, r, t0, t1 = p
    if ax == "x":
        return ("cyl", "x", -a, b, r, t0, t1)
    if ax == "y":
        return ("cyl", "y", a, b, r, -t1, -t0)
    return ("cyl", "z", a, -b, r, t0, t1)


def inside_prim(p, pts):
    """boolean array: which of the (n,3) points lie inside the primitive"""
    x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
    if p[0] == "box":
        return (x >= p[1]) & (x <= p[2]) & (y >= p[3]) & (y <= p[4]) & (z >= p[5]) & (z <= p[6])
    _, ax, a, b, r, t0, t1 = p
    u, v, t = {"x": (y, z, x), "y": (x, z, y), "z": (x, y, z)}[ax]
    return ((u - a) ** 2 + (v - b) ** 2 <= r * r) & (t >= t0) & (t <= t1)


# ====================================================================================================== colours
C_PCB, C_BLK, C_RED, C_YEL, C_WHT, C_CONN = "#1f7a3a", "#222222", "#d62828", "#f4c20d", "#e9e9e9", "#f2b705"
C_PLY, C_PRINT, C_STEEL, C_SERVO, C_BATT, C_ANT = "#b08850", "#e05a1a", "#9aa0a6", "#5f3dc4", "#1c7ed6", "#f2c94c"
C_SIG, C_COAX, C_TUBE = "#7048e8", "#868e96", "#74c0fc"

# ====================================================================================================== parts
# name, colour, [primitives joined into one body], mirror, note
PARTS = []


def part(name, colour, prims, mirror=False, note="", mass_g=None):
    PARTS.append(dict(name=name, colour=colour, prims=prims, mirror=mirror, note=note, mass_g=mass_g))


# ---- battery (6S2P 21700 shown) with its lead and XT60
BXC = -2.3                              # battery centre for CG 63 with the 6S2P pack (design/out_mass_cg.json)
part("Battery 6S2P 21700 (126x70x44)", C_BATT, [box(BXC - 63, BXC + 63, -35, 35, -64, -20)], mass_g=900)
part("Battery XT60 (male, on the pack lead)", C_CONN, [box(-112, -96, 30, 38, -20, -4)])
part("FC XT60 (female, on the FC pigtail)", C_CONN, [box(-96, -80, 30, 38, -20, -4)])

# ---- structure the electronics sit on
part("Avionics tray (2 mm ply, bonded to both side walls and the aft bulkhead)", C_PLY, [box(92, 200, -43.5, 43.5, -21, -19), box(200, 256, -40.5, 40.5, -21, -19)])
part("Nose floor (2 mm ply, bonded to both side walls)", C_PLY, [box(-300, -196, -30, 30, -33, -31),
                                                                box(-262, -196, -40, 40, -33, -31)])
# the sled carries the VTX; it slides in through the battery hatch and is screwed down at its tail
part("VTX sled (printed ABS)", C_PRINT, [box(-296, -200, -20, 20, -31, -29)])
part("Hatch tongue, battery hatch (2 mm ply, bonded under the hatch nose)", C_PLY, [box(-238, -216, -12, 12, 18.7, 20.7)])
part("Hatch tongue, avionics hatch (2 mm ply, bonded under the hatch nose)", C_PLY, [box(62, 84, -12, 12, 19, 21)])
part("Hatch screw plate, battery hatch (3 mm ply with M3 nut, bonded under the fixed roof)", C_PLY, [box(-37, -15, -12, 12, 18, 21)])
part("Hatch screw plate, avionics hatch (3 mm ply with M3 nut, bonded in the tail cone)", C_PLY, [box(262, 284, -12, 12, 10.5, 13.5)])
part("GPS mast backing plates (2 mm ply with an M2 nut each, bonded inside the hatch)", C_PLY, [box(228, 242, 10, 22, 15.2, 17.2), box(228, 242, -22, -10, 15.2, 17.2)])
part("Skid clamp nut plate (3 mm ply with 4 M3 T-nuts, bonded on the floor)", C_PLY, [box(-168, -132, -28, 28, -66, -63)])
part("Wing root block (printed PET-CF, M3 insert, bonded in the root rib)", C_PRINT, [box(106, 124, -60, -46, -4, 8)], mirror=True)
part("Fin tongue (3 mm ply through the stab into the tail mount)", C_PLY, [box(792, 828, -1.5, 1.5, -3, 34)])

# ---- reinforcement where point loads enter the foam-and-glass shell
part("Wing root doubler (2 mm ply, bonded inside the fuselage side)", C_PLY, [box(20, 180, -43.9, -41.9, -14, 14)], mirror=True)
part("Hatch sill, battery hatch (3 x 1.5 mm carbon strip under the split line)", C_BLK, [box(-236, -16, -43.9, -42.4, -1.5, 1.5)], mirror=True)
part("Hatch sill, avionics hatch (3 x 1.5 mm carbon strip under the split line)", C_BLK,
     [box(64, 172, -43.9, -42.4, 2.5, 5.5), box(170, 232, -42.6, -41.1, 2.5, 5.5), box(230, 284, -40.2, -38.7, 2.5, 5.5)], mirror=True)
part("Boom bulkhead (2 mm ply at the boom's front end)", C_PLY, [box(299, 301, -29, 29, -45, 11)])
part("Boom collar (2 mm ply ring bonded to the tail end and the boom)", C_PLY, [cyl("x", 0, BZ, 13, 440, 442)])
part("Nose screw patch (1 mm ply, bonded on the outside)", C_PLY, [box(-323, -309, -35.6, -34.6, -27, -14)], mirror=True)

# ---- flight controller, BEC, receiver
part("FC Matek H743-WING V3 board", C_PCB, [box(97, 151, -18, 18, -13, -11.4)], mass_g=29)
part("FC components + USB", C_BLK, [box(103, 145, -12, 12, -11.4, -6.5), box(120, 128, -18, -14, -11.4, -8.5)])
part("FC power pads (battery fwd, ESC aft)", C_CONN, [box(97, 101, -8, 8, -11.4, -10.6), box(147, 151, -12, 12, -11.4, -10.6)])
part("FC servo / UART pin headers", C_BLK, [box(113, 135, 14.5, 17.5, -11.4, -3), box(113, 135, -17.5, -14.5, -11.4, -6)])
part("FC soft standoffs 4x (printed TPU, 30.5 mm pattern)", C_YEL, [cyl("z", 124 + sx * 15.25, sy * 15.25, 3, -19, -13)
                                                        for sx in (-1, 1) for sy in (-1, 1)])
part("BEC 8.4 V 5 A (tilt servos)", C_BLK, [box(160, 186, 20, 33, -19, -12)], mass_g=9)
part("RX RadioMaster RP4TD", C_PCB, [box(200, 224, -30, -14, -19, -15)], mass_g=4)
part("Main capacitor 1000 uF 35 V (on the FC battery pads)", C_BLK, [cyl("x", 0, -30.5, 5, 78, 96)])

# ---- GPS / compass, airspeed, pitot
part("GPS Matek M10Q-5883", C_PCB, [box(225, 245, -10, 10, 62, 74.4)], mass_g=12)
part("Airspeed Matek ASPD-DLVR (in the starboard wing)", C_PCB, [box(29, 51, 419, 441, -4.5, 6.5)], mass_g=5)
part("Pitot tube (stbd wing)", C_STEEL, [cyl("x", 430, 2, 2.5, -90, 12)])

# ---- ESCs (the two front ones sit in the nacelles on the vented cover), their capacitors
part("Front ESC 60A", C_PCB, [box(-45, -8, NY - 7.25, NY + 7.25, -20.2, -14.2)], mirror=True, mass_g=15)
part("Front ESC capacitor 470 uF", C_BLK, [cyl("x", NY + 14, -8, 4, -30, -14)], mirror=True)
part("Rear ESC 60A", C_PCB, [box(303, 340, -7.25, 7.25, -24, -18)], mass_g=15)
part("Rear ESC capacitor 470 uF", C_BLK, [cyl("x", -14, -27, 4, 305, 322)])

# ---- wing root connectors (pigtails from the wing plug in inside the fuselage)
part("Wing power connector XT60 pair", C_CONN, [box(24, 50, -38, -30, 2, 16)], mirror=True)
part("Wing signal connector (6-way: ESC signal, tilt servo; +4 airspeed on the starboard side)", C_BLK, [box(30, 50, -37, -31, -7, -1)], mirror=True)
part("Aileron servo connector (3-way)", C_BLK, [box(76, 88, -38, -32, 0, 6)], mirror=True)

# ---- servos
part("Aileron servo (Emax ES3054)", C_SERVO, [box(95, 123, -356.5, -343.5, -6, 6), box(98, 102, -352, -348, -11, -6)], mirror=True, mass_g=15)
part("Tilt servo KST X10", C_SERVO, [box(PIN_X - 7, PIN_X + 23, NY - 12, NY + 17.5, -5, 5),
                                    box(PIN_X - 11, PIN_X + 27, NY - 4, NY - 2.5, -5, 5),
                                    cyl("y", PIN_X, 0, 2.9, NY - 17, NY - 12)], mirror=True, mass_g=30)
part("Elevator servo (9 g)", C_SERVO, [box(790, 813, -34, -11.5, -18, -5.8), box(785, 818, -27.5, -26, -17, -7),
                                      cyl("y", 801, -12, 2.4, -38, -34)], mass_g=11)
part("Rudder servo (9 g)", C_SERVO, [box(790, 813, -6.1, 6.1, 24, 47), cyl("y", 801, 36, 2.4, -10, -6.1)], mass_g=11)

# ---- control linkages
part("Aileron servo arm", C_WHT, [box(98.5, 101.5, -351, -349, -17, -11)], mirror=True)
part("Aileron pushrod 1.5 mm", C_STEEL, [cyl("x", -350, -15.5, 0.75, 100, 161)], mirror=True)
part("Aileron horn (printed PET-CF, bonded into the aileron)", C_PRINT, [box(159, 163, -351, -349, -18, -3)], mirror=True)
part("Elevator servo arm", C_WHT, [box(799.5, 802.5, -39, -37, -14, 1)])
part("Elevator pushrod 1.5 mm", C_STEEL, [cyl("x", -38, -1, 0.75, 801, 849)])
part("Elevator horn (printed PET-CF, bonded into the port elevator)", C_PRINT, [box(847, 851, -39, -37, -4, 4)])
part("Elevator joiner (2 mm wire)", C_STEEL, [cyl("y", 842, 5, 1.0, -40, 40)])
part("Rudder servo arm", C_WHT, [box(799.5, 802.5, -10, -8.5, 30, 48)])
part("Rudder pushrod 1.5 mm", C_STEEL, [cyl("x", -9.3, 46, 0.75, 801, 851)])
part("Rudder horn (printed PET-CF, bonded into the rudder)", C_PRINT, [box(849, 853, -10.5, -3, 44, 48)])

# ---- 2-axis camera gimbal in a clear 60 mm dome on the nose. The nose is a module that comes off with two screws:
# printed nose ring + dome (both built in cad/build_airframe.py), pan frame on two pivot screws in the ring,
# camera cradle on the tilt servo in the frame, pan servo on a shelf behind, driving the frame with a pushrod.
CX, CZ = -333.0, -20.5                  # pan axis x, tilt axis height (the dome centre is 5 mm ahead, at x = -338)
DOME_X, DOME_R, RING_BORE = -338.0, 30.0, 27.5
PSX = -285.0                            # pan servo output axis
part("Gimbal pan frame (printed PET-CF)", C_PRINT,
     [box(CX - 5, CX + 5, -14.5, 14.5, CZ - 22, CZ - 19), box(CX - 5, CX + 5, -14.5, 14.5, CZ + 18.5, CZ + 21.5),
      box(CX - 5, CX + 5, -14.5, -12, CZ - 19, CZ + 18.5), box(CX - 14, CX + 14, 12, 14.5, CZ - 19, CZ + 18.5),
      box(CX - 4, CX + 4, -4, 4, CZ + 21.5, CZ + 26.5), box(CX - 4, CX + 4, -4, 4, CZ - 26.5, CZ - 22),
      cyl("z", CX, 10, 2, CZ + 21.5, CZ + 23.6)])
part("Gimbal tilt servo (4 g sub-micro)", C_SERVO, [box(CX - 10, CX + 10, 16, 24.5, CZ - 10, CZ + 9), box(CX - 13.5, CX + 13.5, 14.5, 16, CZ - 6, CZ + 6),
                                                   cyl("y", CX, CZ, 2.0, 11.8, 16)], mass_g=5)
part("Gimbal tilt cradle (printed PET-CF)", C_PRINT, [box(CX - 9, CX + 11.4, 10, 11.8, CZ - 8, CZ + 8), box(CX - 9, CX + 11.4, -11.8, -10, CZ - 8, CZ + 8),
                                                     box(CX + 11.4, CX + 13, -11.8, 11.8, CZ + 3.5, CZ + 8)])
part("Gimbal pan servo (9 g)", C_SERVO, [box(PSX - 6, PSX + 17, -6.1, 6.1, -24.5, -2), box(PSX - 10.5, PSX + 21.5, -6.1, 6.1, -8.5, -6),
                                        cyl("z", PSX, 0, 2.4, -2, 1.5)], mass_g=11)
part("Gimbal pan servo arm", C_WHT, [box(PSX - 1.5, PSX + 1.5, -1.5, 11.5, 1.5, 3)])
part("Gimbal pan pushrod 1.2 mm", C_STEEL, [cyl("x", 10, 3.8, 0.6, CX, PSX)])
part("Nose module shelf and tabs (printed ABS, one piece with the nose ring)", C_PRINT,
     [box(-326, -262, 28.5, 31, -30.5, -10.5), box(-326, -306, -31, -28.5, -30.5, -10.5),
      box(-321, -311, 25, 28.5, -25.5, -15.5), box(-321, -311, -28.5, -25, -25.5, -15.5),
      box(-296, -291.4, -10, 28.5, -12, -8.5), box(-267.6, -262, -10, 28.5, -12, -8.5),
      box(-291.4, -267.6, 6.4, 10, -12, -8.5), box(-291.4, -267.6, -10, -6.4, -12, -8.5)])

# ---- rear motor plate (the motor screws go into it from below, off the aircraft; the plate screws on from above)
part("Rear motor plate (3 mm aluminium, CNC)", C_STEEL, [box(RX - 29, RX + 29, -9, 9, 52, 55), cyl("z", RX, 0, 19, 52, 55)])

# ---- antennas (bonded into their holes)
part("VTX antenna (LHCP stub)", C_ANT, [cyl("z", -242, -30, 7.5, 23, 68)], mirror=True)
part("ELRS antenna, vertical", C_ANT, [cyl("z", 205, -24, 1.5, 15, 80)])
part("ELRS antenna, horizontal", C_ANT, [cyl("y", 244, -12, 1.5, 40, 105)])

# ====================================================================================================== cut-outs
# target (a key the generator maps to a body), primitive, name
CUTS = []


def cut(target, prim, name, mirror=False):
    CUTS.append(dict(target=target, prim=prim, name=name, mirror=mirror))


# wing: two wire tunnels hot-wired into the core before skinning, and the feeds to the nacelle and the servo
cut("wing", cyl("y", 44, 2.0, 4.3, -432, -45), "Wing wire tunnel, front (8 mm; a 12 mm one leaves no foam above it)", mirror=True)
cut("wing", cyl("y", 82, 3, 3, -351, -45), "Wing wire tunnel, rear (6 mm)", mirror=True)
cut("wing", cyl("x", NY, 0, 5.2, 6, 50), "Nacelle feed bore", mirror=True)
cut("wing", cyl("x", -350, 3, 3, 82, 96), "Aileron servo lead bore", mirror=True)
cut("wing", box(96, 104, -353, -347, -12, -5), "Aileron servo arm slot", mirror=True)
cut("wing", box(105, 125, -61, -45, -4.2, 8.2), "Root block pocket", mirror=True)
cut("wing_r", box(28, 52, 418, 442, -9, 7), "Airspeed sensor pocket (stbd, from below)")
cut("wing_r", cyl("x", 430, 2, 3, 9, 29), "Pitot hose bore")
cut("aileron", box(158.5, 163.5, -351.5, -348.5, -8, 8), "Horn slot", mirror=True)
# fuselage side walls: slots the wing pigtails pass through, hole for the wing bolt
for tgt_ in ("fus", "doubler"):
    cut(tgt_, box(34, 54, -51, -39.5, -3, 9.5), "Wing power pigtail slot", mirror=True)
    cut(tgt_, cyl("y", 82, 3, 4.5, -51, -39.5), "Wing signal pigtail hole", mirror=True)
    cut(tgt_, cyl("y", 115, 2, 1.7, -51, -39.5), "Wing bolt hole", mirror=True)
cut("doubler", cyl("y", SPAR_X, SPAR_Z, 6.15, -51, -39.5), "Spar hole", mirror=True)
cut("doubler", cyl("y", 165, 0.62, 2.1, -51, -39.5), "Locating pin hole", mirror=True)
cut("bulk300", cyl("x", 0, BZ, 8.15, 298, 302), "Boom hole")
cut("bulk300", cyl("x", 6, -21, 2.6, 298, 302), "Wire hole")
cut("bulk300", cyl("x", -6, -21, 2.6, 298, 302), "Wire hole")
cut("bulk300", cyl("x", -9.5, -17.5, 2.0, 298, 302), "Wire hole")
cut("collar", cyl("x", 0, BZ, 8.1, 439, 443), "Boom hole")
cut("fus", cyl("z", -300, 0, 6, -76, -58), "VTX cooling air inlet")
cut("fus", cyl("z", -232, 0, 6, -78, -60), "VTX cooling air outlet")
cut("fus", box(-372, -326, -60, 60, -80, 40), "Nose cut off for the dome module")
cut("fus", box(-326.5, -300, 24.8, 31.2, -31, -10), "Nose module tab recess", mirror=True)
cut("fus", cyl("z", -242, -30, 7.6, 12, 30), "VTX antenna hole", mirror=True)
cut("fus", cyl("y", 244, -12, 1.8, 36, 52), "ELRS antenna hole")
cut("hatch2", cyl("z", 205, -24, 1.8, 8, 30), "ELRS antenna hole")
cut("fus", cyl("x", 0, 6.5, 3.6, 340, 366), "Rear motor wire duct, front end")
cut("fus", box(339.5, 347.5, -1, 16.5, 3.5, 10.2), "Phase wire crossover notch in the roof")
# tail boom is a tube
cut("boom", cyl("x", 0, BZ, 7, 299, 931), "Boom bore (16 x 14 tube)")
cut("boom", cyl("y", 764, BZ, 3, -9, -6), "Servo lead exit hole (port side, on the neutral axis)")
cut("stab", cyl("x", 0, BZ, 8.15, 770, 880), "Boom saddle groove")
cut("stab", box(791.5, 828.5, -1.7, 1.7, -2, 10), "Fin tongue slot")
cut("fin", box(791.5, 828.5, -1.7, 1.7, 0, 34.3), "Fin tongue slot")
cut("tmount", box(791.5, 828.5, -1.7, 1.7, -3.2, 2), "Fin tongue slot")
cut("elevator", cyl("y", 842, 5, 1.1, -41, -7), "Joiner bore", mirror=True)
cut("elevator_l", box(846.5, 851.5, -39.5, -36.5, -1, 9), "Horn slot")
cut("rudder", box(848.5, 853.5, -6, 6, 43.5, 48.5), "Horn slot")
# nacelle: the pinion and the gear sector must be reachable, so the side of the pod is open and closed by a cover
cut("pod", cyl("x", NY, 0, 5.2, -3, 15), "Power lead port (10.4 mm)", mirror=True)
cut("pod", box(PIN_X - 15.5, PIN_X + 16, NY - 41, NY - 12.5, -15.5, 15.5), "Pinion access window", mirror=True)
cut("pod", box(PIN_X - 11.3, PIN_X + 27.3, NY - 4.2, NY + 41, -5.3, 5.3), "Servo lug slot", mirror=True)
cut("head", cyl("x", NY + MB, MB, 3.1, PX - 28.01, PX - 30.5), "Motor screw head recess", mirror=True)
cut("head", cyl("x", NY + MB, -MB, 3.1, PX - 28.01, PX - 30.5), "Motor screw head recess", mirror=True)
cut("head", cyl("x", NY - MB, MB, 3.1, PX - 28.01, PX - 30.5), "Motor screw head recess", mirror=True)
cut("head", cyl("x", NY - MB, -MB, 3.1, PX - 28.01, PX - 30.5), "Motor screw head recess", mirror=True)
# rear pylon: recesses for the motor screw heads under the plate, wire hole beside the motor
for sx in (-1, 1):
    for sy in (-1, 1):
        cut("pylon", cyl("z", RX + sx * MB, sy * MB, 3.3, 48.5, 52.1), "Motor screw head recess")
cut("pylon", cyl("z", RX - 19, 4, 3.3, 44, 53), "Phase wire hole")
cut("mplate", cyl("z", RX - 19, 4, 3.3, 51, 56), "Phase wire hole")
cut("mplate", cyl("z", RX, 0, 5, 51, 56), "Shaft clearance")

# ====================================================================================================== fasteners
# kind: "shcs" (ISO 4762), "button" (ISO 7380), "set" (ISO 4026), "nut", "locknut", "washer"; size "M3"; length mm.
# at = seat point (under the head), head = direction the head points to (the driver comes from there).
# holes = [(target, radius, depth)] clearance / pilot holes cut along the shank from the seat.
# access = free length the driver needs above the head; state = parts that are off / not yet fitted when it is driven.
FASTENERS = []
AX = {"+x": (1, 0, 0), "-x": (-1, 0, 0), "+y": (0, 1, 0), "-y": (0, -1, 0), "+z": (0, 0, 1), "-z": (0, 0, -1)}


def fast(name, kind, size, length, at, head, holes=(), access=60, state=(), mirror=False, tilt=False, note="", tool=""):
    FASTENERS.append(dict(name=name, kind=kind, size=size, length=length, at=tuple(float(v) for v in at), head=head,
                          holes=list(holes), access=access, state=tuple(state), mirror=mirror, tilt=tilt, note=note, tool=tool))


# ---- front motors: M3x8 from behind the plate (2.5 mm recess -> 4.5 mm into the motor). The tongue is in the way
# once the head is on the pod, so the motor goes on the head first and the head is pinned to the pod afterwards.
for sy in (-1, 1):
    for sz in (-1, 1):
        fast("Front motor screw", "shcs", "M3", 8, (PX - 30.5, NY + sy * MB, sz * MB), "+x", holes=[("head", 1.7, 4)],
             access=40, state=("Tilt pod", "Tilt shaft", "Bearing", "Tilt pinion", "Gear cover", "Tilt servo", "Wing panel",
                               "Servo cover", "Fuselage"),
             mirror=True, tilt=True, tool="2.5 mm hex", note="fit the motor to the head before the head goes on the pod")
for s in (1, -1):
    fast("Tilt shaft set screw", "set", "M3", 4, (PX, NY + s * 16, -9.2), "-z", access=40, mirror=True, tilt=True, tool="1.5 mm hex",
         note="on a flat filed on the shaft; loosen both to push the shaft out sideways")
for s in (1, -1):
    fast("Pod through-bolt", "shcs", "M3", 45, (35, NY + s * 13, 18.0), "+z",
         holes=[("pod", 1.6, 46), ("wing", 3.0, 46)], access=60, mirror=True, tool="2.5 mm hex",
         note="through a 6 mm CF sleeve bonded in the wing; the pod itself is bonded to the skin")
    fast("Pod through-bolt nut", "locknut", "M3", 0, (35, NY + s * 13, -18.5), "-z", access=20, mirror=True, tool="5.5 mm socket")
for dx in (-9, 25):
    fast("Tilt servo screw", "shcs", "M2", 8, (PIN_X + dx, NY - 2.5, 3.2), "+y", holes=[("pod", 0.8, 9)], access=50,
         state=("Servo cover",), mirror=True, tool="1.5 mm hex", note="self-tapping into the printed pod (1.6 mm pilot)")
fast("Pinion screw", "shcs", "M3", 6, (PIN_X, NY - 19, 0), "-y", access=40, state=(), mirror=True, tool="2.5 mm hex",
     note="into the servo output shaft, through the hole in the gear cover")
for sz in (-1, 1):
    fast("Gear cover screw", "shcs", "M2", 8, (PIN_X + 13, NY - 26, sz * 12.5), "-y", holes=[("gcover", 1.1, 6), ("pod", 0.8, 14)],
         access=40, mirror=True, tool="1.5 mm hex", note="self-tapping into the printed pod")
fast("Front prop nut", "locknut", "M5", 0, (PX - 80, NY, 0), "-x", access=30, mirror=True, tilt=True, tool="8 mm spanner")

# ---- rear motor
for sx in (-1, 1):
    for sy in (-1, 1):
        fast("Rear motor screw", "shcs", "M3", 6, (RX + sx * MB, sy * MB, 52.0), "-z", holes=[("mplate", 1.7, 4)], access=30,
             state=("Rear motor pylon", "Fuselage", "Tail boom", "Rear ESC", "Avionics hatch"), tool="2.5 mm hex",
             note="fit the motor to the plate on the bench, then screw the plate to the pylon")
for sx in (-1, 1):
    fast("Rear motor plate screw", "shcs", "M3", 8, (RX + sx * 25, 0, 55.0), "+z", holes=[("mplate", 1.7, 4), ("pylon", 2.0, 9)],
         access=60, tool="2.5 mm hex", note="into an M3 heat-set insert in the pylon top")
fast("Rear prop nut", "locknut", "M5", 0, (RX, 0, RPZ + 37), "+z", access=30, tool="8 mm spanner")

# ---- tail
for x in (782, 824):
    fast("Tail mount pinch bolt", "shcs", "M3", 25, (x, -11.5, -18), "-y", access=50, tool="2.5 mm hex")
    fast("Tail mount pinch nut", "locknut", "M3", 0, (x, 11.5, -18), "+y", access=20, tool="5.5 mm socket")
for x in (790, 822):
    for y in (-13.5, 13.5):
        fast("Stab bolt (nylon)", "shcs", "M3", 16, (x, y, 7.0), "+z", holes=[("stab", 1.7, 9), ("tmount", 1.3, 12)], access=60,
             tool="2.5 mm hex", note="nylon, tapped into the printed tail mount; shear point in a crash")
for x in (786.75, 816.25):
    fast("Elevator servo screw", "shcs", "M2", 8, (x, -27.5, -12), "-y", holes=[("tmount", 0.8, 9)], access=40, tool="1.5 mm hex",
         note="self-tapping into the lug posts")

# ---- fuselage
for y in (-16, 16):
    fast("GPS mast screw", "shcs", "M2", 12, (235, y, 24.5), "+z", holes=[("gpsm", 1.1, 8), ("hatch2", 1.1, 12)], access=45,
         tool="1.5 mm hex", note="into an M2 nut on the backing plate inside the hatch; outside the GPS tray so the driver passes it")
    fast("GPS mast nut", "nut", "M2", 0, (235, y, 15.2), "-z", access=10, state=("*",), note="pressed into the backing plate before it is bonded in")
for x in (-162.5, -137.5):
    for y in (-22, 22):
        fast("Skid clamp screw", "shcs", "M3", 25, (x, y, -84.0), "-z", holes=[("sclamp", 1.7, 14), ("fus", 1.7, 22)], access=60,
             tool="2.5 mm hex", note="into a T-nut in the nut plate on the floor")
fast("Battery hatch screw (nylon)", "button", "M3", 16, (-32, 0, 26.4), "+z", holes=[("hatch", 1.7, 20)], access=60, tool="2 mm hex",
     note="into the nut in the screw plate; the hatch nose is held by its tongue")
fast("Avionics hatch screw (nylon)", "button", "M3", 16, (270, 0, 18.4), "+z", holes=[("hatch2", 1.7, 20)], access=60, tool="2 mm hex",
     note="into the nut in the screw plate; the hatch nose is held by its tongue")
fast("Wing bolt", "shcs", "M3", 16, (115, -41.7, 2), "+y", access=22, state=("Avionics hatch", "GPS"), mirror=True,
     tool="2.5 mm L-key, short leg", note="from inside the fuselage into the insert in the wing root block")
for sx in (-1, 1):
    for sy in (-1, 1):
        fast("FC screw", "shcs", "M3", 10, (124 + sx * 15.25, sy * 15.25, -11.4), "+z", access=40, state=("Avionics hatch", "GPS"),
             tool="2.5 mm hex", note="through the rubber standoff into a nut under the tray")
for y in (-14, 14):
    fast("Sled screw", "shcs", "M3", 8, (-206, y, -29.0), "+z", access=60, state=("Battery hatch",), tool="2.5 mm hex",
         note="into an M3 nut bonded under the nose floor")
for sx in (-1, 1):
    for sy in (-1, 1):
        fast("VTX nut", "nut", "M2", 0, (-238 + sx * 12.85, sy * 12.85, -31.0), "-z", access=10, state=("*",),
             note="the VTX's own four M2 screws clamp it to the sled; done on the bench")

# ---- gimbal / nose module
fast("Gimbal pan pivot screw, top", "shcs", "M2", 12, (CX, 0, CZ + 34.4), "+z", holes=[("nosering", 1.1, 9)], access=40, tool="1.5 mm hex",
     note="through the nose ring into the pan frame's top boss; a pivot, so leave it a quarter turn loose with thread lock")
fast("Gimbal pan pivot screw, bottom", "shcs", "M2", 12, (CX, 0, CZ - 34.4), "-z", holes=[("nosering", 1.1, 9)], access=40, tool="1.5 mm hex",
     note="through the nose ring into the pan frame's bottom boss")
for sy in (-1, 1):
    fast("Nose module screw", "button", "M3", 8, (-316, sy * 35.6, CZ), "+y" if sy > 0 else "-y", holes=[("fus", 1.7, 7)], access=40,
         tool="2 mm hex", note="through the fuselage side into an M3 insert in the module's tab; two screws take the whole nose off")
for x in (PSX - 8.3, PSX + 19.3):
    fast("Gimbal pan servo screw", "shcs", "M2", 8, (x, 0, -6), "+z", access=40, state=("*",), tool="1.5 mm hex",
         note="self-tapping into the shelf; done on the bench with the nose module off")
fast("Gimbal tilt pivot screw", "shcs", "M2", 4, (CX, -14.5, CZ), "-y", access=30, state=("*",), tool="1.5 mm hex",
     note="port pivot: through the frame arm, threaded into the cradle; bench, before the frame goes into the ring")
for x in (CX - 11.8, CX + 11.8):
    fast("Gimbal tilt servo screw", "shcs", "M2", 6, (x, 16, CZ), "+y", access=30, state=("*",), tool="1.5 mm hex",
         note="self-tapping through the servo lug into the starboard frame arm; bench")
for sy in (-1, 1):
    fast("Camera screw", "shcs", "M2", 4, (CX + 5, sy * 11.8, CZ + 4), "+y" if sy > 0 else "-y", access=30, state=("*",),
         tool="1.5 mm hex", note="through the cradle into the camera's side threads; bench")

# ====================================================================================================== wires
# name, outer diameter of the wire or bundle, colour, waypoints, mirror, what it is
WIRES = []


def planar(pts):
    """a segment that changes x, y and z at once cannot be drawn in a flat sketch: do its smallest step first"""
    out = [tuple(float(v) for v in pts[0])]
    for q in pts[1:]:
        p0, q = out[-1], tuple(float(v) for v in q)
        d = [abs(q[i] - p0[i]) for i in range(3)]
        if min(d) > 1e-6:
            k = d.index(min(d))
            out.append(tuple(q[i] if i == k else p0[i] for i in range(3)))
        out.append(q)
    return out


def wire(name, od, colour, pts, mirror=False, what="", awg=None, n=1):
    pts = planar(pts)
    WIRES.append(dict(name=name, od=od, colour=colour, pts=[tuple(float(v) for v in p) for p in pts], mirror=mirror,
                      what=what, awg=awg, n=n))


# ---- battery -> FC (12 AWG, 4.5 mm): XT60 under the battery hatch, pigtail along the starboard side above the pack
wire("Battery lead +", 4.5, C_RED, [(BXC - 63, 20, -26), (-100, 20, -26), (-100, 36.5, -26), (-100, 36.5, -18)], awg=12, what="pack to XT60")
wire("Battery lead -", 4.5, C_BLK, [(BXC - 63, 8, -26), (-108, 8, -26), (-108, 31.5, -26), (-108, 31.5, -18)], awg=12, what="pack to XT60")
wire("FC battery pigtail +", 4.5, C_RED, [(-80, 36.5, -9), (60, 36.5, -9), (88, 36.5, -9), (88, 5, -9), (99, 5, -9), (99, 5, -10.6)],
     awg=12, what="XT60 to FC battery pad")
wire("FC battery pigtail -", 4.5, C_BLK, [(-80, 31.5, -15), (60, 31.5, -15), (83, 31.5, -15), (83, -5, -15), (83, -5, -9), (99, -5, -9),
                                           (99, -5, -10.6)], awg=12, what="XT60 to FC battery pad")
# ---- FC -> wing power connectors (14 AWG, 3.6 mm): over the FC, then under the spar to the XT60 ahead of it
wire("Wing power +", 3.6, C_RED, [(149, -10, -10.6), (149, -10, -3.5), (98, -10, -3.5), (90, -10, -6), (46, -10, -6), (46, -26, -6),
                                 (46, -26, 12), (46, -30, 12)], mirror=True, awg=14, what="FC ESC pad to the wing XT60")
wire("Wing power -", 3.6, C_BLK, [(149, -5.5, -10.6), (149, -5.5, -3.5), (98, -5.5, -3.5), (90, -5.5, -6), (41.5, -5.5, -6), (41.5, -26, -6),
                                 (41.5, -26, 6), (41.5, -30, 6)], mirror=True, awg=14, what="FC ESC pad to the wing XT60")
# ---- wing: power to the ESC in the nacelle (root slot -> front tunnel -> feed bore -> ESC bay)
wire("Nacelle power +", 3.6, C_RED, [(42.1, -38, 0.4), (42.1, -271.9, 0.4), (42.1, -271.9, -1), (4, -271.9, -1), (-8, -271.9, -4),
                                    (-8, -271.9, -14.2)], mirror=True, awg=14, what="wing XT60 to ESC")
wire("Nacelle power -", 3.6, C_BLK, [(45.9, -38, 0.4), (45.9, -268.1, 0.4), (45.9, -268.1, -1), (4, -268.1, -1), (-5, -268.1, -4),
                                    (-5, -268.1, -14.2)], mirror=True, awg=14, what="wing XT60 to ESC")
wire("Nacelle signal cable (ESC signal + tilt servo)", 3.4, C_SIG, [(40, -37, -3), (42.2, -42, 3.9), (42.2, -52, 3.9), (42.2, -270, 3.9),
                                                                     (40, -270, 2.2), (2, -270, 2.2), (-20, -270, 4.5), (-50, -262, 4.5)],
     mirror=True, n=6, what="3 wires ESC signal/telemetry/ground, 3 wires tilt servo")
wire("ESC signal branch", 2.2, C_SIG, [(-20, -270, 4.5), (-20, -270, -14.2)], mirror=True, n=3, what="signal, telemetry, ground")
wire("Tilt servo lead", 2.6, C_SIG, [(-50, -262, 4.5), (-50, -259, -1.2), (-53, -259, -1.2), (-57, -259, -1.2)], mirror=True, n=3,
     what="8.4 V, ground, signal")
# ---- phase wires ESC -> motor: side by side through the duct under the pivot, with a loop for the tilt travel
for i, dy in enumerate((-3.2, 0, 3.2)):
    wire("Front phase wire %d" % (i + 1), 2.6, C_YEL, [(-45, NY + dy, -17), (-52, NY + dy, -13.2), (-97, NY + dy, -13.2),
                                                        (-118, NY + dy, -18), (-140, NY + dy, -19), (-146, NY + dy, -17.5)],
         mirror=True, awg=16, what="ESC to motor; 25 mm of slack lets the head tilt to 105 deg")
# ---- wing: aileron servo lead (rear tunnel)
wire("Aileron servo lead", 2.6, C_SIG, [(82, -38, 3), (82, -45, 3), (82, -350, 3), (95, -350, 3)], mirror=True, n=3,
     what="5 V, ground, signal")
# ---- starboard wing only: airspeed I2C through the front tunnel, on past the nacelle to the sensor
wire("Airspeed I2C cable", 2.4, C_SIG, [(36, 37, -4), (36, 39.3, -4), (36, 39.3, 0.3), (45.6, 39.3, 0.3), (45.6, 42, 4.1), (45.6, 419, 4.1), (45.6, 425, 3)],
     n=4, what="5 V, ground, SDA, SCL")
wire("Pitot hose (total)", 3.0, C_TUBE, [(12, 430, 2.9), (29, 430, 2.9)], what="silicone 3 x 1.5")
wire("Pitot hose (static)", 3.0, C_TUBE, [(12, 430, -0.3), (29, 430, -0.3)], what="silicone 3 x 1.5")
# ---- fuselage: signal cables from the FC pin headers to the wing connectors
wire("Nacelle signal harness", 3.4, C_SIG, [(118, -16, -6), (118, -16, -3.5), (118, -30, -3.5), (96, -30, -3.5), (88, -30, -8), (40, -30, -8),
                                           (40, -34, -4)], mirror=True, n=6, what="ESC signal x3, tilt servo x3 (+4 airspeed on the starboard side)")
wire("Aileron harness", 2.6, C_SIG, [(124, -16, -6), (124, -16, -1), (124, -18, -1), (94, -18, -1), (94, -28, 3), (88, -33, 3)], mirror=True, n=3,
     what="5 V, ground, signal")
# ---- BEC
wire("BEC input", 2.4, C_RED, [(160, 26, -14), (153, 26, -14), (153, 12, -14), (150, 12, -10.6)], n=2, what="battery voltage to the BEC")
wire("BEC output to the FC servo rail", 2.4, C_SIG, [(160, 30, -14), (152, 30, -14), (152, 30, -1.5), (132, 30, -1.5), (132, 16, -1.5), (132, 16, -3)],
     n=2, what="8.4 V to the tilt servo pins only")
# ---- rear ESC and motor: along the tray edges, then down the tail cone
wire("Rear ESC power +", 3.6, C_RED, [(151, 10, -10.6), (156.5, 10, -10.6), (156.5, 36, -17), (261, 36, -17), (298, 6, -21), (303, 6, -21)], awg=14, what="FC ESC pad to rear ESC")
wire("Rear ESC power -", 3.6, C_BLK, [(151, -10, -10.6), (156.5, -10, -10.6), (156.5, -36, -17), (261, -36, -17), (298, -6, -21), (303, -6, -21)], awg=14, what="FC ESC pad to rear ESC")
wire("Rear ESC signal", 2.2, C_SIG, [(121, -16, -6), (121, -16, -2), (148, -33, -2), (160, -33, -17.5), (256, -32.5, -17.5), (300, -9.5, -17.5),
                                    (303, -2, -17.5), (304, 0, -17)], n=3, what="signal, telemetry, ground")
wire("Rear phase wires (3 x 16 AWG)", 5.6, C_YEL, [(340, 0, -21), (343.5, 0, -21), (343.5, 13, -21), (343.5, 13, 6.5),
                                                  (343.5, 0, 6.5), (386, 0, 6.5), (389, 3.5, 12), (390, 4, 44), (390, 4, 56)],
     n=3, awg=16, what="ESC up the pylon to the motor")
# ---- tail servos: along the tray edge, inside the boom, out through the port-side hole
wire("Elevator servo lead", 2.6, C_SIG, [(127.5, 16, -3), (127.5, 16, 0.5), (127.5, 36.5, 0.5), (150, 36.5, -13.5), (200, 36.5, -13.5), (292, 3, -6),
                                        (300, 2.5, -5), (760, 2.5, -5), (764, -3, -5), (764, -16, -5), (764, -16, -12), (790, -16, -12)], n=3,
     what="5 V, ground, signal; extension plug at the boom exit")
wire("Rudder servo lead", 2.6, C_SIG, [(121, 16, -3), (121, 16, 3.5), (121, 36.5, 3.5), (150, 36.5, -10.5), (200, 36.5, -10.5), (292, -3, -4),
                                      (300, -2.5, -5), (760, -2.5, -5), (764, -3, -5), (764, -10.5, -5), (764, -10.5, -2), (770, -10.5, 4), (776, -8, 30),
                                      (790, -7.5, 30)],
     n=3, what="5 V, ground, signal; extension plug at the boom exit so the tail comes off")
# ---- GPS / compass, receiver, VTX
wire("GPS + compass cable", 3.2, C_SIG, [(133.5, -16, -6), (133.5, -16, 9), (150, -26, 9), (235, -3, 9), (235, 0, 12), (235, 0, 62)], n=6,
     what="5 V, ground, TX, RX, SDA, SCL; unplug at the GPS to lift the hatch")
wire("Receiver cable", 2.6, C_SIG, [(114, -16, -6), (114, -16, -1), (114, -24, -1), (160, -24, -1), (190, -22, -17), (200, -22, -17)], n=4,
     what="5 V, ground, CRSF TX, RX")
wire("ELRS antenna coax 1", 1.4, C_COAX, [(224, -22, -16), (228, -24, -16), (228, -24, 4), (205, -24, 4), (205, -24, 15)], what="U.FL coax")
wire("ELRS antenna coax 2", 1.4, C_COAX, [(224, -18, -16), (236, -14, -16), (244, -12, -14), (244, -12, -12), (244, 40, -12)], what="U.FL coax")
wire("VTX cable", 2.8, C_SIG, [(116, -16, -6), (116, -16, 6.5), (116, -20.5, 6.5), (100, -20.5, 6.5), (95, -37.5, 6.5), (95, -37.5, -8),
                              (-150, -37.5, -8), (-200, -24, -8), (-215, -24, -8), (-215, -7.4, -8), (-215, -7.4, -14), (-221, -7.4, -14)], n=4,
     what="battery voltage, ground, MSP TX, RX")
wire("VTX antenna coax", 1.4, C_COAX, [(-238, -6, -6), (-238, -6, 4), (-242, -30, 4), (-242, -30, 23)], mirror=True, what="U.FL to SMA pigtail")
wire("Camera MIPI cable", 3.0, C_COAX, [(CX + 11.4, 0, CZ - 6), (-306, 0, CZ - 6), (-300, -14, CZ - 6), (-258, -14, CZ - 6), (-258, -7.4, -20),
                                       (-255, -7.4, -20)],
     what="140 mm MIPI coax, with a loop behind the camera for pan and tilt; unplug at the VTX to take the nose off")
wire("Gimbal pan servo lead", 2.6, C_SIG, [(127, -16, -6), (127, -16, 5), (100, -38, 5), (100, -38, -12), (-150, -38, -12),
                                          (-240, -33, -12), (-262, -21, -12), (-262, -21, -15), (-262, 0, -15), (-268, 0, -15)], n=3,
     what="5 V, ground, signal; extension plug behind the nose module")
wire("Gimbal tilt servo lead", 2.6, C_SIG, [(129.6, -16, -6), (129.6, -16, 8), (103, -38, 8), (103, -38, -15.5), (-150, -38, -15.5),
                                           (-240, -30, -15.5), (-258, -18, -15.5), (-300, -18, -15.5), (-308, 20, -15.5), (-323, 20, -15.5)], n=3,
     what="5 V, ground, signal; loop for the pan travel; extension plug behind the nose module")

# ====================================================================================================== joints
# every joint that is not a threaded fastener
JOINTS = [
    ("Wing panel to fuselage", "slides on the 12x10 spar and the 4 mm pin; held by one M3 wing bolt per side"),
    ("Tilt pod to wing", "epoxy + micro-balloons over the whole grip, plus two M3 through-bolts"),
    ("Nacelle tail fairing to wing", "slides on from the trailing edge, taped to the pod"),
    ("ESC cover / servo cover to pod", "fibre-tape hinge and tape latch"),
    ("695 bearings in the pod", "light press fit in the 13.1 mm seats, kept in by the head cheeks"),
    ("Tilt pinion on the servo", "spline socket + M3 pinion screw"),
    ("Rear pylon to tail boom", "epoxy fillet + glass-tow wrap; bonded into the foam pocket"),
    ("Tail boom to fuselage", "bonded through the tail cone, 140 mm engagement"),
    ("Fin to stab", "bonded, with the 3 mm ply tongue through the stab into the tail mount"),
    ("Stab + fin unit to tail mount", "four M3 nylon bolts"),
    ("Tail mount to boom", "split clamp, two M3 pinch bolts"),
    ("Ventral fin / skid to boom", "bonded with a glass strap"),
    ("Rudder servo in the fin", "bonded into its pocket (silicone), taped over"),
    ("Aileron servo in the wing", "bonded into its pocket (silicone) under a taped hatch"),
    ("Control surfaces", "fibre-tape top hinges; printed horns bonded into slots; 1.5 mm pushrods with Z-bends"),
    ("Bulkheads, avionics tray, nose floor, nut plates", "bonded to the fuselage shell with epoxy fillets"),
    ("Hatches", "ply tongue at the nose, one M3 nylon screw at the tail"),
    ("VTX on the sled", "its own four M2 screws into nuts under the sled"),
    ("Camera in the gimbal cradle", "two M2 screws into the camera's side threads"),
    ("Nose module", "nose ring bonded to nothing: it plugs onto the fuselage front and is held by two M3 screws through the sides"),
    ("Camera dome", "60 mm clear hemisphere, bonded into the rebate of the nose ring with canopy glue"),
    ("Gimbal", "pan frame on two pivot screws in the nose ring, driven by a pushrod from the pan servo on the shelf; cradle on the tilt servo spline and a pivot screw"),
    ("Sled in the nose", "slides in on the nose floor; two M3 screws at its tail"),
    ("FC on the tray", "four M3 screws through rubber standoffs"),
    ("Receiver, BEC, ESCs, capacitors, airspeed sensor", "double-sided foam tape + a cable tie where there is a slot"),
    ("Battery", "hook-and-loop strap around the pack and the printed spacer"),
    ("Antennas, pitot tube", "bonded into their holes"),
    ("Front skid bow", "trapped by the skid clamp, four M3 screws"),
    ("Props", "M5 lock nut on the motor shaft"),
]


PART_TARGETS = {"mplate": "Rear motor plate", "doubler": "Wing root doubler", "bulk300": "Boom bulkhead", "collar": "Boom collar"}
CAD_MIRRORED = {"wing", "aileron", "elevator", "pod", "head", "gcover"}      # bodies rCAD mirrors itself: cut the port one only


def all_items(items):
    """expand mirror=True items into explicit port (L) and starboard (R) copies"""
    out = []
    for it in items:
        if not it.get("mirror"):
            out.append(dict(it, side=""))
            continue
        out.append(dict(it, side="L", name=it["name"] + " L"))
        m = dict(it, side="R", name=it["name"] + " R")
        if "prims" in it:
            m["prims"] = [mirror_prim(p) for p in it["prims"]]
        if "prim" in it:
            m["prim"] = mirror_prim(it["prim"])
        if "pts" in it:
            m["pts"] = [(x, -y, z) for x, y, z in it["pts"]]
        if "at" in it:
            m["at"] = (it["at"][0], -it["at"][1], it["at"][2])
            m["head"] = {"+y": "-y", "-y": "+y"}.get(it["head"], it["head"])
        out.append(m)
    return out


def wire_length(w):
    p = np.array(w["pts"])
    return float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum())


if __name__ == "__main__":
    ws = all_items(WIRES)
    print(len(all_items(PARTS)), "parts,", len(all_items(CUTS)), "cuts,", len(all_items(FASTENERS)), "fasteners,", len(ws), "wires,",
          round(sum(wire_length(w) for w in ws)), "mm of wire")
