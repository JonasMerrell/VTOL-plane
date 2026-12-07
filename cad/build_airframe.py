"""Generate the full VTOL airframe in rCAD from design/params.json.

Writes cad/build_airframe.script.json (a list of rCAD tool calls) and runs it with
`rcad run`, saving the document to cad/VTOL Plane.json.

Axes: X aft from the wing-root leading edge, Y right (starboard), Z up. mm.
The port (-Y) side is built and mirrored to starboard.
"""
import json, os, subprocess, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from geom import P, section

HERE = os.path.dirname(os.path.abspath(__file__))
OUT_DOC = os.path.join(HERE, "VTOL Plane.json")


class Script:
    """Collects rCAD tool calls per Part Studio (feature ids restart in each studio). Small studios keep the
    build fast: every call rebuilds the active studio."""
    def __init__(self):
        self.st, self.cur, self.post = [], 0, []
        self.use(0, "Airframe")

    def use(self, i, name=None):
        while len(self.st) <= i:
            self.st.append({"name": name or f"Part Studio {len(self.st) + 1}", "calls": [], "nid": 0, "names": []})
        self.cur = i

    @property
    def names(self):
        return self.st[self.cur]["names"]

    def _next(self):
        self.st[self.cur]["nid"] += 1
        return self.st[self.cur]["nid"]

    def postcall(self, tool, **args):          # document-level calls that run after every studio is built and named
        self.post.append({"tool": tool, "args": args})

    def call(self, tool, **args):
        self.st[self.cur]["calls"].append({"tool": tool, "args": args})

    def feature(self, fkind, name=None, **params):
        nid = self._next()
        a = {"kind": fkind, "params": params}
        if name: a["name"] = name
        self.call("add_feature", **a)
        return nid

    def sketch(self, plane, items, name=None):
        nid = self._next()
        a = {"plane": plane}
        if name: a["name"] = name
        self.call("create_sketch", **a)
        self.call("sketch_add", sketch_id=nid, items=items)
        return nid

    def derive(self, studio, bodies, label):
        """copies of another studio's parts (hidden helpers to cut against); returns their local body ids"""
        f = self.feature("derived", "Derived: " + label, studio=studio, bodies=[list(b) for b in bodies])
        for i in range(len(bodies)):
            self.names.append({"body": [f, i], "name": "(ref) " + label, "hidden": True})
        return [(f, i) for i in range(len(bodies))]

    def emit(self):
        calls = []
        for i, st in enumerate(self.st):
            if i:
                calls.append({"tool": "new_part_studio", "args": {"name": st["name"]}})
            if DEV and i == 0:        # dev build: only the printed-part studios
                calls.append(st["calls"][0]); continue
            calls += st["calls"]
            if st["names"]:
                calls.append({"tool": "set_parts", "args": {"parts": st["names"]}})
        return calls + self.post

    def plane(self, base, offset, name=None):
        return self.feature("plane", name, base={"kind": "origin_plane", "plane": base}, offset=str(offset))

    # planes: Front offset d -> plane at Y=-d (sketch x=X, y=Z)
    #         Right offset d -> plane at X=d  (sketch x=Y, y=Z)
    #         Top   offset d -> plane at Z=d  (sketch x=X, y=Y)
    def sketch_at(self, base, offset, items, name=None):
        if abs(offset) < 1e-9:
            return self.sketch(base.lower(), items, name)
        key = (base, round(float(offset), 4))
        cache = self.st[self.cur].setdefault("planes", {})
        if key not in cache:
            cache[key] = self.plane(base, key[1])
        return self.sketch({"kind": "feature_plane", "feature": cache[key]}, items, name)

    def name(self, body, name, color=None, material=None, finish=None, hidden=None):
        d = {"body": list(body), "name": name}
        if color: d["color"] = color
        if material: d["material"] = material
        if finish: d["finish"] = finish
        if hidden is not None: d["hidden"] = hidden
        self.names.append(d)

    def body(self, f, i=0):
        return {"kind": "body", "body": [f, i]}

    def sub(self, target, tools, keep=False, kind="subtract"):
        return self.feature("boolean", kind=kind, target=self.body(*target),
                            tools=[self.body(*t) for t in tools], keep_tools=keep)


def r3(a):
    return [[round(float(x), 3), round(float(y), 3)] for x, y in a]


def airfoil_items(pts):
    pts = r3(pts)
    return [{"type": "spline", "points": pts}, {"type": "line", "from": pts[-1], "to": pts[0]}]


def superellipse(w, h, zc, yc=0.0, n=2.6, m=40):
    t = np.linspace(0, 2 * np.pi, m, endpoint=False)
    c, s = np.cos(t), np.sin(t)
    y = yc + w / 2 * np.sign(c) * np.abs(c) ** (2 / n)
    z = zc + h / 2 * np.sign(s) * np.abs(s) ** (2 / n)
    return [{"type": "spline", "points": r3(np.c_[y, z]), "closed": True}]


def box_items(x0, x1, y0, y1):
    return [{"type": "rect", "corner1": [x0, y0], "corner2": [x1, y1]}]


def poly(pts):
    return [{"type": "polyline", "points": r3(pts), "closed": True}]


def circ(c, r):
    return [{"type": "circle", "center": [round(float(c[0]), 3), round(float(c[1]), 3)], "radius": r}]


def _ext(base, off, items, depth, name):
    k = S.sketch_at(base, off, items)
    return S.feature("extrude", name, profiles=[{"sketch": k}], depth=str(round(float(depth), 4)), op="new")


def yprism(items, y_hi, y_lo, name=None):      # sketch (X, Z), solid between Y = y_lo .. y_hi
    return _ext("Front", -y_hi, items, y_hi - y_lo, name)


def xprism(items, x0, x1, name=None):          # sketch (Y, Z), solid between X = x0 .. x1
    return _ext("Right", x0, items, x1 - x0, name)


def zprism(items, z0, z1, name=None):          # sketch (X, Y), solid between Z = z0 .. z1
    return _ext("Top", z0, items, z1 - z0, name)


def xbox(x0, x1, y0, y1, z0, z1, name=None):
    return zprism(box_items(x0, x1, y0, y1), z0, z1, name)


def cut(target, *tools, keep=False):       # one boolean for all the tools: booleans are the slow steps
    S.sub((target, 0), [(t, 0) for t in tools], keep=keep)


def join(target, *tools):
    S.sub((target, 0), [(t, 0) for t in tools], kind="union")


def gear_outline(m, z, cx, cz, phase_deg=0.0, sector=None, backlash=0.12, nf=5):
    """Involute spur gear outline (20 deg pressure angle) as (x, z) points, CCW. `sector=(a0, a1)` keeps the
    teeth whose centres lie in that angle range (deg) and closes the outline through the gear centre."""
    r = m * z / 2; al = np.radians(20); rb = r * np.cos(al); ra = r + m; rf = r - 1.25 * m
    half = np.pi / (2 * z) + (np.tan(al) - al) - backlash / (2 * r)      # half tooth angle on the base circle
    tmax = np.sqrt((ra / rb) ** 2 - 1); pitch = 2 * np.pi / z
    cs = [np.radians(phase_deg) + k * pitch for k in range(-z, 2 * z)]
    if sector:
        cs = [c for c in cs if np.radians(sector[0]) - 1e-9 <= c <= np.radians(sector[1]) + 1e-9]
    else:
        cs = [c for c in cs if -1e-9 <= c < 2 * np.pi - 1e-9]
    pol = []
    for c in cs:
        pol.append((rf, c - pitch / 2)); pol.append((rf, c - half))
        ts = np.linspace(0, tmax, nf)
        pol += [(rb * np.sqrt(1 + t * t), c - half + (t - np.arctan(t))) for t in ts]
        pol += [(rb * np.sqrt(1 + t * t), c + half - (t - np.arctan(t))) for t in ts[::-1]]
        pol.append((rf, c + half))
    pts = [(cx + q * np.cos(a), cz + q * np.sin(a)) for q, a in pol]
    if sector:
        a = cs[-1] + pitch / 2
        pts += [(cx + rf * np.cos(a), cz + rf * np.sin(a)), (cx, cz)]
    return pts


DEV = os.environ.get("VTOL_DEV")      # quick partial build of the printed parts into a scratch document
S = Script()
S.call("new_document", units="mm")
W, HT, VT, FM, RM, FU = P["wing"], P["htail"], P["vtail"], P["front_motors"], P["rear_motor"], P["fuselage"]

# ---------------------------------------------------------------- colours
C_FOAM = "#e8e4d8"; C_HATCH = "#d8d0bc"; C_CF = "#2b2b2b"; C_PRINT = "#e05a1a"
C_MOTOR = "#8a8f99"; C_PROP = "#3a6ea5"; C_ELEC = "#2f9e44"; C_BATT = "#1c7ed6"
C_VID = "#c92a2a"; C_SERVO = "#5f3dc4"; C_ANT = "#f2c94c"; C_CTRL = "#c9c2ad"

# ---------------------------------------------------------------- variables (informational, editable)
for k, v in {"span": W["span"], "root_chord": W["root_chord"], "tip_chord": W["tip_chord"],
             "nacelle_y": FM["y"], "cg_x": P["cg_target_x"]}.items():
    S.call("set_variable", name=k, expr=str(v))

# ================================================================ FUSELAGE
# stations: x, width, height, z-centre
FST = [(-360, 26, 28, -16, 3.0), (-345, 52, 56, -19, 3.5), (-320, 72, 80, -21, 4.5), (-280, 86, 94, -23, 5.5),
       (-200, 98, 100, -24, 6.0), (-60, 98, 100, -24, 6.0), (150, 98, 98, -24, 6.0), (250, 92, 84, -21, 5.0),
       (340, 52, 52, -12, 4.0), (440, 24, 24, -5, 3.0)]   # x, width, height, z-centre, superellipse exponent
json.dump({"stations_x_w_h_zc_n": FST, "shape": "superellipse |y/a|^n + |z/b|^n = 1, n per station", "wall_mm": 5.0},
          open(os.path.join(HERE, "fuselage_sections.json"), "w"), indent=1)
WALL = 5.0


def fus_loft(stations, inset=0.0, name=None):
    sk = [S.sketch_at("Right", x, superellipse(w - 2 * inset, h - 2 * inset, zc, n=n)) for x, w, h, zc, n in stations]
    return S.feature("loft", name, profiles=[{"sketch": s} for s in sk], op="new")


fus = fus_loft(FST, name="Fuselage loft")
hatch = fus_loft(FST[3:7], name="Hatch blank")               # x -280..150
cav = fus_loft([(-326, 68, 76, -21, 4.5)] + FST[3:9] + [(380, 42, 42, -9, 4.0)], inset=WALL, name="Cavity")
# hatch cut box: top of the fuselage, x -300..-70, above z = +2
hb = S.sketch_at("Top", 2, box_items(-215, -5, -60, 60))
hbox = S.feature("extrude", "Hatch cutter", profiles=[{"sketch": hb}], depth="60", op="new")
S.feature("boolean", "Hatch", kind="intersect", target=S.body(hatch), tools=[S.body(hbox)], keep_tools=True)
S.sub((fus, 0), [(hbox, 0)])
hatch2 = fus_loft(FST[5:9], name="Avionics hatch blank")      # x -60..340
hb2 = S.sketch_at("Top", 6, box_items(80, 262, -60, 60))
hbox2 = S.feature("extrude", "Avionics hatch cutter", profiles=[{"sketch": hb2}], depth="60", op="new")
S.feature("boolean", "Avionics hatch", kind="intersect", target=S.body(hatch2), tools=[S.body(hbox2)], keep_tools=True)
S.sub((fus, 0), [(hbox2, 0)])
if not DEV:
    S.sub((fus, 0), [(cav, 0)], keep=True)
    S.sub((hatch2, 0), [(cav, 0)], keep=True)
    S.sub((hatch, 0), [(cav, 0)])
S.name((fus, 0), "Fuselage (XPS + glass)", C_FOAM, finish="satin")
S.name((hatch, 0), "Battery hatch", C_HATCH, finish="satin")
S.name((hatch2, 0), "Avionics hatch (GPS on top)", C_HATCH, finish="satin")

# ================================================================ WING (port half, mirrored)
b2 = W["span"] / 2; cr, ct = W["root_chord"], W["tip_chord"]
chord = lambda y: cr - (cr - ct) * abs(y) / b2
le_x = lambda y: 0.25 * (cr - chord(y))                      # unswept quarter chord
twist = lambda y: W["incidence_root_deg"] - W["washout_deg"] * abs(y) / b2
tc = lambda y: 0.10 - (0.10 - 0.089) * abs(y) / b2
Y_ROOT = 46.0                                                 # wing panel butts against the fuselage side
WZ = 0.0                                                      # wing chord plane height (0 dihedral, straight spar)


def wing_sec(y):
    return section("rg15", chord(y), twist(y), le_x(y), WZ, t=tc(y), n=31)


wr = S.sketch_at("Front", Y_ROOT, airfoil_items(wing_sec(Y_ROOT)), "Wing root section")
wt = S.sketch_at("Front", b2, airfoil_items(wing_sec(b2)), "Wing tip section")
wingL = S.feature("loft", "Wing L", profiles=[{"sketch": wr}, {"sketch": wt}], op="new", ruled=True)

# aileron: planform prism between hinge line (75 % chord) and TE
a0, a1, af = W["aileron"]["y_start"], W["aileron"]["y_end"], W["aileron"]["chord_frac"]
hx = lambda y: le_x(y) + (1 - af) * chord(y)
ail_poly = [[hx(a0), -a0], [hx(a1), -a1], [le_x(a1) + chord(a1) + 10, -a1], [le_x(a0) + chord(a0) + 10, -a0]]
ask = S.sketch_at("Top", -40, [{"type": "polyline", "points": r3(ail_poly), "closed": True}])
abox = S.feature("extrude", "Aileron cutter", profiles=[{"sketch": ask}], depth="80", op="new")
ailL = S.feature("loft", "Aileron L blank", profiles=[{"sketch": wr}, {"sketch": wt}], op="new", ruled=True)
S.feature("boolean", "Aileron L", kind="intersect", target=S.body(ailL), tools=[S.body(abox)], keep_tools=True)
S.sub((wingL, 0), [(abox, 0)])

# spar tubes: main 12 mm tube y -450..450 (through the fuselage), 8 mm outer tubes to y 680
SPAR_X = 64.0
sec_root = wing_sec(Y_ROOT)
up = sec_root[:31]; lo = sec_root[30:]
zu = np.interp(SPAR_X, up[::-1, 0], up[::-1, 1]); zl = np.interp(SPAR_X, lo[:, 0], lo[:, 1])
SPAR_Z = round(float((zu + zl) / 2) - 0.5, 2)   # 0.5 mm low: keeps foam over the 10 mm tube at the tip
spk = S.sketch_at("Front", 0, [{"type": "circle", "center": [SPAR_X, SPAR_Z], "radius": 6}])
spar = S.feature("extrude", "Main spar 12x10", profiles=[{"sketch": spk}], depth="900", end="symmetric", op="new")
osk = S.sketch_at("Front", 360, [{"type": "circle", "center": [SPAR_X, SPAR_Z], "radius": 5}])
ospar = S.feature("extrude", "Outer spar 10x8 L", profiles=[{"sketch": osk}], depth="340", op="new")
# anti-rotation / rear locating pin 4 mm carbon rod at x=165
pin_x = 165.0
zu2 = np.interp(pin_x, up[::-1, 0], up[::-1, 1]); zl2 = np.interp(pin_x, lo[:, 0], lo[:, 1])
PIN_Z = round(float((zu2 + zl2) / 2), 2)
pk = S.sketch_at("Front", -130, [{"type": "circle", "center": [pin_x, PIN_Z], "radius": 2}])
pin = S.feature("extrude", "Wing locating pin 4mm", profiles=[{"sketch": pk}], depth="260", op="new")
S.sub((wingL, 0), [(spar, 0), (ospar, 0), (pin, 0)], keep=True)
S.sub((fus, 0), [(spar, 0), (pin, 0)], keep=True)

NY = -FM["y"]; PX = FM["pivot_x"]
# aileron servo (Emax ES3054 28x13x31) in the wing, under a hatch
asv = S.sketch_at("Top", -6, box_items(95, 123, -(a0 - 30) - 6.5, -(a0 - 30) + 6.5))
aservo = S.feature("extrude", "Aileron servo L", profiles=[{"sketch": asv}], depth="12", op="new")

# ================================================================ REAR LIFT MOTOR
RX = RM["x"]
# pylon (printed): hollow streamlined mast that reaches down through the foam and is bonded onto the tail boom,
# open at the bottom so the 4 motor screws go in from below; phase wires run down inside it
def pyl_loft(st, name=None):
    sk = [S.sketch_at("Top", z, superellipse(x1 - x0, 2 * hw, 0, yc=(x0 + x1) / 2, n=2.3, m=32)) for z, x0, x1, hw in st]
    return S.feature("loft", name, profiles=[{"sketch": k} for k in sk], op="new")


PYL = [(-5, RX - 34, RX + 24, 11), (12, RX - 33, RX + 23, 11), (47, RX - 22, RX + 22, 11.5), (52, RX - 22, RX + 22, 11.5)]
cut(fus, pyl_loft(PYL, "Pylon pocket cutter"), xprism(circ((0, 6.5), 3.3), 362, RX - 28, "Rear motor wire duct"))
rmk = S.sketch_at("Top", 52, [{"type": "circle", "center": [RX, 0], "radius": 17.5}])
rmotor = S.feature("extrude", "Rear lift motor", profiles=[{"sketch": rmk}], depth="32", op="new")
rhk = S.sketch_at("Top", 84, [{"type": "circle", "center": [RX, 0], "radius": 7}])
rhub = S.feature("extrude", "Rear prop hub", profiles=[{"sketch": rhk}], depth="12", op="new")
rpk = S.sketch_at("Top", 90, [{"type": "circle", "center": [RX, 0], "radius": RM["prop_in"] * 12.7}])
rdisc = S.feature("extrude", "Rear prop disc (10in, stops in cruise)", profiles=[{"sketch": rpk}], depth="2", op="new")

# ================================================================ TAIL BOOM + TAIL
TB = P["tail_boom"]; BZ = -5.0
bk = S.sketch_at("Right", TB["x0"], [{"type": "circle", "center": [0, BZ], "radius": TB["od"] / 2}])
boom = S.feature("extrude", "Tail boom 16x14", profiles=[{"sketch": bk}], depth=str(TB["x1"] - TB["x0"] + 30), op="new")
S.sub((fus, 0), [(boom, 0)], keep=True)

# H-stab: NACA0009, z on top of the boom
SZ = BZ + 9
hb2 = HT["span"] / 2
hch = lambda y: HT["root_chord"] - (HT["root_chord"] - HT["tip_chord"]) * abs(y) / hb2
hle = lambda y: HT["x_le"] + 0.25 * (HT["root_chord"] - hch(y))
hr = S.sketch_at("Front", 0, airfoil_items(section("naca0009", hch(0), 0, hle(0), SZ, n=25, te_mm=0.6)))
ht = S.sketch_at("Front", hb2, airfoil_items(section("naca0009", hch(hb2), 0, hle(hb2), SZ, n=25, te_mm=0.6)))
stabL = S.feature("loft", "Stab L", profiles=[{"sketch": hr}, {"sketch": ht}], op="new", ruled=True)
ef = HT["elevator_chord_frac"]
ehx = lambda y: hle(y) + (1 - ef) * hch(y)
ek = S.sketch_at("Top", SZ - 20, [{"type": "polyline", "points": r3([[ehx(8), -8], [ehx(hb2), -hb2 - 1], [hle(hb2) + hch(hb2) + 10, -hb2 - 1], [HT["x_le"] + HT["root_chord"] + 10, -8]]), "closed": True}])
ebox = S.feature("extrude", "Elevator cutter", profiles=[{"sketch": ek}], depth="40", op="new")
elevL = S.feature("loft", "Elevator L blank", profiles=[{"sketch": hr}, {"sketch": ht}], op="new", ruled=True)
S.feature("boolean", "Elevator L", kind="intersect", target=S.body(elevL), tools=[S.body(ebox)], keep_tools=True)
S.sub((stabL, 0), [(ebox, 0)])

# fin: sections on planes parallel to Top (sketch x=X, y=Y) – NACA0009 thickness along Y
FZ0 = SZ + 4
vch = lambda h: VT["root_chord"] - (VT["root_chord"] - VT["tip_chord"]) * h / VT["height"]
vle = lambda h: VT["x_le"] + 0.35 * (VT["root_chord"] - vch(h))       # slight LE sweep
fin_sec = lambda h: section("naca0009", vch(h), 0, vle(h), 0, n=25, te_mm=0.6)
fr = S.sketch_at("Top", FZ0 - 12, airfoil_items(fin_sec(0)), "Fin root")
ftp = S.sketch_at("Top", FZ0 + VT["height"], airfoil_items(fin_sec(VT["height"])), "Fin tip")
fin = S.feature("loft", "Fin", profiles=[{"sketch": fr}, {"sketch": ftp}], op="new", ruled=True)
rf = VT["rudder_chord_frac"]
rhx = lambda h: vle(h) + (1 - rf) * vch(h)
rk = S.sketch_at("Front", 0, [{"type": "polyline", "points": r3([[rhx(14), FZ0 + 14], [rhx(VT["height"]), FZ0 + VT["height"] + 1],
                                                                [vle(VT["height"]) + vch(VT["height"]) + 10, FZ0 + VT["height"] + 1], [VT["x_le"] + VT["root_chord"] + 10, FZ0 + 14]]), "closed": True}])
rbox = S.feature("extrude", "Rudder cutter", profiles=[{"sketch": rk}], depth="60", end="symmetric", op="new")
rud = S.feature("loft", "Rudder blank", profiles=[{"sketch": fr}, {"sketch": ftp}], op="new", ruled=True)
S.feature("boolean", "Rudder", kind="intersect", target=S.body(rud), tools=[S.body(rbox)], keep_tools=True)
S.sub((fin, 0), [(rbox, 0)])
S.sub((fin, 0), [(boom, 0)], keep=True)
# ventral fin / tail skid (rear landing point)
vk = S.sketch_at("Front", 2.5, [{"type": "polyline", "points": r3([[VT["x_le"] + 10, BZ], [VT["x_le"] + 115, BZ], [VT["x_le"] + 110, BZ - 108], [VT["x_le"] + 80, BZ - 108]]), "closed": True}])
vfin = S.feature("extrude", "Ventral fin / tail skid", profiles=[{"sketch": vk}], depth="5", op="new")
# tail servos (9 g, 23 x 12.2 x 22.5): elevator under the stab on the port side (arm outboard, pushrod aft to the
# port elevator; the two elevator halves are joined by a 2 mm wire U-joiner), rudder flat in the fin
eservo = xbox(790, 813, -34, -11.5, -18, -5.8, "Elevator servo")
rservo = xbox(790, 813, -6.1, 6.1, 24, 47, "Rudder servo")
cut(fin, xbox(789.5, 813.5, -8, 8, 23.5, 47.5, "Rudder servo pocket"))

# ================================================================ AVIONICS (placeholder solids at true size)
def blk(name, x0, x1, y0, y1, z0, h):
    k = S.sketch_at("Top", z0, box_items(x0, x1, y0, y1))
    return S.feature("extrude", name, profiles=[{"sketch": k}], depth=str(h), op="new")

BB = FU["battery_bay"]
BXC = -19.0   # battery CG for CG 63 with 6S2P (design/out_mass_cg.json); 6S3P (189 long) sits at x=+8.4
batt = blk("Battery 6S2P 21700 (126x70x44)", BXC - 63, BXC + 63, -35, 35, -66, 44)
fc = blk("FC Matek H743-WING V3", 95, 149, -18, 18, -18, 13)
esc = blk("Rear ESC 60A", 335, 372, -7.25, 7.25, -22, 6)
bulk = [blk(f"Bulkhead x={bx}", bx - 1.5, bx + 1.5, -40, 40, -66, 46) for bx in (-136, 106)]  # 3 mm ply
spacer = blk("Battery spacer 6S2P (printed)", -134.5, BXC - 63.5, -30, 30, -60, 30)
cut(spacer, xbox(-132.9, BXC - 65.1, -28.4, 28.4, -58.4, -29, "Spacer hollow"))
vtx = blk("VTX Walksnail Avatar HD Pro", -300, -266.5, -17, 17, -12, 10.5)
rx = blk("RX RadioMaster RP4TD", 232, 256, -8, 8, -40, 4)
asp = blk("Airspeed Matek ASPD-DLVR", 175, 198, -12, 12, -40, 12.5)
gps = blk("GPS Matek M10Q-5883", 225, 245, -10, 10, 62, 12.4)
cut(hatch2, zprism(circ((235, 0), 3), 10, 63, "GPS cable bore"))
# front landing skid bow (printed PETG/TPU or 4 mm CF rod), track 300 mm
bow_c = [(-150, -152), (-40, -75), (40, -75), (150, -152)]
bow = r3([(y, z + 3) for y, z in bow_c] + [(y, z - 3) for y, z in bow_c[::-1]])   # 6 mm CF rod bow (modelled as a 6 mm strip)
bwk = S.sketch_at("Right", -158, [{"type": "polyline", "points": bow, "closed": True}])
skid = S.feature("extrude", "Front skid bow", profiles=[{"sketch": bwk}], depth="16", op="new")
S.sub((fus, 0), [(skid, 0)], keep=True)                       # groove for the bow in the belly skin
cam_k = S.sketch_at("Right", -352, box_items(-9.5, 9.5, -27.5, -8.5))
cam = S.feature("extrude", "Camera Walksnail Pro (19mm)", profiles=[{"sketch": cam_k}], depth="24", op="new")
cpk = S.sketch_at("Right", -365, box_items(-10.5, 10.5, -28.5, -7.5))
cpocket = S.feature("extrude", "Camera pocket cutter", profiles=[{"sketch": cpk}], depth="45", op="new")
S.sub((fus, 0), [(cpocket, 0)])
# VTX antennas (LHCP stubby Ø15x45): V on the nose top, ±35°
ants = []
for sgn in (-1, 1):
    ak = S.sketch_at("Top", 22, [{"type": "circle", "center": [-283, sgn * 24], "radius": 7.5}])
    ants.append(S.feature("extrude", f"VTX antenna {'L' if sgn < 0 else 'R'}", profiles=[{"sketch": ak}], depth="45", op="new"))
# ELRS T-antennas: two orthogonal dipoles out of the aft fuselage sides (down/out 45°)
# one vertical (down through the belly, port side) and one horizontal (out of the stbd side) -> orthogonal polarisation
e1k = S.sketch_at("Top", 15, [{"type": "circle", "center": [205, -24], "radius": 1.5}])
ants.append(S.feature("extrude", "ELRS antenna vertical", profiles=[{"sketch": e1k}], depth="65", op="new"))
e2k = S.sketch_at("Front", -95, [{"type": "circle", "center": [244, -40], "radius": 1.5}])
ants.append(S.feature("extrude", "ELRS antenna horizontal", profiles=[{"sketch": e2k}], depth="65", op="new"))
# pitot tube on the starboard wing LE outside the prop wash
ptk = S.sketch_at("Right", -90, [{"type": "circle", "center": [430, 2], "radius": 2.5}])
pitot = S.feature("extrude", "Pitot tube (stbd wing)", profiles=[{"sketch": ptk}], depth="100", op="new")

# ================================================================ FRONT NACELLE + TILT MECHANISM (port)
# Layout (yl = Y - NY, outboard is -yl on the port side), tilt head shown in the cruise position:
#   tilt pod    one printed piece x -95..66 that slides onto the wing from the leading edge; its nose carries a
#               25 mm wide tongue with two 695 bearings on the tilt axis (x = PX)
#   tilt head   U-yoke around the tongue: two cheeks (yl 13..19) + motor plate (4x M3 on a 19 mm circle);
#               the outboard cheek is a module-1.5 z24 gear sector, so the torque never goes through the shaft
#   pinion      m1.5 z16 on the tilt servo (KST X10, output axis along Y at x = PX+30), 1.5:1
#   tail fairing thin printed shell x 66..235 that slides onto the wing from the trailing edge
NAC = [(-95, 23, 16.5, 2.6), (-80, 28, 20.5, 2.6), (-60, 29, 22, 2.6), (-20, 28, 22, 2.4), (30, 24, 21, 2.2),
       (66, 21, 20, 2.0), (150, 17, 16, 2.0), (210, 9, 8, 2.0), (235, 2.5, 2.5, 2.0)]   # x, half width, half height, exponent
GEAR_M, Z_GEAR, Z_PIN = 1.5, 24, 16
PIN_X = PX + GEAR_M * (Z_GEAR + Z_PIN) / 2          # servo axis, centre distance 30


def nac_loft(st, inset=0.0, name=None):
    sk = [S.sketch_at("Right", x, superellipse(2 * (hw - inset), 2 * (hh - inset), 0, yc=NY, n=n, m=32)) for x, hw, hh, n in st]
    return S.feature("loft", name, profiles=[{"sketch": k} for k in sk], op="new")


def nac_piece(x0, x1, y0, y1, z0, z1, name=None):
    """the part of the nacelle outer shape inside a box"""
    f = nac_loft(NAC, name=name)
    bx = xbox(x0, x1, NY + y0, NY + y1, z0, z1)
    S.feature("boolean", kind="intersect", target=S.body(f), tools=[S.body(bx)], keep_tools=False)
    return f


# ---- tilt pod
S.use(1, "Tilt nacelles (printed)")
wsk = [S.sketch_at("Front", y, airfoil_items(wing_sec(y))) for y in (Y_ROOT, b2)]
wl = (S.feature("loft", "Wing L (cutter)", profiles=[{"sketch": k} for k in wsk], op="new", ruled=True), 0)
pod = nac_piece(-96, 66, -40, 40, -40, 40, "Tilt pod L")
tongue = yprism(box_items(PX, -90, -10, 10), NY + 12.5, NY - 12.5, "Pivot tongue")
tnose = yprism(circ((PX, 0), 10), NY + 12.5, NY - 12.5)
join(pod, tongue, tnose)
pcav = nac_loft([(-52, 27.2, 20.4, 2.6), (-20, 26.4, 20.4, 2.4), (2, 24.6, 20.0, 2.3)], name="Pod cavity (ESC bay)")
S.sub((pod, 0), [(pcav, 0)], keep=True)
S.sub((pod, 0), [wl], keep=True)                       # wing slot: slides on from the leading edge
cut(pod,
    yprism(circ((PX, 0), Z_GEAR * GEAR_M / 2 + GEAR_M + 1.0), NY - 12.5, NY - 20, "Gear sector slot"),
    yprism(circ((PIN_X, 0), Z_PIN * GEAR_M / 2 + GEAR_M + 1.0), NY - 12.5, NY - 20, "Pinion pocket"),
    yprism(box_items(PIN_X - 7.3, PIN_X + 23.3, -5.3, 5.3), NY + 40, NY - 12.5, "Servo pocket + side window"),
    xbox(-57, -51, NY + 6, NY + 16, -2.5, 2.5, "Servo lead channel"),
    xbox(-96, -51, NY - 5, NY + 5, -15.5, -11, "Motor wire duct"),
    yprism(circ((PX, 0), 4), NY + 13, NY - 13, "Shaft clearance bore"),
    yprism(circ((PX, 0), 6.55), NY + 13, NY + 8.4, "695 bearing seat in"),
    yprism(circ((PX, 0), 6.55), NY - 8.4, NY - 13, "695 bearing seat out"),
    xbox(-46.3, -5.7, NY - 9.3, NY + 9.3, -30, -15, "ESC hatch opening"),
    xprism(circ((NY, 0), 4.5), -3, 14, "Power lead port to the wing"),
    zprism(circ((35, NY + 13), 1.6), -30, 30, "M3 through-bolt"),
    zprism(circ((35, NY - 13), 1.6), -30, 30, "M3 through-bolt"))
# ---- ESC hatch cover (the ESC is taped to it; slots let the prop wash through)
esccov = nac_piece(-46, -6, -9, 9, -30, -15, "ESC cover L")
cut(esccov, pcav, *[xbox(x, x + 3, NY - 6, NY + 6, -30, -15) for x in (-41, -33, -25, -17)])
# ---- servo window cover
svcov = nac_piece(PIN_X - 7, PIN_X + 23, 18.2, 40, -5, 5, "Servo cover L")
# ---- tail fairing (0.8 mm shell)
fair = nac_piece(66.4, 240, -40, 40, -40, 40, "Nacelle tail fairing L")
cut(fair, nac_loft([(60, 20.6, 19.4, 2.0), (150, 16.2, 15.2, 2.0), (205, 8.9, 7.9, 2.0)]))
S.sub((fair, 0), [wl])

# ---- tilt head: cheeks + motor plate + gear sector, one printed part
arm = [(PX - 34, 16), (PX - 28, 16), (PX + 3, 8.5), (PX + 3, -8.5), (PX - 28, -16), (PX - 34, -16)]
head = yprism(poly(arm), NY + 19, NY + 13, "Tilt head L")
mb = 19 / 2 * np.sqrt(0.5)                                    # 4x M3 on a 19 mm circle, at 45 deg
plate_sk = circ((NY, 0), 19) + circ((NY, 0), 5) + [c for sy in (-1, 1) for sz in (-1, 1) for c in circ((NY + sy * mb, sz * mb), 1.7)]
join(head,
     yprism(circ((PX, 0), 9), NY + 19, NY + 13),
     yprism(poly(arm), NY - 13, NY - 19),
     yprism(circ((PX, 0), 9), NY - 13, NY - 19),
     yprism(poly(gear_outline(GEAR_M, Z_GEAR, PX, 0, 0.0, sector=(-20, 125))), NY - 13, NY - 19, "Gear sector z24"),
     xprism(plate_sk, PX - 34, PX - 28, "Motor plate"))
cut(head,
    yprism(circ((PX, 0), 2.55), NY + 20, NY - 20, "Shaft bore"),
    zprism(circ((PX, NY + 16), 1.25), -10, 0, "M3 set screw"),
    zprism(circ((PX, NY - 16), 1.25), -10, 0, "M3 set screw"))
# ---- motor (Ø35 x 32), prop hub and disc; thrust axis along -X, through the pivot
motor = xprism(circ((NY, 0), 17.5), PX - 66, PX - 34, "Front motor L")
hub = xprism(circ((NY, 0), 7), PX - 80, PX - 66, "Prop hub L")
pdisc = xprism(circ((NY, 0), FM["prop_in"] * 12.7), PX - 74, PX - 72, "Prop disc L (10in)")
# ---- shaft, bearings, servo, pinion, ESC
shaft = yprism(circ((PX, 0), 2.5), NY + 19, NY - 19, "Tilt shaft L (5 x 38 steel)")
brg = [yprism(circ((PX, 0), 6.5) + circ((PX, 0), 2.5), NY + y1, NY + y0, "Bearing 695") for y0, y1 in ((8.5, 12.5), (-12.5, -8.5))]
tservo = yprism(box_items(PIN_X - 7, PIN_X + 23, -5, 5), NY + 17.5, NY - 12, "Tilt servo L (KST X10)")
pinion = yprism(poly(gear_outline(GEAR_M, Z_PIN, PIN_X, 0, 180.0 / Z_PIN)) + circ((PIN_X, 0), 1.6), NY - 13, NY - 19, "Tilt pinion L (m1.5 z16)")
cut(pinion, yprism(circ((PIN_X, 0), 2.98), NY - 12.9, NY - 17, "Servo spline socket"))
leg = xbox(-45, -8, NY - 7.25, NY + 7.25, -20.2, -14.2, "Front ESC L")
nac_src = [(pod, 0), (fair, 0), (esccov, 0), (svcov, 0), (head, 0), (pinion, 0), (brg[0], 0), (brg[1], 0), (shaft, 0),
           (motor, 0), (hub, 0), (pdisc, 0), (tservo, 0), (leg, 0)]
nmir = S.feature("mirror", "Mirror port->stbd", bodies=[S.body(*b) for b in nac_src], plane={"kind": "origin_plane", "plane": "Front"})
for (src, nm, col, kw) in [((pod, 0), "Tilt pod (printed)", C_PRINT, {}), ((fair, 0), "Nacelle tail fairing (printed)", C_PRINT, {}),
                           ((esccov, 0), "ESC cover (printed)", "#b8431a", {}), ((svcov, 0), "Servo cover (printed)", "#b8431a", {}),
                           ((head, 0), "Tilt head (printed PA-CF)", C_CF, {}), ((pinion, 0), "Tilt pinion z16 (printed)", C_ANT, {}),
                           ((brg[0], 0), "Bearing 695 inner", C_MOTOR, {"finish": "metal"}), ((brg[1], 0), "Bearing 695 outer", C_MOTOR, {"finish": "metal"}),
                           ((shaft, 0), "Tilt shaft 5mm", C_MOTOR, {"finish": "metal"}), ((motor, 0), "Front tilt motor XRotor 2812", C_MOTOR, {"finish": "metal"}),
                           ((hub, 0), "Front prop hub", C_CF, {}), ((pdisc, 0), "Front prop disc 10x8", C_PROP, {"finish": "glass"}),
                           ((tservo, 0), "Tilt servo KST X10", C_SERVO, {}), ((leg, 0), "Front ESC 60A", C_ELEC, {})]:
    S.name(src, nm + " L", col, **kw)
    S.name((nmir, nac_src.index(src)), nm + " R", col, **kw)
S.use(0)


# ================================================================ STUDIO 2: rear pylon, tail mount, GPS mast, skid clamp
S.use(2, "Pylon, tail mount, mast, clamp (printed)")
# local copies of the airframe shapes these parts fit against (used up as cutters)
boom_d = (xprism(circ((0, BZ), TB["od"] / 2), TB["x0"], TB["x1"] + 30, "Boom (cutter)"), 0)
fsk = [S.sketch_at("Top", z, airfoil_items(fin_sec(h))) for z, h in ((FZ0 - 12, 0), (FZ0 + VT["height"], VT["height"]))]
fin_d = (S.feature("loft", "Fin (cutter)", profiles=[{"sketch": k} for k in fsk], op="new", ruled=True), 0)
hatch2_d = (fus_loft(FST[5:9], name="Avionics hatch shape (cutter)"), 0)
skid_d = (xprism([{"type": "polyline", "points": bow, "closed": True}], -158, -142, "Skid bow (cutter)"), 0)
# ---- rear motor pylon: hollow streamlined mast that reaches down through the foam and is bonded onto the tail boom,
# open at the bottom so the 4 motor screws (M3 on a 19 mm circle) go in from below; phase wires run down inside
pylon = pyl_loft(PYL, "Rear motor pylon")
join(pylon, zprism(circ((RX, 0), 19), 47, 52, "Motor pad"))
mbr = 19 / 2 * np.sqrt(0.5)
cut(pylon,
    pyl_loft([(-6, RX - 32, RX + 22, 9), (12, RX - 31, RX + 21, 9), (47, RX - 20, RX + 20, 9.5)], "Pylon cavity"),
    zprism(circ((RX, 0), 5), 46, 53, "Motor shaft clearance"),
    zprism(circ((RX - 15.5, 0), 3.5), 46, 53, "Phase wire hole"),
    *[zprism(circ((RX + sx * mbr, sy * mbr), 1.7), 46, 53, "M3 motor screw") for sx in (-1, 1) for sy in (-1, 1)],
    xprism(circ((0, 6.5), 3.3), 362, RX - 28, "Wire duct to the ESC"))
S.sub((pylon, 0), [boom_d], keep=True)                        # keel saddles the boom
# ---- tail mount: split clamp on the boom (2x M3 pinch bolts), stab seat with 4x M3 nylon bolts,
# slot for the fin root, lug posts for the elevator servo on the port side
tmount = xbox(772, 833, -36, 17, -4, 0.6, "Tail mount")
join(tmount,
     xbox(772, 834, -11.5, 11.5, -22, -3.5, "Boom clamp"),
     xbox(784, 789.5, -29, -24, -18, -3.5, "Servo lug post"),
     xbox(813.5, 819, -29, -24, -18, -3.5, "Servo lug post"))
stab_sk = [S.sketch_at("Front", o, airfoil_items(section("naca0009", hch(y), 0, hle(y), SZ, n=25, te_mm=0.6))) for o, y in ((hb2, hb2), (0, 0), (-hb2, hb2))]
stabcut = S.feature("loft", "Stab seat cutter", profiles=[{"sketch": k} for k in stab_sk], op="new", ruled=True)
S.sub((tmount, 0), [boom_d])
S.sub((tmount, 0), [fin_d])
cut(tmount, stabcut,
    xbox(771, 835, -0.75, 0.75, -23, -12, "Clamp slit"),
    yprism(circ((782, -18), 1.6), 13, -13, "M3 pinch bolt"),
    yprism(circ((824, -18), 1.6), 13, -13, "M3 pinch bolt"),
    *[zprism(circ((x, y), 1.6), -5, 1, "M3 stab bolt") for x in (790, 822) for y in (-13.5, 13.5)],
    *[yprism(circ((x, -11), 0.8), -23, -30, "Servo screw pilot") for x in (786.75, 816.25)])
# ---- GPS mast: saddle flange on the avionics hatch (2x M2), 10/6 mm tube with the cable inside, tray with a rim
gpsm = zprism(circ((235, 0), 14), 18, 24.5, "GPS mast")
S.sub((gpsm, 0), [hatch2_d])
join(gpsm,
     zprism(circ((235, 0), 5), 23, 60.5, "Mast tube"),
     zprism(box_items(223.6, 246.4, -11.4, 11.4), 60, 62, "GPS tray"),
     zprism(box_items(223.6, 246.4, -11.4, 11.4) + box_items(224.8, 245.2, -10.2, 10.2), 62, 65, "Tray rim"))
cut(gpsm, zprism(circ((235, 0), 3), 10, 63, "GPS cable bore"),
    zprism(circ((225, 0), 1.1), 10, 26, "M2 flange screw"), zprism(circ((245, 0), 1.1), 10, 26, "M2 flange screw"),
    xbox(244, 247, -3, 3, 62, 66, "Cable notch"))
# ---- skid clamp: saddle under the belly that traps the bow, 4x M3 into a ply plate bonded inside the floor
sclamp = xbox(-166, -134, -30, 30, -84, -70, "Skid bow clamp")
cut(sclamp, xprism(superellipse(98, 100, -24, n=6.0), -170, -130, "Belly shape"))
S.sub((sclamp, 0), [skid_d])
cut(sclamp, *[zprism(circ((x, y), 1.7), -85, -60, "M3 clamp screw") for x in (-162.5, -137.5) for y in (-22, 22)])
for b_, n_ in [(pylon, "Rear motor pylon (printed)"), (tmount, "Tail mount (printed)"), (gpsm, "GPS mast (printed)"), (sclamp, "Skid bow clamp (printed)")]:
    S.name((b_, 0), n_, C_PRINT)
S.use(0)

# ================================================================ MIRROR port -> starboard
mir_src = [(wingL, 0), (ailL, 0), (ospar, 0), (aservo, 0), (elevL, 0), (stabL, 0)]   # stab last: its copy fuses with the original
if not DEV:
    mir = S.feature("mirror", "Mirror port->stbd", bodies=[S.body(*b) for b in mir_src], plane={"kind": "origin_plane", "plane": "Front"})
    M = {src: (mir, i) for i, src in enumerate(mir_src)}

# ================================================================ names / colours
def both(src, name, *a, **k):
    S.name(src, name + " L", *a, **k)
    if not DEV:
        S.name(M[src], name + " R", *a, **k)

both((wingL, 0), "Wing panel", C_FOAM, finish="satin")
both((ailL, 0), "Aileron", C_CTRL, finish="satin")
both((ospar, 0), "Outer spar 10x8 CF", C_CF, finish="glossy")
both((aservo, 0), "Aileron servo", C_SERVO)
S.name((stabL, 0), "Stabiliser (one piece)", C_FOAM, finish="satin")
both((elevL, 0), "Elevator", C_CTRL, finish="satin")
S.name((spar, 0), "Main spar 12x10 CF", C_CF, finish="glossy")
S.name((pin, 0), "Wing pin 4mm CF", C_CF)
S.name((rmotor, 0), "Rear lift motor XRotor 2812", C_MOTOR, finish="metal")
S.name((rhub, 0), "Rear prop hub", C_CF)
S.name((rdisc, 0), "Rear prop disc 12x6", C_PROP, finish="glass")
S.name((boom, 0), "Tail boom 16x14 CF", C_CF, finish="glossy")
S.name((fin, 0), "Fin", C_FOAM, finish="satin")
S.name((rud, 0), "Rudder", C_CTRL, finish="satin")
S.name((vfin, 0), "Ventral fin / tail skid", C_CF)
for b, n, c in [(batt, "Battery 6S2P 21700", C_BATT), (fc, "FC Matek H743-WING V3", C_ELEC), (esc, "Rear ESC 60A", C_ELEC), (skid, "Front skid bow", C_PRINT), (bulk[0], "Ply bulkhead fwd", "#b08850"), (bulk[1], "Ply bulkhead aft", "#b08850"), (spacer, "Battery spacer 6S2P (printed)", C_PRINT),
                (vtx, "VTX Walksnail Avatar HD Pro", C_VID), (rx, "RX ELRS RP4TD", C_ELEC), (asp, "Airspeed DLVR", C_ELEC),
                (gps, "GPS M10Q-5883", C_ELEC), (eservo, "Elevator servo", C_SERVO),
                (rservo, "Rudder servo", C_SERVO),
                (cam, "Camera Walksnail Pro", C_VID), (pitot, "Pitot tube", C_MOTOR)]:
    S.name((b, 0), n, c)
for a in ants:
    S.name((a, 0), "Antenna", C_ANT)


# ================================================================ assemblies: cruise (as modelled) and hover (front heads tilted 90 deg)
TILT = {"Tilt head", "Front tilt motor", "Front prop hub", "Front prop disc", "Tilt shaft"}
S.use(len(S.st) - 1)
for ai, (aname, tilt_deg) in enumerate([] if DEV else [("Cruise configuration", 0), ("Hover configuration", 90)]):
    S.postcall("create_assembly", name=aname)
    for si, st in enumerate(S.st):
        for d in st["names"]:
            if d.get("hidden"):
                continue
            a = {"assembly": ai, "studio": si, "body": d["body"], "name": d["name"], "fixed": True}
            if tilt_deg and any(d["name"].startswith(t) for t in TILT):
                # rotate about the pivot line (x=PX, z=0, parallel to Y): R about origin then translate by P - R(P)
                th = np.radians(tilt_deg)
                a["rotate"] = {"axis": [0, 1, 0], "angle": tilt_deg}
                a["position"] = [round(PX - PX * np.cos(th), 3), 0, round(PX * np.sin(th), 3)]
            S.postcall("assembly_insert", **a)
# every printed part in one assembly: export it as STEP to get the whole print set, one body per part
PRINTED = [(si, d) for si, st in enumerate(S.st) for d in st["names"] if "(printed" in d["name"]]
if not DEV:
    S.postcall("create_assembly", name="Printed parts")
    for si, d in PRINTED:
        S.postcall("assembly_insert", assembly=2, studio=si, body=d["body"], name=d["name"], fixed=True)
if DEV:
    OUT_DOC = os.path.join(DEV, "dev.json")
S.postcall("save_document", path=OUT_DOC)

script = os.path.join(DEV or HERE, "build_airframe.script.json")
CALLS = S.emit()
json.dump(CALLS, open(script, "w"))
print("calls:", len(CALLS), "spar_z", SPAR_Z, "pin_z", PIN_Z)
if os.environ.get("VTOL_NORUN"):
    sys.exit(0)
res = subprocess.run(["rcad", "run", script], capture_output=True, text=True)
bad = 0
for line in res.stdout.splitlines():
    try: d = json.loads(line)
    except Exception: continue
    if "error" in d:
        bad += 1; print("ERROR step", d.get("step"), d["tool"], json.dumps(CALLS[d.get("step", 0)])[:200], "->", d["error"][:300])
    elif isinstance(d.get("result"), dict) and d["result"].get("ok") is False:
        bad += 1; print("FAILED step", d.get("step"), d["tool"], json.dumps(CALLS[d.get("step", 0)])[:200], "->", json.dumps(d["result"].get("new_errors"))[:300])
print("errors:", bad)
last = [json.loads(l) for l in res.stdout.splitlines() if l.startswith("{")][-1]
print("saved:", last.get("result"))
print(res.stderr[-1500:])
