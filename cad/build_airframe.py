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
import harness as HN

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
            if ONLY and i not in ONLY:
                continue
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


def prim(p, name=None):
    """a harness primitive (axis-aligned box or cylinder) as a new body"""
    if p[0] == "box":
        return xbox(*p[1:], name=name)
    _, ax, a, b, r, t0, t1 = p
    return {"x": xprism, "y": lambda it, lo, hi, nm: yprism(it, hi, lo, nm), "z": zprism}[ax](circ((a, b), r), t0, t1, name)


def harness_cuts(targets, side=None):
    """one boolean per target body for every harness cut-out and fastener hole aimed at it. targets: key -> body.
    side: only the cuts of that side (for the port / starboard copy of a harness part)"""
    tools = {}
    for c in HN.all_items(HN.CUTS):
        if side is not None and c["side"] not in ("", side):
            continue
        if c["target"] in targets and not (c["side"] == "R" and c["target"] in HN.CAD_MIRRORED):
            tools.setdefault(c["target"], []).append(prim(c["prim"], c["name"]))
    for f in HN.all_items(HN.FASTENERS):
        ax = np.array(HN.AX[f["head"]], float)
        for tgt, r, depth in f["holes"]:
            if tgt in targets and not (f["side"] == "R" and tgt in HN.CAD_MIRRORED):
                a = np.array(f["at"]) + 0.01 * ax
                b = a - (depth + 0.01) * ax
                k = int(np.argmax(np.abs(ax)))
                o = [v for i, v in enumerate(a) if i != k]
                tools.setdefault(tgt, []).append(prim(HN.cyl("xyz"[k], o[0], o[1], r, a[k], b[k]), f["name"] + " hole"))
    for tgt, tl in tools.items():
        cut(targets[tgt], *tl)


ONLY = [int(v) for v in os.environ.get("VTOL_ONLY", "").split(",") if v]   # with VTOL_DEV: build just these studios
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
# cavity: the same stations as the outside, inset by the wall, so the wall is 5 mm everywhere; kept between x = -326 and 380
cav = fus_loft(FST, inset=WALL, name="Cavity")
S.feature("boolean", kind="intersect", target=S.body(cav), tools=[S.body(xbox(-326, 374, -70, 70, -90, 50, "Cavity extent"))], keep_tools=False)
# hatch cut box: top of the fuselage, x -300..-70, above z = +2
hb = S.sketch_at("Top", 2, box_items(-226, -26, -60, 60))     # hatch ends on the 50 mm ring grid of the foam cuts
hbox = S.feature("extrude", "Hatch cutter", profiles=[{"sketch": hb}], depth="60", op="new")
S.feature("boolean", "Hatch", kind="intersect", target=S.body(hatch), tools=[S.body(hbox)], keep_tools=True)
S.sub((fus, 0), [(hbox, 0)])
hatch2 = fus_loft(FST[5:9], name="Avionics hatch blank")      # x -60..340
hb2 = S.sketch_at("Top", 6, box_items(74, 274, -60, 60))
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
cut(wingL, xbox(94.7, 123.3, -(a0 - 30) - 6.8, -(a0 - 30) + 6.8, -12, 6.3, "Aileron servo pocket (from below)"))

# ================================================================ REAR LIFT MOTOR
RX = RM["x"]
# pylon (printed): hollow streamlined mast that reaches down through the foam and is bonded onto the tail boom,
# open at the bottom so the 4 motor screws go in from below; phase wires run down inside it
def pyl_loft(st, name=None):
    sk = [S.sketch_at("Top", z, superellipse(x1 - x0, 2 * hw, 0, yc=(x0 + x1) / 2, n=2.3, m=32)) for z, x0, x1, hw in st]
    return S.feature("loft", name, profiles=[{"sketch": k} for k in sk], op="new")


PYL = [(-5, RX - 34, RX + 26, 11), (12, RX - 33, RX + 27, 11), (47, RX - 30, RX + 30, 11.5), (52, RX - 30, RX + 30, 11.5)]
RPZ = HN.RPZ   # rear motor base plane, on the 3 mm motor plate
cut(fus, pyl_loft(PYL, "Pylon pocket cutter"), xprism(circ((0, 6.5), 3.3), 362, RX - 28, "Rear motor wire duct"))
rhk = S.sketch_at("Top", RPZ + 25, [{"type": "circle", "center": [RX, 0], "radius": 7}])
rhub = S.feature("extrude", "Rear prop hub", profiles=[{"sketch": rhk}], depth="12", op="new")
rpk = S.sketch_at("Top", RPZ + 30, [{"type": "circle", "center": [RX, 0], "radius": RM["prop_in"] * 12.7}])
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
fr = S.sketch_at("Top", FZ0, airfoil_items(fin_sec(0)), "Fin root")   # the fin stands on the stab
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
# ventral fin / tail skid (rear landing point)
vk = S.sketch_at("Front", 2.5, [{"type": "polyline", "points": r3([[VT["x_le"] + 10, BZ], [VT["x_le"] + 115, BZ], [VT["x_le"] + 110, BZ - 108], [VT["x_le"] + 80, BZ - 108]]), "closed": True}])
vfin = S.feature("extrude", "Ventral fin / tail skid", profiles=[{"sketch": vk}], depth="5", op="new")
# tail servos (9 g, 23 x 12.2 x 22.5): elevator under the stab on the port side (arm outboard, pushrod aft to the
# port elevator; the two elevator halves are joined by a 2 mm wire U-joiner), rudder flat in the fin
cut(fin, xbox(789.5, 813.5, -8, 8, 23.5, 47.5, "Rudder servo pocket"))

# ================================================================ AVIONICS (placeholder solids at true size)
def blk(name, x0, x1, y0, y1, z0, h):
    k = S.sketch_at("Top", z0, box_items(x0, x1, y0, y1))
    return S.feature("extrude", name, profiles=[{"sketch": k}], depth=str(h), op="new")

BB = FU["battery_bay"]
BXC = HN.BXC   # battery CG for CG 63 with 6S2P (design/out_mass_cg.json); 6S3P (189 long) sits at x=+8.4
bulk = [blk(f"Bulkhead x={bx}", bx - 1.5, bx + 1.5, -40, 40, -66, 46) for bx in (-136, 106)]  # 3 mm ply
spacer = blk("Battery spacer 6S2P (printed)", -134.5, BXC - 63.5, -30, 30, -60, 30)
cut(spacer, xbox(-132.9, BXC - 65.1, -28.4, 28.4, -58.4, -29, "Spacer hollow"))
cut(hatch2, zprism(circ((235, 0), 3), 10, 63, "GPS cable bore"))
# front landing skid bow (printed PETG/TPU or 4 mm CF rod), track 300 mm
bow_c = [(-150, -152), (-40, -75), (40, -75), (150, -152)]
bow = r3([(y, z + 3) for y, z in bow_c] + [(y, z - 3) for y, z in bow_c[::-1]])   # 6 mm CF rod bow (modelled as a 6 mm strip)
bwk = S.sketch_at("Right", -158, [{"type": "polyline", "points": bow, "closed": True}])
skid = S.feature("extrude", "Front skid bow", profiles=[{"sketch": bwk}], depth="16", op="new")
S.sub((fus, 0), [(skid, 0)], keep=True)                       # groove for the bow in the belly skin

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
hub = xprism(circ((NY, 0), 7), PX - 80, PX - 68, "Prop hub L")
pdisc = xprism(circ((NY, 0), FM["prop_in"] * 12.7), PX - 74, PX - 72, "Prop disc L (10in)")
# ---- shaft, bearings, servo, pinion, ESC
shaft = yprism(circ((PX, 0), 2.5), NY + 19, NY - 19, "Tilt shaft L (5 x 38 steel)")
brg = [yprism(circ((PX, 0), 6.5) + circ((PX, 0), 2.5), NY + y1, NY + y0, "Bearing 695") for y0, y1 in ((8.5, 12.5), (-12.5, -8.5))]
pinion = yprism(poly(gear_outline(GEAR_M, Z_PIN, PIN_X, 0, 180.0 / Z_PIN)) + circ((PIN_X, 0), 1.6), NY - 13, NY - 19, "Tilt pinion L (m1.5 z16)")
cut(pinion, yprism(circ((PIN_X, 0), 2.98), NY - 12.9, NY - 17, "Servo spline socket"))
# gear cover: closes the window that gives access to the pinion; the pinion screw is reached through its hole
gcover = nac_piece(PIN_X - 15.2, PIN_X + 15.7, -40, -20.4, -15.2, 15.2, "Gear cover L")
cut(gcover, yprism(circ((PIN_X, 0), 3.2), NY - 20, NY - 41, "Pinion screw access"))
harness_cuts({"pod": pod, "head": head, "gcover": gcover})
nac_src = [(pod, 0), (fair, 0), (esccov, 0), (svcov, 0), (head, 0), (pinion, 0), (brg[0], 0), (brg[1], 0), (shaft, 0),
           (hub, 0), (pdisc, 0), (gcover, 0)]
nmir = S.feature("mirror", "Mirror port->stbd", bodies=[S.body(*b) for b in nac_src], plane={"kind": "origin_plane", "plane": "Front"})
for (src, nm, col, kw) in [((pod, 0), "Tilt pod (printed)", C_PRINT, {}), ((fair, 0), "Nacelle tail fairing (printed)", C_PRINT, {}),
                           ((esccov, 0), "ESC cover (printed)", "#b8431a", {}), ((svcov, 0), "Servo cover (printed)", "#b8431a", {}),
                           ((head, 0), "Tilt head (printed PET-CF)", C_CF, {}), ((pinion, 0), "Tilt pinion z16 (printed)", C_ANT, {}),
                           ((brg[0], 0), "Bearing 695 inner", C_MOTOR, {"finish": "metal"}), ((brg[1], 0), "Bearing 695 outer", C_MOTOR, {"finish": "metal"}),
                           ((shaft, 0), "Tilt shaft 5mm", C_MOTOR, {"finish": "metal"}),
                           ((hub, 0), "Front prop hub", C_CF, {}), ((pdisc, 0), "Front prop disc 10x8", C_PROP, {"finish": "glass"}),
                           ((gcover, 0), "Gear cover (printed)", "#b8431a", {})]:
    S.name(src, nm + " L", col, **kw)
    S.name((nmir, nac_src.index(src)), nm + " R", col, **kw)
S.use(0)


# ================================================================ STUDIO 2: rear pylon, tail mount, GPS mast, skid clamp
S.use(2, "Pylon, tail mount, mast, clamp (printed)")
# local copies of the airframe shapes these parts fit against (used up as cutters)
boom_d = (xprism(circ((0, BZ), TB["od"] / 2), TB["x0"], TB["x1"] + 30, "Boom (cutter)"), 0)
hatch2_d = (fus_loft(FST[5:9], name="Avionics hatch shape (cutter)"), 0)
skid_d = (xprism([{"type": "polyline", "points": bow, "closed": True}], -158, -142, "Skid bow (cutter)"), 0)
# ---- rear motor pylon: hollow streamlined mast that reaches down through the foam and is bonded onto the tail boom,
# open at the bottom so the 4 motor screws (M3 on a 19 mm circle) go in from below; phase wires run down inside
pylon = pyl_loft(PYL, "Rear motor pylon")
cut(pylon,
    pyl_loft([(-6, RX - 32, RX + 24, 9), (12, RX - 31, RX + 25, 9), (47, RX - 27, RX + 27, 9.5)], "Pylon cavity"),
    zprism(circ((RX, 0), 5), 46, 53, "Motor shaft clearance"),
    xprism(circ((0, 6.5), 3.6), 362, RX - 28, "Wire duct to the ESC"))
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
cut(tmount, stabcut,
    xbox(771, 835, -0.75, 0.75, -23, -12, "Clamp slit"),
    yprism(circ((782, -18), 1.6), 13, -13, "M3 pinch bolt"),
    yprism(circ((824, -18), 1.6), 13, -13, "M3 pinch bolt"),
    yprism(circ((782, -18), 3.3), -9, -13, "Pinch bolt head recess"), yprism(circ((824, -18), 3.3), -9, -13, "Pinch bolt head recess"))
# ---- GPS mast: saddle flange on the avionics hatch (2x M2), 10/6 mm tube with the cable inside, tray with a rim
gpsm = zprism(circ((235, 0), 19), 15, 24.5, "GPS mast")
S.sub((gpsm, 0), [hatch2_d])
join(gpsm,
     zprism(circ((235, 0), 5), 23, 60.5, "Mast tube"),
     zprism(box_items(223.6, 246.4, -11.4, 11.4), 60, 62, "GPS tray"),
     zprism(box_items(223.6, 246.4, -11.4, 11.4) + box_items(224.8, 245.2, -10.2, 10.2), 62, 65, "Tray rim"))
cut(gpsm, zprism(circ((235, 0), 3), 10, 63, "GPS cable bore"), xbox(244, 247, -3, 3, 62, 66, "Cable notch"))
# ---- skid clamp: saddle under the belly that traps the bow, 4x M3 into a ply plate bonded inside the floor
sclamp = xbox(-166, -134, -30, 30, -84, -70, "Skid bow clamp")
cut(sclamp, xprism(superellipse(98, 100, -24, n=6.0), -170, -130, "Belly shape"))
S.sub((sclamp, 0), [skid_d])
# ---- nose module: printed ring that fairs the fuselage section at x = -326 into a 65 mm circle, and the clear dome
XN = -326.0
(xa, wa, ha, za, na), (xb, wb, hb_, zb, nb) = FST[1], FST[2]
fq = (XN - xa) / (xb - xa)
nsec = superellipse(wa + fq * (wb - wa), ha + fq * (hb_ - ha), za + fq * (zb - za), n=na + fq * (nb - na))
nr0 = S.sketch_at("Right", XN, nsec)
nr1 = S.sketch_at("Right", HN.DOME_X, circ((0, HN.CZ), 32.5))
nring = S.feature("loft", "Nose ring", profiles=[{"sketch": nr0}, {"sketch": nr1}], op="new")
cut(nring, xprism(circ((0, HN.CZ), HN.RING_BORE), HN.DOME_X - 1, XN + 1, "Ring bore"),
    xprism(circ((0, HN.CZ), HN.DOME_R + 0.2), HN.DOME_X - 1, HN.DOME_X + 3, "Dome rebate"))


def dome_loft(R, name=None):
    th = np.radians([0, 15, 30, 45, 60, 72, 82, 88])
    sk = [S.sketch_at("Right", round(HN.DOME_X - R * np.sin(t), 3), circ((0, HN.CZ), round(R * np.cos(t), 3))) for t in th]
    return S.feature("loft", name, profiles=[{"sketch": k} for k in sk], op="new")


dome = dome_loft(HN.DOME_R, "Camera dome")
skirt = xprism(circ((0, HN.CZ), HN.DOME_R), HN.DOME_X, HN.DOME_X + 3, "Dome skirt")
join(dome, skirt)
cut(dome, dome_loft(HN.DOME_R - 1.5, "Dome inside"), xprism(circ((0, HN.CZ), HN.DOME_R - 1.5), HN.DOME_X - 0.01, HN.DOME_X + 4, "Skirt inside"))
harness_cuts({"pylon": pylon, "tmount": tmount, "gpsm": gpsm, "sclamp": sclamp, "nosering": nring})
S.name((nring, 0), "Nose ring (printed ABS)", C_PRINT)
S.name((dome, 0), "Camera dome (clear, 60 mm)", "#bfe3ff", finish="glass")
for b_, n_ in [(pylon, "Rear motor pylon (printed)"), (tmount, "Tail mount (printed)"), (gpsm, "GPS mast (printed)"), (sclamp, "Skid bow clamp (printed)")]:
    S.name((b_, 0), n_, C_PRINT)
S.use(0)

# ================================================================ MIRROR port -> starboard
mir_src = [(wingL, 0), (ailL, 0), (ospar, 0), (elevL, 0), (stabL, 0)]   # stab last: its copy fuses with the original
if not DEV:
    harness_cuts({"fus": fus, "hatch": hatch, "hatch2": hatch2, "wing": wingL, "aileron": ailL, "boom": boom, "stab": stabL,
                  "elevator": elevL, "fin": fin, "rudder": rud})
    mir = S.feature("mirror", "Mirror port->stbd", bodies=[S.body(*b) for b in mir_src], plane={"kind": "origin_plane", "plane": "Front"})
    M = {src: (mir, i) for i, src in enumerate(mir_src)}
    S.feature("boolean", kind="subtract", target=S.body(*M[(wingL, 0)]), keep_tools=False,
              tools=[S.body(prim(c["prim"], c["name"])) for c in HN.CUTS if c["target"] == "wing_r"])
    # the wing roots sit in shallow seats in the fuselage sides (the panels butt at y = 46, the wall reaches 48.6)
    S.sub((fus, 0), [(wingL, 0), M[(wingL, 0)]], keep=True)
    S.sub((hatch2, 0), [(wingL, 0), M[(wingL, 0)]], keep=True)
    S.feature("boolean", kind="subtract", target=S.body(elevL), keep_tools=False,
              tools=[S.body(prim(c["prim"], c["name"])) for c in HN.CUTS if c["target"] == "elevator_l"])

# ================================================================ names / colours
def both(src, name, *a, **k):
    S.name(src, name + " L", *a, **k)
    if not DEV:
        S.name(M[src], name + " R", *a, **k)

both((wingL, 0), "Wing panel", C_FOAM, finish="satin")
both((ailL, 0), "Aileron", C_CTRL, finish="satin")
both((ospar, 0), "Outer spar 10x8 CF", C_CF, finish="glossy")
S.name((stabL, 0), "Stabiliser (one piece)", C_FOAM, finish="satin")
both((elevL, 0), "Elevator", C_CTRL, finish="satin")
S.name((spar, 0), "Main spar 12x10 CF", C_CF, finish="glossy")
S.name((pin, 0), "Wing pin 4mm CF", C_CF)
S.name((rhub, 0), "Rear prop hub", C_CF)
S.name((rdisc, 0), "Rear prop disc 12x6", C_PROP, finish="glass")
S.name((boom, 0), "Tail boom 16x14 CF", C_CF, finish="glossy")
S.name((fin, 0), "Fin", C_FOAM, finish="satin")
S.name((rud, 0), "Rudder", C_CTRL, finish="satin")
S.name((vfin, 0), "Ventral fin / tail skid", C_CF)
for b, n, c in [(skid, "Front skid bow", C_PRINT), (bulk[0], "Ply bulkhead fwd", "#b08850"), (bulk[1], "Ply bulkhead aft", "#b08850"),
                (spacer, "Battery spacer 6S2P (printed)", C_PRINT)]:
    S.name((b, 0), n, c)

# ================================================================ electrical parts, linkages, hard points (cad/harness.py)
# rCAD's build time grows with the square of the number of bodies in a Part Studio, so these go into several small ones
NEXT = [3]


def new_studio(name):
    S.use(NEXT[0], name)
    NEXT[0] += 1
    return NEXT[0] - 1


def chunks(lst, n):
    return [lst[i:i + n] for i in range(0, len(lst), n)]


HPART = {}


def touching(a, b, tol=0.02):
    def bb(p):
        if p[0] == "box":
            return np.array([p[1], p[3], p[5]]), np.array([p[2], p[4], p[6]])
        _, ax, u, v, r, t0, t1 = p
        k = "xyz".index(ax)
        lo, hi = np.zeros(3), np.zeros(3)
        o = [i for i in range(3) if i != k]
        lo[k], hi[k] = t0, t1
        lo[o[0]], hi[o[0]], lo[o[1]], hi[o[1]] = u - r, u + r, v - r, v + r
        return lo, hi
    (al, ah), (bl, bh) = bb(a), bb(b)
    return bool(np.all(al <= bh + tol) and np.all(bl <= ah + tol))


for ci, chunk in enumerate(chunks(HN.all_items(HN.PARTS), 12)):
  new_studio("Electronics and hardware %d" % (ci + 1))
  for it in chunk:
    # primitives that touch are joined; separate pieces (4 standoffs, 2 plates) stay separate bodies of the same part
    groups = []
    for p_ in it["prims"]:
        hit = [g for g in groups if any(touching(p_, q) for q in g)]
        for g in hit:
            groups.remove(g)
        groups.append(sum(hit, []) + [p_])
    HPART[it["name"]] = []
    for g in groups:
        HPART[it["name"]] += [prim(p_) for p_ in g]     # no unions: rCAD's fuse can hang on tangent cylinders
    for key_, pname_ in HN.PART_TARGETS.items():
        if it["name"].startswith(pname_):
            harness_cuts({key_: HPART[it["name"]][0]}, side=it["side"] or None)
    for k, b_ in enumerate(HPART[it["name"]]):
        S.name((b_, 0), it["name"] + ("" if k == 0 else " (%d)" % (k + 1)), it["colour"])

# ================================================================ STUDIOS 4-6: wiring, every wire swept along its route
def sweep_wire(w):
    """one body per wire: a cylinder per straight segment (overlapping at the bends), joined"""
    pts = [np.array(p, float) for p in w["pts"]]
    pts = [p for i, p in enumerate(pts) if i == 0 or np.linalg.norm(p - pts[i - 1]) > 1e-6]
    r = round(w["od"] / 2, 3)
    base = ("Right", "Front", "Top")
    off = lambda k, v: -v if k == 1 else v                               # Front offset d is the plane y = -d
    uv = lambda k, q: [round(float(q[i]), 3) for i in range(3) if i != k]
    segs = []
    for i in range(len(pts) - 1):
        a, b = pts[i], pts[i + 1]
        d = (b - a) / np.linalg.norm(b - a)
        a = a - d * (0.8 * r if i > 0 else 0)                            # overlap the neighbours so the bends close
        b = b + d * (0.8 * r if i < len(pts) - 2 else 0)
        moving = [k for k in range(3) if abs(b[k] - a[k]) > 1e-6]
        if len(moving) == 1:
            k = moving[0]
            segs.append(prim(HN.cyl("xyz"[k], *uv(k, a), r, a[k], b[k])))
        else:                                                            # slanted, in a plane x, y or z = const
            c = [k for k in range(3) if k not in moving][0]
            k = int(np.argmax(np.abs(b - a)))
            path = S.sketch_at(base[c], off(c, a[c]), [{"type": "polyline", "points": [uv(c, a), uv(c, b)], "closed": False}])
            prof = S.sketch_at(base[k], off(k, a[k]), [{"type": "circle", "center": uv(k, a), "radius": r}])
            segs.append(S.feature("sweep", profiles=[{"sketch": prof}], op="new",
                                  path=[{"kind": "sketch_curve", "sketch": path, "curve": 3}]))
    return segs


for ci, chunk in enumerate(chunks(HN.all_items(HN.WIRES), 6)):
    new_studio("Wiring %d" % (ci + 1))
    for w in chunk:
        for k, f in enumerate(sweep_wire(w)):
            S.name((f, 0), "Wire: " + w["name"] + ("" if k == 0 else " (%d)" % (k + 1)), w["colour"])

# ================================================================ STUDIOS 7-9: reference models (motor, VTX, camera)
REF = os.path.join(HERE, "ref")
ROT = lambda ax, deg: (ax, deg)
IMPORTS = [("motor", "Motor (reference model: 3115 scaled to the 2812 can)", "motor_3115.step", 0.936,
            {0: "base", 1: "stator", 14: "bell", 15: "accent", 30: "shaft", 31: "lead 1", 32: "lead 2", 33: "lead 3"}),
           ("vtx", "VTX Walksnail Avatar GT (reference model)", "walksnail_avatar_gt.step", 1.0,
            {i: "part %d" % i for i in list(range(24, 45)) + [51, 52, 53, 54, 55]}),
           ("cam", "Camera Walksnail HD Pro (reference model)", "walksnail_hd_pro_camera.step", 1.0,
            {0: "lens", 1: "lens ring", 2: "board", 3: "back plate", 12: "housing"})]
REFBODIES = {}
REFSTUDIO = {}
for key, sname, fn, sc_, keep in IMPORTS:
    si = REFSTUDIO[key] = new_studio(sname)
    S._next()
    S.call("import_file", path=os.path.join(REF, fn), name=sname.split(" (")[0], scale=sc_)
    REFBODIES[si] = keep


def rot(axis, deg):
    a = np.radians(deg); c, s_ = np.cos(a), np.sin(a)
    x, y, z = axis
    return np.array([[c + x * x * (1 - c), x * y * (1 - c) - z * s_, x * z * (1 - c) + y * s_],
                     [y * x * (1 - c) + z * s_, c + y * y * (1 - c), y * z * (1 - c) - x * s_],
                     [z * x * (1 - c) - y * s_, z * y * (1 - c) + x * s_, c + z * z * (1 - c)]])


def axis_angle(R):
    ang = np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))
    if ang < 1e-6:
        return None
    if abs(ang - 180) < 1e-4:
        v = np.sqrt(np.clip((np.diag(R) + 1) / 2, 0, 1))
        k = int(np.argmax(v))
        ax = np.array([(R[k, i] + R[i, k]) / (4 * v[k]) if i != k else v[k] for i in range(3)])
    else:
        ax = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * np.sin(np.radians(ang)))
    return {"axis": [round(float(v), 6) for v in ax], "angle": round(float(ang), 4)}


I3 = np.eye(3)
PIV = np.array([PX, 0.0, 0.0])
# placements of the reference models: (name, studio, rotation, position, tilts with the head)
PLACE = [("Front motor L", REFSTUDIO["motor"], rot((0, 1, 0), -90), (PX - 34, NY, 0), True), ("Front motor R", REFSTUDIO["motor"], rot((0, 1, 0), -90), (PX - 34, -NY, 0), True),
         ("Rear motor", REFSTUDIO["motor"], I3, (RX, 0, RPZ), False),
         ("VTX Avatar GT", REFSTUDIO["vtx"], rot((0, 0, 1), -90), (-238, 0, -29.3), False),
         ("Camera HD Pro", REFSTUDIO["cam"], rot((0, 0, 1), 90), (HN.CX - 10.35, 0, HN.CZ), False)]
HEADDIR = {"+z": I3, "-z": rot((1, 0, 0), 180), "+x": rot((0, 1, 0), 90), "-x": rot((0, 1, 0), -90),
           "+y": rot((1, 0, 0), -90), "-y": rot((1, 0, 0), 90)}
STD = {"shcs": "ISO 4762", "button": "ISO 7380", "set": "ISO 4026", "nut": "ISO 4032", "locknut": "DIN 985"}


def placed(R0, t0, tilt_deg):
    """assembly_insert rotate/position for a part placed by (R0, t0) and then tilted about the pivot line"""
    R, t = np.array(R0, float), np.array(t0, float)
    if tilt_deg:
        T = rot((0, 1, 0), tilt_deg)
        R, t = T @ R, T @ (t - PIV) + PIV
    a = {"position": [round(float(v), 3) for v in t]}
    aa = axis_angle(R)
    if aa:
        a["rotate"] = aa
    return a


# ================================================================ assemblies: cruise (as modelled) and hover (front heads tilted 90 deg)
TILT = ("Tilt head", "Front prop hub", "Front prop disc", "Tilt shaft")
SHELL = ("Camera dome", "Nose ring", "Fuselage", "Battery hatch", "Avionics hatch", "Wing panel", "Tilt pod", "Nacelle tail fairing", "Aileron L", "Aileron R",
         "Stabiliser", "Elevator L", "Elevator R", "Fin", "Rudder", "Front prop disc", "Rear prop disc", "Gear cover", "ESC cover", "Servo cover")
S.use(len(S.st) - 1)
# assembly 2 shows the systems alone: everything except the shells, so the wiring and the hardware can be seen
for ai, (aname, tilt_deg) in enumerate([] if DEV == "noasm" else [("Cruise configuration", 0), ("Hover configuration", 90),
                                                                  ("Systems (shells hidden)", 0)]):
    S.postcall("create_assembly", name=aname)
    for si, st in enumerate(S.st):
        for d in st["names"]:
            if d.get("hidden") or (DEV and si == 0) or (ONLY and si not in ONLY):
                continue
            if ai == 2 and d["name"].startswith(SHELL) and not d["name"].startswith("Fin tongue"):
                continue
            a = {"assembly": ai, "studio": si, "body": d["body"], "name": d["name"], "fixed": True}
            if tilt_deg and d["name"].startswith(TILT):
                a.update(placed(I3, (0, 0, 0), tilt_deg))
            S.postcall("assembly_insert", **a)
    for pname, si, R0, t0, tilts in PLACE:
        for bi, bname in ([] if ONLY and si not in ONLY else REFBODIES[si].items()):
            S.postcall("assembly_insert", assembly=ai, studio=si, body=[1, bi], name=pname + ": " + bname, fixed=True,
                       **placed(R0, t0, tilt_deg if tilts else 0))
    for f in HN.all_items(HN.FASTENERS):
        a = {"assembly": ai, "standard": STD[f["kind"]], "size": f["size"], "name": f["name"], "fixed": True}
        if f["length"]:
            a["length"] = f["length"]
        a.update(placed(HEADDIR[f["head"]], f["at"], tilt_deg if f["tilt"] else 0))
        S.postcall("insert_standard_part", **a)
# every printed part in one assembly: export it as STEP to get the whole print set, one body per part
PRINTED = [(si, d) for si, st in enumerate(S.st) for d in st["names"] if "(printed" in d["name"] and not (DEV and si == 0) and not (ONLY and si not in ONLY)]
if DEV != "noasm":
    S.postcall("create_assembly", name="Printed parts")
    for si, d in PRINTED:
        S.postcall("assembly_insert", assembly=3, studio=si, body=d["body"], name=d["name"], fixed=True)
# where the reference models sit, for tests/check_harness.py (their studios hold them at the origin)
json.dump({"n_studios": len(S.st), "ref_studios": sorted(REFSTUDIO.values()),
           "place": [dict(name=n_, studio=si, R=np.array(R0).tolist(), t=list(t0), bodies=list(REFBODIES[si].values())) for n_, si, R0, t0, _ in PLACE]},
          open(os.path.join(HERE, "out_layout.json"), "w"), indent=1)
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
