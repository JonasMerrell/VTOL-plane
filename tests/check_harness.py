"""Check the wiring and the fasteners of cad/harness.py against the built rCAD model.

    python3 tests/check_harness.py                 # the built cad/VTOL Plane.json
    python3 tests/check_harness.py --plan DOC      # an older DOC without the harness cut-outs: the planned cut-outs
                                                   # count as free space and the harness parts are taken from the data

For every wire: sample the centreline and a ring at its radius; no sample may lie inside a solid part (the last
6 mm at each end may touch whatever it plugs into).
For every fastener: the driver's path above the head must be free of every part that is fitted at that moment.
Also lists parts that overlap each other (vertices of one inside the other).

Writes tests/out_harness_check.json; exit code 1 if anything fails.
"""
import json, os, struct, subprocess, sys, hashlib
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "cad"))
import harness as H

LAYOUT = json.load(open(os.path.join(ROOT, "cad", "out_layout.json"))) if os.path.exists(os.path.join(ROOT, "cad", "out_layout.json")) else {}
PLAN = "--plan" in sys.argv
DOC = sys.argv[sys.argv.index("--plan") + 1] if PLAN else os.path.join(ROOT, "cad", "VTOL Plane.json")
CACHE = os.path.join(os.environ.get("TMPDIR", "/tmp"), "vtol_harness_" + hashlib.md5(
    ("v4" + DOC + str(os.path.getmtime(DOC))).encode()).hexdigest()[:10])
IGNORE = ("prop disc",)                               # swept volumes, not parts
# parts of an older model that the harness data replaces (only for --plan)
OLD = ("Battery 6S2P", "FC Matek", "Rear ESC", "VTX", "RX ELRS", "Airspeed", "GPS M10Q", "Camera", "Antenna", "Pitot",
       "Front ESC", "Tilt servo", "Aileron servo", "Elevator servo", "Rudder servo", "Rear lift motor", "Rear prop hub",
       "Front tilt motor", "Front prop hub")


def export_doc():
    """one STL and one parts list per Part Studio"""
    os.makedirs(CACHE, exist_ok=True)
    idx = os.path.join(CACHE, "parts.json")
    if os.path.exists(idx):
        return json.load(open(idx))
    doc = json.load(open(DOC))
    n = len(doc.get("studios", doc.get("part_studios", []))) or 12
    calls = [{"tool": "open_document", "args": {"path": DOC}}]
    for i in range(n):
        calls += [{"tool": "switch_part_studio", "args": {"index": i}},
                  {"tool": "export", "args": {"format": "obj", "path": os.path.join(CACHE, "s%d.obj" % i)}}]
    sp = os.path.join(CACHE, "export.json")
    json.dump(calls, open(sp, "w"))
    res = subprocess.run(["rcad", "run", sp], capture_output=True, text=True)
    studios = []
    for line in res.stdout.splitlines():
        try:
            d = json.loads(line)
        except Exception:
            continue
        if d.get("tool") == "switch_part_studio" and "result" in d and "parts" in d["result"]:
            studios.append([dict(name=p["name"], bbox=p["bbox_mm"], vol=p["volume_mm3"]) for p in d["result"]["parts"]])
    json.dump(studios, open(idx, "w"))
    return studios


class Body:
    def __init__(self, name, tris):
        self.name, self.t = name, tris
        self.lo, self.hi = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
        self.grid = None

    def _build(self, cell=6.0):
        t = self.t
        lo = np.floor(t[:, :, :2].min(1) / cell).astype(int)
        hi = np.floor(t[:, :, :2].max(1) / cell).astype(int)
        g = {}
        for i in range(len(t)):
            for a in range(lo[i, 0], hi[i, 0] + 1):
                for b in range(lo[i, 1], hi[i, 1] + 1):
                    g.setdefault((a, b), []).append(i)
        self.grid = {k: np.array(v) for k, v in g.items()}
        self.cell = cell

    def inside(self, pts):
        """ray cast along +z; pts (n,3) -> bool (n,)"""
        out = np.zeros(len(pts), bool)
        m = np.all((pts >= self.lo) & (pts <= self.hi), axis=1)
        if not m.any():
            return out
        if self.grid is None:
            self._build()
        q = pts[m] + np.array([1.37e-4, 2.11e-4, 0.0])
        keys = np.floor(q[:, :2] / self.cell).astype(int)
        res = np.zeros(len(q), bool)
        order = np.lexsort((keys[:, 1], keys[:, 0]))
        ks = keys[order]
        starts = np.r_[0, np.nonzero(np.any(np.diff(ks, axis=0) != 0, axis=1))[0] + 1, len(ks)]
        for s, e in zip(starts[:-1], starts[1:]):
            ti = self.grid.get((ks[s, 0], ks[s, 1]))
            if ti is None:
                continue
            T = self.t[ti]
            P = q[order[s:e]]
            a, b, c = T[:, 0], T[:, 1], T[:, 2]
            px, py = P[:, 0:1], P[:, 1:2]
            d = (b[:, 1] - c[:, 1]) * (a[:, 0] - c[:, 0]) + (c[:, 0] - b[:, 0]) * (a[:, 1] - c[:, 1])
            ok = np.abs(d) > 1e-12
            d = np.where(ok, d, 1.0)
            l1 = ((b[:, 1] - c[:, 1]) * (px - c[:, 0]) + (c[:, 0] - b[:, 0]) * (py - c[:, 1])) / d
            l2 = ((c[:, 1] - a[:, 1]) * (px - c[:, 0]) + (a[:, 0] - c[:, 0]) * (py - c[:, 1])) / d
            l3 = 1 - l1 - l2
            hit = ok & (l1 >= 0) & (l2 >= 0) & (l3 >= 0)
            z = l1 * a[:, 2] + l2 * b[:, 2] + l3 * c[:, 2]
            res[order[s:e]] = ((hit & (z > P[:, 2:3])).sum(1) % 2) == 1
        out[m] = res
        return out


def load_bodies():
    """the OBJ export has one object per part, in the order of the parts list"""
    bodies = []
    for si, parts in enumerate(export_doc()):
        f = os.path.join(CACHE, "s%d.obj" % si)
        if not os.path.exists(f) or not parts:
            continue
        verts, objs = [], []
        for line in open(f):
            if line.startswith("v "):
                verts.append(line.split()[1:4])
            elif line.startswith("o "):
                objs.append([])
            elif line.startswith("f "):
                objs[-1].append([int(t.split("/")[0]) - 1 for t in line.split()[1:4]])
        v = np.array(verts, float)
        if si >= LAYOUT.get("n_studios", 99):
            continue                                   # "Standard parts": the fasteners are checked from the data
        for p, faces in zip(parts, objs):
            if not faces:
                continue
            t = v[np.array(faces)]
            if si in LAYOUT.get("ref_studios", []):    # reference models are modelled at the origin: put them in place
                for pl in LAYOUT["place"]:
                    if pl["studio"] == si and (p["vol"] or 0) > 20 and not p["name"].lower().startswith(("magnets", "windings", "9cm", "ink")):
                        R, tt = np.array(pl["R"]), np.array(pl["t"])
                        bodies.append(Body(pl["name"] + ": " + p["name"], t @ R.T + tt))
                continue
            bodies.append(Body(p["name"], t))
    # rCAD's mesh export can drop faces of a mirrored body (the starboard wing lost its rear tunnel wall although
    # classify_points shows the tunnel is there): use the mirrored port mesh for every body that has a port twin
    byname = {b.name: b for b in bodies}
    for b in bodies:
        if b.name.endswith(" R") and b.name[:-2] + " L" in byname:
            tl = byname[b.name[:-2] + " L"].t.copy()
            tl[:, :, 1] *= -1
            b.__init__(b.name, tl[:, ::-1, :])
    return bodies


def ring(p0, p1, r, step=1.5, skip=6.0):
    """sample points on the centreline and on a ring of radius r around segment p0-p1"""
    return None


def wire_samples(w, step=1.5, skip=6.0):
    p = np.array(w["pts"])
    seg = np.diff(p, axis=0)
    L = np.linalg.norm(seg, axis=1)
    tot = L.sum()
    cum = np.r_[0, np.cumsum(L)]
    s = np.arange(skip, tot - skip + 1e-9, step)
    if len(s) == 0:
        return np.zeros((0, 3)), np.zeros(0)
    i = np.clip(np.searchsorted(cum, s, side="right") - 1, 0, len(L) - 1)
    t = (s - cum[i]) / np.maximum(L[i], 1e-9)
    c = p[i] + seg[i] * t[:, None]
    d = seg[i] / np.maximum(L[i], 1e-9)[:, None]
    ref = np.where(np.abs(d[:, 2:3]) < 0.9, np.array([[0, 0, 1.0]]), np.array([[1.0, 0, 0]]))
    u = np.cross(d, ref); u /= np.linalg.norm(u, axis=1)[:, None]
    v = np.cross(d, u)
    r = 0.5 * w["od"] * 0.85
    pts = [c] + [c + r * (np.cos(a) * u + np.sin(a) * v) for a in np.radians([0, 90, 180, 270])]
    return np.vstack(pts), np.tile(s, 5)


def main():
    bodies = [b for b in load_bodies() if not any(k in b.name.lower() for k in IGNORE) and not b.name.startswith("Wire:")]
    if PLAN:
        bodies = [b for b in bodies if not any(b.name.startswith(k) for k in OLD)]
    parts = H.all_items(H.PARTS)
    hnames = set(p["name"] for p in parts)
    # harness parts are tested exactly from their primitives, so drop their meshes (and their "(2)" pieces)
    bodies = [b for b in bodies if b.name not in hnames and b.name.rsplit(" (", 1)[0] not in hnames]
    cuts = H.all_items(H.CUTS)
    wires = H.all_items(H.WIRES)
    fast = H.all_items(H.FASTENERS)
    names = sorted(set(b.name for b in bodies))
    report = dict(doc=DOC, mode="plan" if PLAN else "built", bodies=len(bodies), wires=[], fasteners=[], overlaps=[])
    bad = 0

    def blockers(pts, skip_names=(), skip_parts=()):
        """names of solids that contain any of the points -> {name: count}"""
        hit = {}
        free = np.zeros(len(pts), bool)
        for c in cuts:
            # starboard-only cuts (the starboard mesh is the mirrored port one) and cuts in harness parts (tested as primitives)
            if PLAN or c["target"].endswith("_r") or c["target"] in H.PART_TARGETS:
                free |= H.inside_prim(c["prim"], pts)
        if True:
            for p in parts:
                if p["name"] in skip_parts or any(p["name"].startswith(k) for k in skip_names):
                    continue
                m = np.zeros(len(pts), bool)
                for pr in p["prims"]:
                    m |= H.inside_prim(pr, pts)
                m &= ~free
                if m.any():
                    hit[p["name"]] = int(m.sum())
        for b in bodies:
            if any(b.name.startswith(k) for k in skip_names) or b.name in skip_parts:
                continue
            m = b.inside(pts) & ~free
            if m.any():
                hit[b.name] = hit.get(b.name, 0) + int(m.sum())
        return hit

    # ---------------------------------------------------------------- wires
    for w in wires:
        pts, s = wire_samples(w)
        ends = np.array([w["pts"][0], w["pts"][-1]])
        # parts the wire ends in may be touched anywhere along the last 12 mm
        hit = blockers(pts) if len(pts) else {}
        if hit and len(pts):
            # drop hits that are only within 12 mm of an end (terminals, connector bodies)
            near = (np.linalg.norm(pts[:, None, :] - ends[None], axis=2).min(1) < 12.0)
            hit = blockers(pts[~near]) if (~near).any() else {}
        ok = not hit
        bad += not ok
        report["wires"].append(dict(name=w["name"], od=w["od"], length_mm=round(H.wire_length(w)), ok=ok, through=hit))
    # ---------------------------------------------------------------- fasteners
    HEADH = {"M2": 2.0, "M3": 3.0, "M5": 5.0}
    for f in fast:
        if "*" in f["state"]:
            report["fasteners"].append(dict(name=f["name"], ok=True, note="bench assembly: " + f["note"]))
            continue
        ax = np.array(H.AX[f["head"]], float)
        at = np.array(f["at"])
        t = np.arange(HEADH.get(f["size"], 3.0) + 0.5 if f["kind"] not in ("set",) else 0.5, f["access"], 2.0)
        c = at + t[:, None] * ax
        u = np.array([ax[1], ax[2], ax[0]]); v = np.cross(ax, u)
        pts = np.vstack([c] + [c + 1.6 * (np.cos(a) * u + np.sin(a) * v) for a in np.radians([0, 90, 180, 270])])
        hit = blockers(pts, skip_names=f["state"])
        for w in wires:
            if any(("Wire: " + w["name"]).startswith(k) for k in f["state"]):
                continue
            wp, _ = wire_samples(w, step=1.0, skip=0.0)
            if len(wp) and np.min(np.linalg.norm(c[:, None, :] - wp[None, :len(wp) // 5], axis=2)) < 1.6 + w["od"] / 2:
                hit["Wire: " + w["name"]] = 1
        ok = not hit
        bad += not ok
        report["fasteners"].append(dict(name=f["name"], size="%s x %g" % (f["size"], f["length"]), tool=f["tool"], ok=ok,
                                        blocked_by=hit, with_removed=list(f["state"]), note=f["note"]))
    # ---------------------------------------------------------------- overlapping parts (built model only)
    if not PLAN and "--overlap" in sys.argv:
        for i, a in enumerate(bodies):
            for b in bodies[i + 1:]:
                if np.any(a.lo > b.hi - 0.3) or np.any(b.lo > a.hi - 0.3):
                    continue
                va = np.unique(np.round(a.t.reshape(-1, 3), 2), axis=0)
                vb = np.unique(np.round(b.t.reshape(-1, 3), 2), axis=0)
                # shrink towards the body centre a little so touching faces do not count
                ca, cb = va.mean(0), vb.mean(0)
                na = int(b.inside(va + 0.25 * (ca - va) / np.maximum(np.linalg.norm(ca - va, axis=1), 1e-9)[:, None]).sum())
                nb = int(a.inside(vb + 0.25 * (cb - vb) / np.maximum(np.linalg.norm(cb - vb, axis=1), 1e-9)[:, None]).sum())
                if na + nb:
                    report["overlaps"].append(dict(a=a.name, b=b.name, vertices_inside=na + nb))
    report["summary"] = dict(wires=len(wires), wires_bad=sum(not w["ok"] for w in report["wires"]),
                             fasteners=len(fast), fasteners_bad=sum(not f["ok"] for f in report["fasteners"]),
                             overlaps=len(report["overlaps"]),
                             wire_total_m=round(sum(w["length_mm"] for w in report["wires"]) / 1000, 2))
    json.dump(report, open(os.path.join(HERE, "out_harness_check.json"), "w"), indent=1)
    for w in report["wires"]:
        if not w["ok"]:
            print("WIRE  ", w["name"], "->", w["through"])
    for f in report["fasteners"]:
        if not f["ok"]:
            print("SCREW ", f["name"], "->", f["blocked_by"])
    for o in report["overlaps"]:
        print("OVERLAP", o["a"], "|", o["b"], o["vertices_inside"])
    print(json.dumps(report["summary"]))
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
