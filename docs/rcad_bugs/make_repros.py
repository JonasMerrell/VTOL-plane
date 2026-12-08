"""Writes the rCAD repro scripts for the bug report in README.md (run: python3 make_repros.py; then rcad run <file>)."""
import json
import numpy as np


def scaling(n):
    c = [{"tool": "new_document", "args": {"units": "mm"}}]
    for i in range(n):
        c += [{"tool": "create_sketch", "args": {"plane": "top"}},
              {"tool": "sketch_add", "args": {"sketch_id": 2 * i + 1, "items": [{"type": "circle", "center": [i * 5, 0], "radius": 1.5}]}},
              {"tool": "add_feature", "args": {"kind": "extrude", "params": {"profiles": [{"sketch": 2 * i + 1}], "depth": "10", "op": "new"}}}]
    return c


def union_hang():
    """one 2.8 mm cable as overlapping cylinders (axis-aligned extrudes + slanted single-line sweeps), then one union"""
    pts = [(116, -16, -6), (116, -16, 2), (108, -24, 2), (108, -24, -8), (95, -37.5, -8), (-150, -37.5, -8), (-150, -37.5, -12),
           (-200, -24, -12), (-260, -8, -12), (-260, -7.4, -12), (-266, -7.4, -14)]
    pts = [np.array(p, float) for p in pts]
    r, c, nid, bodies = 1.4, [{"tool": "new_document", "args": {"units": "mm"}}], [0], []
    base = ("Right", "Front", "Top")

    def feat(fkind, **params):
        nid[0] += 1
        c.append({"tool": "add_feature", "args": {"kind": fkind, "params": params}})
        return nid[0]

    def sketch(k, v, items):
        pl = feat("plane", base={"kind": "origin_plane", "plane": base[k]}, offset=str(round(-v if k == 1 else v, 4)))
        nid[0] += 1
        c.append({"tool": "create_sketch", "args": {"plane": {"kind": "feature_plane", "feature": pl}}})
        c.append({"tool": "sketch_add", "args": {"sketch_id": nid[0], "items": items}})
        return nid[0]

    uv = lambda k, q: [round(float(q[i]), 3) for i in range(3) if i != k]
    for i in range(len(pts) - 1):
        a, b = pts[i], pts[i + 1]
        d = (b - a) / np.linalg.norm(b - a)
        a = a - d * (0.8 * r if i > 0 else 0)
        b = b + d * (0.8 * r if i < len(pts) - 2 else 0)
        mov = [k for k in range(3) if abs(b[k] - a[k]) > 1e-6]
        k = int(np.argmax(np.abs(b - a)))
        prof = sketch(k, a[k], [{"type": "circle", "center": uv(k, a), "radius": r}])
        if len(mov) == 1:
            bodies.append(feat("extrude", profiles=[{"sketch": prof}], depth=str(round(abs(b[k] - a[k]), 4)), op="new",
                               **({"opposite": True} if b[k] < a[k] else {})))
        else:
            cc = [q for q in range(3) if q not in mov][0]
            path = sketch(cc, a[cc], [{"type": "polyline", "points": [uv(cc, a), uv(cc, b)], "closed": False}])
            bodies.append(feat("sweep", profiles=[{"sketch": prof}], op="new", path=[{"kind": "sketch_curve", "sketch": path, "curve": 3}]))
    feat("boolean", kind="union", target={"kind": "body", "body": [bodies[0], 0]}, keep_tools=False,
         tools=[{"kind": "body", "body": [b_, 0]} for b_ in bodies[1:]])
    return c


for n in (60, 120, 240):
    json.dump(scaling(n), open("scaling_%d.json" % n, "w"))
json.dump(union_hang(), open("union_hang.json", "w"))
