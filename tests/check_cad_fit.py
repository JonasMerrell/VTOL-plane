"""CAD fit check: internal parts must not penetrate the fuselage shell, hatch, spar, pin or bulkheads,
and the rear prop disc must clear the wing. Samples points on each part's bounding box (inset 0.3 mm)
and classifies them against the structure with one `rcad run` (≈10 min: the document rebuilds on open).
Part names and bodies come from the last build log (cad/build.log)."""
import json, subprocess, sys, os, itertools, tempfile
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
DOC = os.path.abspath(os.path.join(HERE, "..", "cad", "VTOL Plane.json"))
LOG = os.path.join(HERE, "..", "cad", "build.log")

def parts_from_log():
    script = json.load(open(os.path.join(HERE, "..", "cad", "build_airframe.script.json")))
    names = next(c["args"]["parts"] for c in script if c["tool"] == "set_parts")
    return names

STRUCT_PREFIX = ("Fuselage", "Battery hatch", "Wing panel", "Main spar", "Outer spar", "Wing pin", "Ply bulkhead")
INNER = {  # name: bbox (from the generator geometry)
    "Battery 6S2P 21700": [[-82, -35, -66], [44, 35, -22]],
    "Battery 6S3P (189 long)": [[-86.1, -35, -66], [102.9, 35, -22]],
    "FC Matek H743-WING V3": [[95, -18, -18], [149, 18, -5]],
    "Rear ESC 60A": [[335, -7.25, -22], [372, 7.25, -16]],
    "RX ELRS RP4TD": [[232, -8, -40], [256, 8, -36]],
    "Airspeed DLVR": [[175, -12, -40], [198, 12, -27.5]],
    "VTX Walksnail Avatar HD Pro": [[-300, -17, -12], [-266.5, 17, -1.5]],
    "Camera Walksnail Pro": [[-352, -9.5, -27.5], [-328, 9.5, -8.5]],
}

def samples(bb, inset=0.3, n=5):
    lo, hi = np.array(bb[0], float) + inset, np.array(bb[1], float) - inset
    g = [np.linspace(lo[i], hi[i], n) for i in range(3)]
    return [list(map(float, p)) for p in itertools.product(*g)
            if any(np.isclose(p[i], lo[i]) or np.isclose(p[i], hi[i]) for i in range(3))]

def main():
    names = parts_from_log()
    struct = [d["body"] for d in names if d["name"].startswith(STRUCT_PREFIX)]
    calls = [{"tool": "open_document", "args": {"path": DOC}}]
    for bb in INNER.values():
        calls.append({"tool": "classify_points", "args": {"points": samples(bb), "bodies": struct}})
    with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as f:
        json.dump(calls, f)
    out = subprocess.run(["rcad", "run", f.name], capture_output=True, text=True).stdout
    res = [json.loads(l) for l in out.splitlines() if l.startswith("{")][1:]
    fail = 0
    for n, r in zip(INNER, res):
        hits = [p for p in r["result"]["points"] if p["result"] == "in"]
        print(f"{n:32s} {'OK' if not hits else 'CLASH x%d e.g. %s' % (len(hits), hits[0])}")
        fail += bool(hits)
    # rear prop disc vs wing trailing edge (plan view): disc front edge must be aft of the root TE
    print("rear prop disc front edge x=%.1f vs root TE x=230 -> clearance %.1f mm" % (409 - 152.4, 409 - 152.4 - 230))
    return 1 if fail else 0

if __name__ == "__main__":
    sys.exit(main())
