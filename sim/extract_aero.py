"""Extract a compact coefficient table from the aero agent's AeroBuildup model
(analysis/aero_model.py) so the time-domain sim does not call aerosandbox in the loop.

Writes sim/aero_coeffs.json.  Moments are about the design CG (x=63 mm, z=0 in asb ref).
Run once:  python3 sim/extract_aero.py   (~1-2 min).  If aerosandbox / aero_model is missing,
vtol_model.py falls back to its own textbook model.
"""
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "analysis"))
import aero_model as am  # noqa: E402

P = am.load_params()
V = 20.0
out = {"source": "analysis/aero_model.py AeroBuildup + VLM downwash, V=20 m/s, ref CG x=63 mm",
       "S": am.wing_geom(P)["S"], "c": am.wing_geom(P)["mac"], "b": am.wing_geom(P)["b"]}
alphas = [-8, -6, -4, -2, 0, 2, 4, 6, 8, 10, 12, 14, 16, 18]
rows = []
for a in alphas:
    r = am.aero(P, V, a)
    rows.append((a, r["CL"], r["CD"], r["Cm"]))
    print(a, r["CL"], r["CD"], r["Cm"], flush=True)
out["alpha_sweep"] = {"alpha_deg": alphas, "CL": [x[1] for x in rows], "CD": [x[2] for x in rows],
                      "Cm": [x[3] for x in rows]}
r0 = am.aero(P, V, 2.0)
for name, kw, d in (("de", "de", 5.0), ("da", "da", 5.0), ("dr", "dr", 5.0)):
    r1 = am.aero(P, V, 2.0, **{kw: d})
    out[f"d_{name}"] = {k: (r1[k] - r0[k]) / np.radians(d) for k in ("CL", "CD", "CY", "Cl", "Cm", "Cn")}
    print(name, out[f"d_{name}"], flush=True)
rs = am.aero(P, V, 2.0, stability=True)
out["stab_alpha2"] = {k: float(v) for k, v in rs.items()
                      if isinstance(v, (float, int)) and k[:2] in ("CL", "CY", "Cl", "Cm", "Cn")}
tr = am.trim(P, 22.0, 2.6)
out["trim_22_2.6"] = {k: tr[k] for k in ("alpha_trim", "de_trim", "CL", "CD", "D")}
tr = am.trim(P, 36.0, 2.6)
out["trim_36_2.6"] = {k: tr[k] for k in ("alpha_trim", "de_trim", "CL", "CD", "D")}
json.dump(out, open(os.path.join(HERE, "aero_coeffs.json"), "w"), indent=1)
print("done")
