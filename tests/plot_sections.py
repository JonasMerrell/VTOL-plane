"""Section drawings of the built model: python3 tests/plot_sections.py -> docs/img/sections_*.png
Slices every part's mesh (from the checker's cached export) with a plane."""
import sys, os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
sys.argv = sys.argv[:1]
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import check_harness as C

OUT = os.path.join(C.ROOT, "docs", "img")


def colour(name):
    n = name.lower()
    if n.startswith(("fuselage", "battery hatch", "avionics hatch", "wing panel", "nose ring")): return "#444444", 1.6
    if n.startswith("camera dome"): return "#3a9bdc", 1.4
    if n.startswith("wire:"): return "#7048e8", 0.7
    if "battery" in n and "hatch" not in n and "spacer" not in n and "xt60" not in n: return "#1c7ed6", 1.2
    if any(k in n for k in ("spar", "boom", "pin")): return "#111111", 1.0
    if any(k in n for k in ("ply", "tray", "floor", "plate", "tongue", "bulkhead")): return "#b08850", 1.0
    if any(k in n for k in ("servo", "vtx", "camera", "fc ", "esc", "rx ", "bec", "gps", "motor", "capacitor", "connector", "xt60")): return "#2f9e44", 0.9
    return "#e05a1a", 0.9


def slice_body(b, axis, val):
    t = b.t
    d = t[:, :, axis] - val
    segs = []
    m = (d.min(1) < 0) & (d.max(1) > 0)
    for tri, dd in zip(t[m], d[m]):
        p = []
        for i in range(3):
            j = (i + 1) % 3
            if (dd[i] < 0) != (dd[j] < 0):
                f = dd[i] / (dd[i] - dd[j])
                p.append(tri[i] + f * (tri[j] - tri[i]))
        if len(p) == 2:
            segs.append(p)
    return np.array(segs) if segs else np.zeros((0, 2, 3))


def panel(ax, bodies, axis, val, hv, xlim, ylim, title):
    for b in bodies:
        if b.lo[axis] > val or b.hi[axis] < val or "prop disc" in b.name.lower():
            continue
        s = slice_body(b, axis, val)
        if len(s):
            c, w = colour(b.name)
            ax.add_collection(LineCollection(s[:, :, hv], colors=c, linewidths=w))
    ax.set_xlim(*xlim); ax.set_ylim(*ylim); ax.set_aspect("equal"); ax.set_title(title, fontsize=9)
    ax.tick_params(labelsize=7); ax.grid(alpha=0.25, lw=0.4)


def main():
    bodies = C.load_bodies()
    fig, ax = plt.subplots(2, 1, figsize=(16, 8.5))
    panel(ax[0], bodies, 1, 0.5, [0, 2], (-375, 450), (-90, 105), "Side section on the centreline (y = 0): x aft, z up, mm")
    panel(ax[1], bodies, 2, -12.0, [0, 1], (-375, 450), (-75, 75), "Plan section at z = -12 (through the wiring level): x aft, y starboard, mm")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "sections_long.png"), dpi=110); plt.close(fig)
    stations = [(-333, "gimbal in the dome ring"), (-238, "VTX on its sled"), (-100, "battery XT60, spacer"), (-2, "battery centre"),
                (60, "spar, wing connectors"), (124, "flight controller"), (235, "GPS mast, receiver"), (350, "rear ESC, boom")]
    fig, axs = plt.subplots(2, 4, figsize=(16, 9))
    for a, (x, lab) in zip(axs.ravel(), stations):
        panel(a, bodies, 0, x + 0.3, [1, 2], (-62, 62), (-82, 42), "x = %d: %s" % (x, lab))
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "sections_cross.png"), dpi=110); plt.close(fig)


if __name__ == "__main__":
    main()
