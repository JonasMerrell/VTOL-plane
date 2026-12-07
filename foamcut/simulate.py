"""G-code simulator / verifier for the 4-axis hot-wire files.

Parses the G-code (G90 absolute, G93/G94, G1, G4, heat on/off), rebuilds both tower paths,
re-projects the straight wire onto the panel's root/tip planes and checks:
  * axis travel limits, carriage speeds <= max_feed, foam speed at the panel ends,
  * the cut surface (wire path minus the local kerf/2, from the kerf model evaluated at the
    speed the G-code really produces) reproduces the target section: error < tol (0.2 mm).

Usage:  python3 -m foamcut.simulate foamcut/gcode/*.gcode [--no-plots] [--tol 0.2]
Each .gcode needs its .target.json sidecar (written by build.py) for the section check.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
from pathlib import Path

import numpy as np

from .geometry import kerf_from_speed, point_polyline_distance

HERE = Path(__file__).resolve().parent
TOKEN = re.compile(r"([A-Za-z])\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)")


def parse(text: str, axes: str | None = None):
    meta = {}
    for ln in text.splitlines():
        if ln.startswith("; FOAMCUT_META"):
            meta = json.loads(ln.split("FOAMCUT_META", 1)[1])
            break
    axes = list(axes or meta.get("axes", "XYUV"))
    heat_on = meta.get("heat_on", "M3").upper()
    heat_off = meta.get("heat_off", "M5").upper()
    pos = np.zeros(4)
    mode, feed, hot = "g94", None, False
    moves, dwell_total = [], 0.0
    for raw in text.splitlines():
        ln = re.sub(r"\(.*?\)", "", raw.split(";", 1)[0]).strip().upper()
        if not ln:
            continue
        words = TOKEN.findall(ln)
        codes = [f"{l}{int(float(v))}" for l, v in words if l in "GM"]
        if heat_on in codes:
            hot = True
        if heat_off in codes:
            hot = False
        if "G91" in codes:
            raise ValueError("relative mode (G91) not supported")
        if "G93" in codes:
            mode = "g93"
        if "G94" in codes:
            mode = "g94"
        vals = {l: float(v) for l, v in words if l not in "GM"}
        if "G4" in codes:
            dwell_total += vals.get("P", vals.get("S", 0.0))
            continue
        if "F" in vals:
            feed = vals["F"]
        target = pos.copy()
        moved = False
        for i, a in enumerate(axes):
            if a in vals:
                target[i] = vals[a]
                moved = True
        if not moved or not ({"G1", "G0"} & set(codes) or not codes):
            continue
        d4 = float(np.linalg.norm(target - pos))
        if mode == "g93":
            if "F" not in vals:
                raise ValueError(f"G93 move without F: {raw}")
            dt = 1.0 / vals["F"]
        else:
            if not feed:
                raise ValueError(f"no feed rate before: {raw}")
            dt = d4 / feed
        moves.append({"a": pos.copy(), "b": target.copy(), "dt": max(dt, 1e-12), "hot": hot, "mode": mode})
        pos = target
    return meta, moves, dwell_total


def towers(moves):
    pts = np.array([moves[0]["a"]] + [m["b"] for m in moves])
    return pts[:, :2], pts[:, 2:]


def _vertex_values(k, moving):
    """Per-vertex kerf = mean of the adjacent moving segments (stationary ones ignored)."""
    n = len(k) + 1
    out = np.empty(n)
    for i in range(n):
        adj = [k[j] for j in (i - 1, i) if 0 <= j < len(k) and moving[j]]
        out[i] = np.mean(adj) if adj else (k[min(i, len(k) - 1)])
    return out


def verify(gcode_path: Path, tol: float = 0.2, plot_dir: Path | None = None, axes: str | None = None):
    text = Path(gcode_path).read_text()
    meta, moves, dwell = parse(text, axes)
    W = meta["tower_span"]
    res = {"file": Path(gcode_path).name, "ok": True, "problems": []}
    # travel limits
    L, R = towers(moves)
    tr = meta["travel"]
    allp = np.r_[L, R]
    lo = allp.min(axis=0)
    hi = allp.max(axis=0)
    res["extent"] = {"h": [round(float(lo[0]), 2), round(float(hi[0]), 2)],
                     "v": [round(float(lo[1]), 2), round(float(hi[1]), 2)]}
    for k, i in (("h", 0), ("v", 1)):
        if lo[i] < tr[k][0] - 1e-6 or hi[i] > tr[k][1] + 1e-6:
            res["problems"].append(f"travel {k} {lo[i]:.1f}..{hi[i]:.1f} outside {tr[k]}")
    # speeds
    vL = np.array([np.linalg.norm(m["b"][:2] - m["a"][:2]) / m["dt"] for m in moves])
    vR = np.array([np.linalg.norm(m["b"][2:] - m["a"][2:]) / m["dt"] for m in moves])
    res["max_tower_speed"] = round(float(max(vL.max(), vR.max())), 1)
    if res["max_tower_speed"] > meta["max_feed"] * 1.001:
        res["problems"].append(f"tower speed {res['max_tower_speed']} > max_feed {meta['max_feed']}")
    hot = [m for m in moves if m["hot"]]
    res["cut_time_min"] = round(sum(m["dt"] for m in hot) + dwell / 60.0, 2)
    # reconstruct the wire at the panel planes
    za, zb = meta["za"], meta["zb"]
    def plane(z):
        P = [hot[0]["a"]] + [m["b"] for m in hot]
        P = np.array(P)
        return P[:, :2] + (P[:, 2:] - P[:, :2]) * (z / W)
    Pa, Pb = plane(za), plane(zb)
    dt = np.array([m["dt"] for m in hot])
    va = np.linalg.norm(np.diff(Pa, axis=0), axis=1) / dt
    vb = np.linalg.norm(np.diff(Pb, axis=0), axis=1) / dt
    res["max_foam_speed"] = round(float(max(va.max(), vb.max())), 1)
    if res["max_foam_speed"] > meta["cut_feed"] * 1.01:
        res["problems"].append(f"foam speed {res['max_foam_speed']} > cut_feed {meta['cut_feed']}")
    # section check
    side = Path(str(gcode_path).replace(".gcode", ".target.json"))
    tgt = json.loads(side.read_text()) if side.exists() else None
    errs = {}
    if tgt:
        for key, P, v in (("a", Pa, va), ("b", Pb, vb)):
            k = kerf_from_speed(v, meta["kerf"], meta["cut_feed"], key)
            moving = np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-9
            kv = _vertex_values(k, moving)
            e_all = []
            for T in tgt[key]:
                T = np.asarray(T)
                d, j, s = point_polyline_distance(T, P, return_s=True)
                exp = 0.5 * (kv[j] + (kv[j + 1] - kv[j]) * s) if tgt["kerf_comp"] else 0.0
                e_all.append(np.abs(d - exp))
            if e_all:
                errs[key] = float(np.max(np.concatenate(e_all)))
        res["section_error_mm"] = {("root" if k == "a" else "tip"): round(v, 4) for k, v in errs.items()}
        if errs and max(errs.values()) > tol:
            res["problems"].append(f"section error {max(errs.values()):.3f} mm > {tol}")
    else:
        res["problems"].append("no .target.json sidecar: section check skipped")
    res["ok"] = not res["problems"]
    if plot_dir:
        plot(Path(gcode_path).stem, meta, moves, Pa, Pb, tgt, Path(plot_dir), res)
    return res


def plot(name, meta, moves, Pa, Pb, tgt, out: Path, res):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out.mkdir(parents=True, exist_ok=True)
    W = meta["tower_span"]
    L, R = towers(moves)
    hot = np.array([m["hot"] for m in moves])
    fig = plt.figure(figsize=(14, 9))
    gs = fig.add_gridspec(2, 2, height_ratios=[1, 1.3])
    ax1 = fig.add_subplot(gs[0, 0])
    ax1.plot(L[:, 0], L[:, 1], color="#c0392b", lw=0.8, label=f"left tower ({meta['axes'][:2]})")
    ax1.plot(R[:, 0], R[:, 1], color="#2c6fbb", lw=0.8, label=f"right tower ({meta['axes'][2:]})")
    ax1.plot(L[0, 0], L[0, 1], "ko", ms=3)
    ax1.set_aspect("equal"); ax1.grid(alpha=0.3); ax1.legend(fontsize=7, loc="upper right")
    ax1.set_title("tower paths (incl. cold moves)", fontsize=9)
    ax2 = fig.add_subplot(gs[0, 1])
    ax2.plot(Pa[:, 0], Pa[:, 1], color="#c0392b", lw=0.8, label="wire @ root plane")
    ax2.plot(Pb[:, 0], Pb[:, 1], color="#2c6fbb", lw=0.8, label="wire @ tip plane")
    if tgt:
        for i, T in enumerate(tgt["a"]):
            T = np.asarray(T); ax2.plot(T[:, 0], T[:, 1], "k-", lw=0.5, label="target" if i == 0 else None)
        for T in tgt["b"]:
            T = np.asarray(T); ax2.plot(T[:, 0], T[:, 1], "k--", lw=0.5)
        b = tgt.get("block") or {}
        if b:
            ax2.add_patch(plt.Rectangle((b["x0"], b["y0"]), b["x1"] - b["x0"], b["y1"] - b["y0"],
                                        fill=False, ec="0.6", lw=0.6, ls=":"))
    ax2.set_aspect("equal"); ax2.grid(alpha=0.3); ax2.legend(fontsize=7, loc="upper right")
    se = res.get("section_error_mm", {})
    ax2.set_title(f"panel planes; section error {se}", fontsize=8)
    ax3 = fig.add_subplot(gs[1, :], projection="3d")
    za, zb = meta["za"], meta["zb"]
    if abs(zb - za) < 1e-9:
        zb = za + ((tgt or {}).get("block", {}).get("z1", za + 100) - za)
    Z = np.c_[np.full(len(Pa), za), np.full(len(Pb), zb)].T
    X = np.c_[Pa[:, 0], Pb[:, 0]].T
    Y = np.c_[Pa[:, 1], Pb[:, 1]].T
    ax3.plot_surface(Z, X, Y, color="#e8a33d", alpha=0.85, linewidth=0, shade=True)
    ax3.plot(np.zeros(len(L)), L[:, 0], L[:, 1], color="#c0392b", lw=0.6)
    ax3.plot(np.full(len(R), W), R[:, 0], R[:, 1], color="#2c6fbb", lw=0.6)
    ax3.set_xlabel("Z along wire"); ax3.set_ylabel("X"); ax3.set_zlabel("Y")
    xr = np.ptp(np.r_[L[:, 0], R[:, 0]]) or 1
    yr = np.ptp(np.r_[L[:, 1], R[:, 1]]) or 1
    ax3.set_box_aspect((W, max(xr, 0.35 * W), max(yr, 0.15 * W)), zoom=1.25)
    ax3.view_init(elev=22, azim=-60)
    ax3.set_title("reconstructed cut surface between the panel planes (+ tower paths; proportions exaggerated)", fontsize=9)
    fig.suptitle(f"{name}   {'OK' if res['ok'] else 'PROBLEMS: ' + '; '.join(res['problems'])}", fontsize=10)
    fig.tight_layout()
    fig.savefig(out / f"{name}.png", dpi=110)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+")
    ap.add_argument("--tol", type=float, default=0.2)
    ap.add_argument("--no-plots", action="store_true")
    ap.add_argument("--axes", help="override axis letters, e.g. XYZA")
    ap.add_argument("--out", default=str(HERE / "previews"))
    a = ap.parse_args(argv)
    bad = 0
    for f in a.files:
        r = verify(Path(f), a.tol, None if a.no_plots else Path(a.out), a.axes)
        bad += not r["ok"]
        print(f"{'OK ' if r['ok'] else 'BAD'} {r['file']:32s} t={r['cut_time_min']:6.1f} min  "
              f"vmax tower={r['max_tower_speed']:7.1f} foam={r['max_foam_speed']:6.1f}  "
              f"err={r.get('section_error_mm')}  {'; '.join(r['problems'])}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
