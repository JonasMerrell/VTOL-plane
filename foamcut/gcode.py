"""Cut description + 4-axis G-code writer.

A Cut is defined in the *block frame* (machine X horizontal, machine Y vertical) at two
planes along the wire: plane a (z = za, the panel root) and plane b (z = zb, the panel tip),
z measured from the left tower along the wire.  Matched point i of both planes is joined by
the straight wire; the writer extrapolates that line to the tower planes z = 0 (X/Y axes)
and z = tower_span (U/V axes).

Feed strategy
-------------
Each segment gets one duration t = max(L_fast_panel / cut_feed, L_fast_tower / max_feed)
where L_fast_panel is the longer of the two panel-plane segment lengths.  Both towers
therefore start and finish each segment together (synchronised wire) and the foam on the
long side is cut at cut_feed while the short side goes proportionally slower.
  feed_mode "g93": inverse-time, F = 1/t per line (firmware-independent semantics).
  feed_mode "g94": units/min with F scaled per segment to sqrt(dX^2+dY^2+dU^2+dV^2)/t, which
                   is how GRBL-family firmware interprets F for a 4-axis move.
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field

import numpy as np

from .geometry import segment_times, to_towers


@dataclass
class Cut:
    name: str
    title: str
    Pa: np.ndarray                 # hot path, plane a (root), (K, 2) block-frame X, Y
    Pb: np.ndarray                 # hot path, plane b (tip)
    za: float
    zb: float
    approach: list = field(default_factory=list)   # cold moves before: list of (pa, pb)
    retract: list = field(default_factory=list)    # cold moves after
    dwell: dict = field(default_factory=dict)      # hot-path index -> seconds
    setup: list = field(default_factory=list)      # human instructions (header comments)
    targets: dict = field(default_factory=dict)    # {"a": [poly...], "b": [...], "kerf_comp": bool}
    block: dict = field(default_factory=dict)
    meta: dict = field(default_factory=dict)
    two_axis: bool = False


def _fmt(v, dec):
    s = f"{v:.{dec}f}"
    return "0" if float(s) == 0 else s.rstrip("0").rstrip(".") if "." in s else s


def safe_approach(pa, pb, y_safe):
    """Cold moves from home (0,0): up, across above the block, down to the start point."""
    return [(np.array([0.0, y_safe]), np.array([0.0, y_safe])),
            (np.array([pa[0], y_safe]), np.array([pb[0], y_safe])),
            (np.array(pa), np.array(pb))]


def safe_retract(pa, pb, y_safe):
    return [(np.array([pa[0], y_safe]), np.array([pb[0], y_safe])),
            (np.array([0.0, y_safe]), np.array([0.0, y_safe])),
            (np.array([0.0, 0.0]), np.array([0.0, 0.0]))]


def write_gcode(cut: Cut, cfg: dict) -> tuple[str, dict]:
    W = cfg["tower_span"]
    dec = cfg["decimals"]
    ax = cfg["axes"]
    f = lambda v: _fmt(v, dec)
    L, R = to_towers(cut.Pa, cut.Pb, cut.za, cut.zb, W)
    # time each segment from the *rounded* tower coordinates the machine will really execute
    L, R = np.round(L, dec), np.round(R, dec)
    if cut.two_axis:
        Qa = Qb = L
    else:
        Qa, Qb = L + (R - L) * (cut.za / W), L + (R - L) * (cut.zb / W)
    t = segment_times(Qa, Qb, cut.za, cut.zb, W, cfg["cut_feed"], cfg["max_feed"])

    def word(p, q):
        return f"{ax[0]}{f(p[0])} {ax[1]}{f(p[1])} {ax[2]}{f(q[0])} {ax[3]}{f(q[1])}"

    def tower_pts(pa, pb):
        l, r = to_towers(np.array([pa]), np.array([pb]), cut.za, cut.zb, W)
        return l[0], r[0]

    meta = {"name": cut.name, "za": cut.za, "zb": cut.zb, "tower_span": W, "axes": "".join(ax),
            "feed_mode": cfg["feed_mode"], "cut_feed": cfg["cut_feed"], "max_feed": cfg["max_feed"],
            "kerf": cfg["kerf"], "two_axis": cut.two_axis, "travel": cfg["travel"],
            "heat_on": cfg["heat_on"].split()[0], "heat_off": cfg["heat_off"].split()[0]}
    out = [f"; foamcut: {cut.name} -- {cut.title}",
           f"; FOAMCUT_META {json.dumps(meta, separators=(',', ':'))}",
           f"; axes {ax[0]}{ax[1]} = left tower (h, v), {ax[2]}{ax[3]} = right tower (h, v); "
           f"tower span {W:g} mm; plane a (root) at z={cut.za:g}, plane b (tip) at z={cut.zb:g} from left tower"]
    if cut.block:
        b = cut.block
        out.append(f"; block: X {b['x0']:.1f}..{b['x1']:.1f}  Y {b['y0']:.1f}..{b['y1']:.1f}  "
                   f"Z {b['z0']:.1f}..{b['z1']:.1f} (mm, Z from left tower)  "
                   f"= {b['x1']-b['x0']:.0f} x {b['y1']-b['y0']:.0f} x {b['z1']-b['z0']:.0f}")
    out += [f"; {s}" for s in cut.setup]
    fm = cfg["feed_mode"]
    out.append(f"; feed: {'G93 inverse time (F = 1/minutes per line)' if fm == 'g93' else 'G94, F scaled per line to the 4-axis vector length'}"
               f"; foam speed {cfg['cut_feed']:g} mm/min on the faster panel end")
    out += ["G21", "G90", "G94", cfg["heat_off"]]
    for pa, pb in cut.approach:
        l, r = tower_pts(pa, pb)
        out.append(f"G1 {word(l, r)} F{cfg['travel_feed']:g}")
    out.append(cfg["heat_on"].format(power=cfg["wire_power"]))
    out.append(cfg["dwell_cmd"].format(s=cfg["preheat_s"]))
    if fm == "g93":
        out.append("G93")
    # rounded positions define the actual motion: recompute lengths from them for G94 F
    Lr = np.round(L, dec)
    Rr = np.round(R, dec)
    tmax_l = tmax_r = 0.0
    for i in range(1, len(L)):
        ti = t[i - 1]
        if fm == "g93":
            F = 1.0 / ti
        else:
            d4 = np.sqrt(np.sum((Lr[i] - Lr[i - 1]) ** 2) + np.sum((Rr[i] - Rr[i - 1]) ** 2))
            F = max(d4 / ti, 1e-3)
        out.append(f"G1 {word(L[i], R[i])} F{F:.6g}")
        tmax_l = max(tmax_l, np.linalg.norm(L[i] - L[i - 1]) / ti)
        tmax_r = max(tmax_r, np.linalg.norm(R[i] - R[i - 1]) / ti)
        if i in cut.dwell and cut.dwell[i] > 0:
            out.append(cfg["dwell_cmd"].format(s=cut.dwell[i]))
    if fm == "g93":
        out.append("G94")
    out.append(cfg["heat_off"])
    for pa, pb in cut.retract:
        l, r = tower_pts(pa, pb)
        out.append(f"G1 {word(l, r)} F{cfg['travel_feed']:g}")
    out.append("M2")
    stats = {"cut_time_min": float(t.sum() + sum(v for v in cut.dwell.values()) / 60.0),
             "max_tower_speed": float(max(tmax_l, tmax_r)), "n_moves": len(L) - 1}
    return "\n".join(out) + "\n", stats


def sidecar(cut: Cut) -> dict:
    """Verification targets for the simulator (block frame, per plane)."""
    return {"name": cut.name, "za": cut.za, "zb": cut.zb,
            "kerf_comp": cut.targets.get("kerf_comp", True),
            "a": [np.asarray(p).round(4).tolist() for p in cut.targets.get("a", [])],
            "b": [np.asarray(p).round(4).tolist() for p in cut.targets.get("b", [])],
            "block": cut.block, "meta": cut.meta}
