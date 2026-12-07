"""Fuselage pod: profile from the CAD stations + the 2-axis hot-wire cut set.

Shape source: cad/fuselage_sections.json (read only) -- stations (x, width, height, z-centre),
superellipse cross-sections |y/(w/2)|^n + |(z-zc)/(h/2)|^n = 1, n = 2.6.  Between stations the
size is interpolated with a monotone cubic (PCHIP), which follows the CAD loft without overshoot.

Cut sequence per pod segment (all 2-axis: X/Y == U/V, wire across the block):
  1  <seg>_side       outer side profile (x-z), block upright, wire along aircraft y
  2  <seg>_plan       outer plan profile (x-y), block on its side in the side-cut offcuts
  3  <seg>_pocket     inner pocket, plan view, SAME setup as 2 (wire along aircraft z).  The wire
                      goes through roof and floor, so it frees a full-height plug ...
  4  <seg>_plug_floor ... the plug is cut (side view) at the floor line and
  5  <seg>_plug_roof  ... at the roof line; floor and roof slices are glued back -> hollow pod
  6  <seg>_hatch_split horizontal split at z = hatch_z (side view) -> lid + tub
then sand the box-like core to the superellipse.

Why not a pocket "from the open split face": a straight wire always passes through the part in its
own direction, so a blind pocket (walls on 5 sides) is impossible with any split.  With the
horizontal split the wire would cut the two side walls (wire along y) or the floor (wire along z);
with a vertical centreline split it would cut the outer side wall (wire along y) or roof+floor (wire
along z).  The plug method (3-5) is the cuttable version: the plan cut gives vertical inner side
walls, the two re-glued slices give roof and floor, and the hatch split (6) then opens it.  The
pocket is the largest box with its corners on the CAD inner surface (superellipse inset by `wall`):
half-width r*(w/2-wall), half-height r*(h/2-wall), r = 0.5^(1/n).  If the pod is split in x the
pocket simply runs out through the open split face (no entry slit); otherwise the wire enters
through a slit in the aft end wall on the centreline (where the boom goes anyway).
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from scipy.interpolate import PchipInterpolator

from .config import PROJECT
from .gcode import Cut, safe_approach, safe_retract
from .geometry import densify, kerf_from_speed, offset_outward, segment_times, vertex_kerfs_closed

CAD_SECTIONS = PROJECT / "cad" / "fuselage_sections.json"
POCKET_X = (-326.0, 380.0)      # CAD cavity loft extent (cad/build_airframe.py)


def load_sections(path: Path = CAD_SECTIONS):
    """Return (stations x,w,h,zc), per-station exponent n, wall (mm or None)."""
    d = json.loads(Path(path).read_text())
    if "stations_x_w_h_zc_n" in d:
        a = np.array(d["stations_x_w_h_zc_n"], float)
        st, n = a[:, :4], a[:, 4]
    else:
        st = np.array(d["stations_x_w_h_zc"], float)
        n = np.full(len(st), float(d.get("shape", "n=2.6").split("n=")[-1]))
    return st, n, d.get("wall_mm")


class Pod:
    def __init__(self, path: Path = CAD_SECTIONS):
        self.st, self.n_st, self.wall = load_sections(path)
        x = self.st[:, 0]
        self.x0, self.x1 = float(x[0]), float(x[-1])
        self._w, self._h, self._zc = (PchipInterpolator(x, self.st[:, i]) for i in (1, 2, 3))
        self._n = PchipInterpolator(x, self.n_st)

    def n(self, x):
        return self._n(np.clip(x, self.x0, self.x1))

    def w(self, x):
        return self._w(np.clip(x, self.x0, self.x1))

    def h(self, x):
        return self._h(np.clip(x, self.x0, self.x1))

    def zc(self, x):
        return self._zc(np.clip(x, self.x0, self.x1))

    def profile(self, x):
        """(z_top, z_bottom, half_width) at stations x."""
        x = np.asarray(x, float)
        return self.zc(x) + self.h(x) / 2, self.zc(x) - self.h(x) / 2, self.w(x) / 2

    def pocket(self, x, wall, width_frac=None):
        """Inner box (half-width, z_roof, z_floor) with its corners on the CAD cavity (outer
        superellipse with w-2*wall, h-2*wall, same n).  width_frac = box half-width / cavity
        half-width; None -> equal fractions r = 0.5^(1/n) (largest square-ish box)."""
        n = self.n(x)
        a = np.maximum(self.w(x) / 2 - wall, 0)
        b = np.maximum(self.h(x) / 2 - wall, 0)
        rw = 0.5 ** (1.0 / n) if width_frac is None else np.full_like(n, width_frac)
        hw = rw * a
        hh = b * (1 - rw ** n) ** (1 / n)
        return hw, self.zc(x) + hh, self.zc(x) - hh


def profile(x, fus=None, shape=None):
    """Back-compatible helper: (z_top, z_bottom, half_width) from the CAD stations."""
    return Pod().profile(x)


def export_json(path: Path, fus: dict, shape=None):
    pod = Pod()
    x = np.arange(pod.x0, pod.x1 + 1e-9, 5.0)
    zt, zb, hw = pod.profile(x)
    doc = {
        "_doc": "Fuselage pod outer profile used by the hot-wire cuts, sampled from cad/fuselage_sections.json "
                "(PCHIP between the CAD stations, also for the exponent n). Aircraft frame, mm: +x aft from wing root LE, "
                "+z up. Section = superellipse |y/hw|^n + |(z-zc)/hh|^n = 1, hw = half_width, hh = (z_top - z_bottom)/2.",
        "source": str(CAD_SECTIONS.relative_to(PROJECT)), "interpolation": "PCHIP",
        "cross_section": {"type": "superellipse", "exponent": "per station (key n)", "wall_mm": pod.wall},
        "stations": [{"x": round(float(a), 3), "z_top": round(float(b), 3), "z_bottom": round(float(c), 3),
                      "half_width": round(float(d), 3), "n": round(float(e), 3)}
                     for a, b, c, d, e in zip(x, zt, zb, hw, pod.n(x))],
    }
    Path(path).write_text(json.dumps(doc, indent=1) + "\n")
    return doc


# ------------------------------------------------------------------------- cut helpers
def _stations(xa, xb, n=121):
    t = np.linspace(0, 1, n)
    return xa + (xb - xa) * t


def segments(cfg, pod: Pod):
    fc, b = cfg["fuselage"], cfg["block"]
    sp = fc["split_x"]
    if sp == "auto":
        need = b["x"] + b["aft_margin"] + (pod.x1 - pod.x0) + b["fwd_margin"] + b["lead_clear"] + 5
        sp = [] if need <= cfg["travel"]["h"][1] else list(fc["auto_split_at"])
    xs = [pod.x0] + sorted(float(v) for v in sp) + [pod.x1]
    return list(zip(xs[:-1], xs[1:]))


def _frame(cfg, xa, vmin):
    b = cfg["block"]
    x0 = b["x"]
    return lambda P: np.c_[x0 + b["aft_margin"] + (P[:, 0] - xa), b["bed_y"] + b["side_margin"] + (P[:, 1] - vmin)]


def _closed_cut(name, title, B, cfg, za, blk, setup, entry="front"):
    """Closed outline B (block frame, closing edge = front face) cut with kerf outward."""
    ka, _ = vertex_kerfs_closed(B, B, za, za, cfg["tower_span"], cfg)
    O = offset_outward(B, 0.5 * ka)
    M = 0.5 * (O[0] + O[-1])
    S = np.array([blk["x0"] - cfg["block"]["lead_clear"], M[1]])
    P = np.r_[[S, M], O, [M, S]]
    y_safe = blk["y1"] + 10
    return Cut(name, title, P, P.copy(), za, za, approach=safe_approach(P[0], P[0], y_safe),
               retract=safe_retract(P[-1], P[-1], y_safe), dwell={2: cfg["dwell_le_s"]}, setup=setup,
               two_axis=True, targets={"a": [densify(np.r_[B, B[:1]])], "b": [densify(np.r_[B, B[:1]])],
                                       "kerf_comp": True}, block=blk)


def _drop_near(T, pts, r=1.5):
    d = np.min(np.linalg.norm(T[:, None, :] - pts[None], axis=2), axis=1)
    return T[d > r]


def _kerf2(cfg):
    return float(kerf_from_speed(np.array([cfg["cut_feed"]]), cfg["kerf"], cfg["cut_feed"], "a")[0])


def _line_cut(name, title, L, cfg, za, blk, setup, offset, kerf_comp):
    """Open polyline L (block frame, increasing X) cut through, wire shifted vertically by offset."""
    W = L + np.array([0.0, offset])
    c = cfg["block"]["lead_clear"]
    P = np.r_[[[blk["x0"] - c, W[0, 1]]], W, [[blk["x1"] + c, W[-1, 1]]]]
    y_safe = blk["y1"] + 10
    return Cut(name, title, P, P.copy(), za, za, approach=safe_approach(P[0], P[0], y_safe),
               retract=safe_retract(P[-1], P[-1], y_safe), setup=setup, two_axis=True,
               targets={"a": [densify(L)], "b": [densify(L)], "kerf_comp": kerf_comp}, block=blk)


def fuselage_cuts(params, cfg, shape=None, info=None):
    pod = Pod()
    fc = cfg["fuselage"]
    b = cfg["block"]
    sm = b["side_margin"]
    wall = fc["wall"] if fc["wall"] is not None else (pod.wall or 5.0)
    bay = fc["battery_bay"]
    width_frac = None
    if fc["pocket_width"] == "battery":
        # box just wide enough for the battery (+ clearance) over the bay; corners stay on the cavity
        xb_ = np.linspace(bay["x"][0], bay["x"][1], 60)
        width_frac = min(1.0, float((bay["w"] / 2 + bay["clearance"]) / (pod.w(xb_) / 2 - wall).min()))
    elif fc["pocket_width"] is not None:
        width_frac = float(fc["pocket_width"])
    za = cfg["panel_offset"]
    segs = segments(cfg, pod)
    cuts = []
    k = _kerf2(cfg)
    rep = {"segments": [list(s) for s in segs], "pocket": {}, "warnings": []}
    for si, (xa, xb) in enumerate(segs):
        tag = "fuselage" if len(segs) == 1 else f"fuselage_{['nose', 'aft'][si] if len(segs) == 2 else si}"
        x = _stations(xa, xb)
        zt, zb, hw = pod.profile(x)
        L = xb - xa
        across_side = 2 * hw.max() + 2 * sm
        across_plan = zt.max() - zb.min() + 2 * sm
        x0 = b["x"]
        blk_x1 = x0 + b["aft_margin"] + L + b["fwd_margin"]
        if blk_x1 + b["lead_clear"] > cfg["travel"]["h"][1]:
            rep["warnings"].append(f"{tag}: block needs X up to {blk_x1 + b['lead_clear']:.0f} mm > travel; set fuselage.split_x")
        seg_txt = f"x {xa:g}..{xb:g}" + ("" if len(segs) == 1 else " (pod split in x: cut each segment, glue at the bulkhead)")
        # 1 side --------------------------------------------------------------
        to_s = _frame(cfg, xa, zb.min())
        blk_s = {"x0": x0, "x1": blk_x1, "y0": b["bed_y"], "y1": b["bed_y"] + across_plan, "z0": za, "z1": za + across_side}
        B = to_s(np.r_[np.c_[x, zt], np.c_[x, zb][::-1]])
        cuts.append(_closed_cut(f"{tag}_side", f"pod {seg_txt}: outer side profile", B, cfg, za, blk_s,
                                [f"pod {seg_txt} cut 1: SIDE profile (x-z). Block upright, nose/front end towards the origin,",
                                 "aircraft z = machine Y, block width across the wire. Keep the top/bottom offcuts as cradles."]))
        # 2 plan --------------------------------------------------------------
        to_p = _frame(cfg, xa, -hw.max())
        blk_p = {"x0": x0, "x1": blk_x1, "y0": b["bed_y"], "y1": b["bed_y"] + across_side, "z0": za, "z1": za + across_plan}
        B = to_p(np.r_[np.c_[x, hw], np.c_[x, -hw][::-1]])
        cuts.append(_closed_cut(f"{tag}_plan", f"pod {seg_txt}: outer plan profile", B, cfg, za, blk_p,
                                [f"pod {seg_txt} cut 2: PLAN profile (x-y). Tape the side offcuts back on, lay the block on",
                                 "its flat side face (aircraft y = machine Y), same X position."]))
        if not fc["pocket"]:
            continue
        # 3 pocket (plan setup) ----------------------------------------------
        open_front, open_aft = xa > pod.x0 + 1e-6, xb < pod.x1 - 1e-6
        if open_front and open_aft:
            raise ValueError("pocket cut for a segment open at both ends is not implemented")
        pa = xa if open_front else max(xa, POCKET_X[0])
        pb = xb if open_aft else min(xb, POCKET_X[1])
        xp = _stations(pa, pb, 101)
        php, zr, zf = pod.pocket(xp, wall, width_frac)
        if bay:
            # the box corner sits on the cavity; drop the floor to the battery bottom over the bay
            # (+-20 mm) -- the floor slice is still >= wall thick at the plug edges, checked below
            in_bay = (xp >= bay["x"][0] - 20) & (xp <= bay["x"][1] + 20)
            zf = np.where(in_bay, np.minimum(zf, bay["z"][0] - bay["floor_clearance"]), zf)
            n_ = pod.n(xp)
            z_out = pod.zc(xp) - pod.h(xp) / 2 * np.clip(1 - (php / (pod.w(xp) / 2)) ** n_, 0, 1) ** (1 / n_)
            rep["min_floor_slice_at_plug_edge"] = round(float((zf - z_out).min()), 2)
            if (zf - z_out).min() < wall - 0.5:
                rep["warnings"].append(f"{tag}: floor slice only {(zf - z_out).min():.1f} mm at the plug edge")
        upper = to_p(np.c_[xp, php])
        lower = to_p(np.c_[xp, -php])
        c = b["lead_clear"]
        h = k / 2
        if open_aft:          # enter/leave through the open aft split face
            Wu, Wl = upper - [0, h], lower + [0, h]
            Wu[0, 0] += h; Wl[0, 0] += h
            P = np.r_[[[blk_x1 + c, Wu[-1, 1]]], Wu[::-1], Wl, [[blk_x1 + c, Wl[-1, 1]]]]
            T = [_drop_near(densify(np.r_[upper[::-1], lower]), np.r_[upper[:1], lower[:1]])]
            how = "wire enters and leaves through the open aft split face"
        elif open_front:
            Wu, Wl = upper - [0, h], lower + [0, h]
            Wu[-1, 0] -= h; Wl[-1, 0] -= h
            P = np.r_[[[x0 - c, Wu[0, 1]]], Wu, Wl[::-1], [[x0 - c, Wl[0, 1]]]]
            T = [_drop_near(densify(np.r_[upper, lower[::-1]]), np.r_[upper[-1:], lower[-1:]])]
            how = "wire enters and leaves through the open front split face"
        else:                 # closed pod: slit through the aft end wall on the centreline
            poly = np.r_[upper, lower[::-1]]
            O = offset_outward(poly, -h)
            i_aft = len(xp) - 1
            Mo = 0.5 * (O[i_aft] + O[i_aft + 1])
            loop = np.r_[O[i_aft + 1:], O[:i_aft + 1]]
            S = np.array([blk_x1 + c, Mo[1]])
            P = np.r_[[S, Mo], loop, [Mo, S]]
            T = densify(np.r_[poly, poly[:1]])
            # the round wire cannot reach into the (void-)convex corners, and the entry slit crosses
            # the aft wall: leave those spots out of the section check
            corners = poly[[0, i_aft, i_aft + 1, -1]]
            dc = np.min(np.linalg.norm(T[:, None, :] - corners[None], axis=2), axis=1)
            T = [T[(dc > 1.5) & ~((np.abs(T[:, 1] - Mo[1]) < 2.0) & (T[:, 0] > upper[-1, 0] - 1.0))]]
            how = "wire enters through a slit in the aft end wall on the centreline (glue it shut / boom goes there)"
        y_safe = blk_p["y1"] + 10
        cuts.append(Cut(f"{tag}_pocket", f"pod {seg_txt}: inner pocket (plan view)", P, P.copy(), za, za,
                        approach=safe_approach(P[0], P[0], y_safe), retract=safe_retract(P[-1], P[-1], y_safe),
                        setup=[f"pod {seg_txt} cut 3: inner POCKET, same setup as cut 2 (block still in its plan offcuts).",
                               f"{how}; frees a full-height plug {2*php.max():.0f} mm wide (walls >= {wall:g} mm at the box corners)."],
                        two_axis=True, targets={"a": T, "b": T, "kerf_comp": True}, block=blk_p))
        # 4/5 plug slices (side setup, plug alone) ------------------------------
        blk_plug = {"x0": x0 + b["aft_margin"] + (pa - xa), "x1": x0 + b["aft_margin"] + (pb - xa),
                    "y0": blk_s["y0"], "y1": blk_s["y1"], "z0": za, "z1": za + 2 * php.max()}
        for which, zl, off in (("floor", zf, +h), ("roof", zr, -h)):
            Lp = to_s(np.c_[xp, zl])
            cuts.append(_line_cut(f"{tag}_plug_{which}", f"pod {seg_txt}: plug {which} slice", Lp, cfg, za, blk_plug,
                                  [f"pod {seg_txt} cut {4 if which == 'floor' else 5}: put the PLUG upright in the side-cut "
                                   "cradle at its original X position (aircraft z = machine Y).",
                                   f"keeps the {which} slice ({'below' if which == 'floor' else 'above'} the wire); glue it back "
                                   "into the pod, discard the middle of the plug."], off, True))
        # 6 hatch split (side setup) ---------------------------------------------
        hs = sorted(fc["hatches"], key=lambda h_: h_["x"][0])
        kx = [xa] + [v for h_ in hs for v in h_["x"]] + [xb]
        kz = [hs[0]["z"]] + [h_["z"] for h_ in hs for _ in (0, 1)] + [hs[-1]["z"]]
        xs_ = np.array([v for v in kx if xa <= v <= xb])
        Ls = to_s(np.c_[xs_, np.interp(xs_, kx, kz)])
        txt = ", ".join(f"{h_['name']} x {h_['x'][0]:g}..{h_['x'][1]:g} at z={h_['z']:g}" for h_ in hs)
        cuts.append(_line_cut(f"{tag}_hatch_split", f"pod {seg_txt}: lid split line ({txt})", Ls, cfg, za, blk_s,
                              [f"pod {seg_txt} cut 6: after the roof/floor slices are glued back, put the pod upright in the",
                               f"side cradle and cut the lid line: {txt}, straight ramps between.",
                               f"Kerf {k:.1f} mm is lost at the joint. Saw the hatch ends free across the lid, glue the rest",
                               "of the lid back; the hatches sit on lips/shims."],
                              0.0, False))
        rep["pocket"][tag] = {"x": [round(pa, 1), round(pb, 1)], "max_inner_width": round(float(2 * php.max()), 1),
                              "max_inner_height": round(float((zr - zf).max()), 1)}
    xb_ = np.linspace(bay["x"][0], bay["x"][1], 60)
    php, zr, zf = pod.pocket(xb_, wall, width_frac)
    zf = np.minimum(zf, bay["z"][0] - bay["floor_clearance"])
    m_w = float((2 * php - bay["w"]).min()) / 2      # per side
    m_floor = float((bay["z"][0] - zf).min())
    m_roof = float((zr - bay["z"][1]).min())
    rep["wall"] = wall
    rep["pocket_width_frac"] = None if width_frac is None else round(width_frac, 4)
    rep["battery_bay"] = {"box_w_x_z": [bay["w"], bay["x"], bay["z"]],
                          "margins_mm": {"width": round(m_w, 2), "floor": round(m_floor, 2), "roof": round(m_roof, 2)},
                          "pocket_at_bay_w_floor_roof": [round(float(2 * php.min()), 1), round(float(zf.max()), 1),
                                                         round(float(zr.min()), 1)]}
    if min(m_w, m_floor, m_roof) < -0.05:
        rep["warnings"].append(f"battery {bay['w']} wide at z {bay['z']} does not fit the wire pocket: margins "
                               f"w {m_w:.2f} / floor {m_floor:.2f} / roof {m_roof:.2f} mm")
    if info is not None:
        info["fuselage"] = rep
        info["warnings"] += rep["warnings"]
    return cuts
