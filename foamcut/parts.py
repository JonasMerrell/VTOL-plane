"""Part definitions (from design/params.json) -> Cut objects.

Section frame: u = aircraft x (aft of the centreline root LE), v = aircraft z.  A tapered panel is
a ruled surface between its root section (plane a) and tip section (plane b), both closed
polygons with the same point count: [upper TE ... LE ... lower TE] (2n-1 points).

Block frame for panels (core, saddles, hinge cut): TE faces the machine origin,
    X = block.x + aft_margin + (u_te_max - u),   Y = bed_y + bottom + (v - v_min)
so the wire enters from the TE side.  Machine Z (along the wire) = aircraft +y for a
starboard panel with the root at the left tower; port panels put the root at the right tower.
"""
from __future__ import annotations

import numpy as np

from . import airfoil as A
from .gcode import Cut, safe_approach, safe_retract
from .geometry import (densify, kerf_from_speed, lead_in, lead_out, offset_outward, rotate_nose_up,
                       segment_times, vertex_kerfs_closed, vertex_kerfs_open)


# --------------------------------------------------------------------------- panels
class Panel:
    """Ruled panel between stations y0 (plane a, root) and y1 (plane b, tip), absolute aircraft y.

    chord(y), x_le(y), twist(y) are the same laws the CAD model (cad/build_airframe.py) uses;
    sections are rotated nose-up by twist(y) about (x_le + 0.25 c, z = 0)."""

    def __init__(self, name, foil_a: A.Foil, foil_b: A.Foil, y0, y1, chord_fn, xle_fn, twist_fn,
                 cfg, te_min=None, label=""):
        self.name, self.label = name, label or name
        self.cfg = cfg
        self.y0, self.y1 = float(y0), float(y1)
        self.span = self.y1 - self.y0
        self._chord, self._xle, self.twist = chord_fn, xle_fn, twist_fn
        self.chord_a, self.chord_b = chord_fn(y0), chord_fn(y1)
        self.n = len(foil_a.x)
        assert len(foil_b.x) == self.n and np.allclose(foil_a.x, foil_b.x)
        af = cfg["airfoil"]
        self.te_min = af["te_min"] if te_min is None else te_min
        self.sec_a = self._section(foil_a, self.y0, af)
        self.sec_b = self._section(foil_b, self.y1, af)
        self.foil_a, self.foil_b = foil_a, foil_b

    def chord(self, y):
        return self._chord(y)

    def x_le(self, y):
        return self._xle(y)

    def u_frac(self, y, frac):
        return self.x_le(y) + frac * self.chord(y)

    def _section(self, foil, y, af):
        c = self.chord(y)
        up, lo = A.scaled_surfaces(foil, c, self.te_min, af["te_blend_mm"], af["te_mode"])
        poly = np.r_[up[::-1], lo[1:]]
        poly[:, 0] += self.x_le(y)
        return rotate_nose_up(poly, self.twist(y), np.array([self.x_le(y) + 0.25 * c, 0.0]))

    def section(self, y):
        """Section of the ruled surface at absolute station y (what the wire actually cuts)."""
        s = (y - self.y0) / self.span
        return self.sec_a + (self.sec_b - self.sec_a) * s

    def surfaces_at(self, sec, u):
        """(v_upper, v_lower) of a section polygon at chordwise position u."""
        n = self.n
        up = sec[:n][::-1]
        lo = sec[n - 1:]
        vu = np.interp(u, up[:, 0], up[:, 1])
        vl = np.interp(u, lo[:, 0], lo[:, 1])
        return vu, vl

    # block frame ------------------------------------------------------------
    def frame(self, flipped=False):
        cfg = self.cfg
        b = cfg["block"]
        both = np.r_[self.sec_a, self.sec_b]
        u_min, u_max = both[:, 0].min(), both[:, 0].max()
        v_min, v_max = both[:, 1].min(), both[:, 1].max()
        x0 = b["x"] + self._x_shift(u_min, u_max)
        length = b["aft_margin"] + (u_max - u_min) + b["fwd_margin"]
        if not flipped:
            to = lambda P: np.c_[x0 + b["aft_margin"] + (u_max - P[:, 0]),
                                 b["bed_y"] + b["bottom"] + (P[:, 1] - v_min)]
            height = b["bottom"] + (v_max - v_min) + b["top"]
        else:   # upside down in the upper saddle, rotated about the span axis: LE faces origin
            to = lambda P: np.c_[x0 + b["fwd_margin"] + (P[:, 0] - u_min),
                                 b["bed_y"] + b["top"] + (v_max - P[:, 1])]
            height = b["bottom"] + (v_max - v_min) + b["top"]
        blk = {"x0": x0, "x1": x0 + length, "y0": b["bed_y"], "y1": b["bed_y"] + height}
        return to, blk

    def _x_shift(self, u_min, u_max):
        """Move the block away from the origin if extrapolating a strongly tapered/swept panel
        to the tower planes would drive a carriage below its travel minimum (+5 mm)."""
        cfg, b = self.cfg, self.cfg["block"]
        lim = cfg["travel"]["h"][0] + 5.0
        worst = 0.0
        for flip in (False, True):
            f = (lambda u: b["aft_margin"] + (u_max - u)) if not flip else (lambda u: b["fwd_margin"] + (u - u_min))
            Xa, Xb = b["x"] + f(self.sec_a[:, 0]), b["x"] + f(self.sec_b[:, 0])
            for side in ("left", "right"):
                za, zb = self.planes(side)
                S = b["x"] - b["lead_clear"]           # lead-in start (both planes)
                xa = np.r_[Xa, S]; xb = np.r_[Xb, S]
                for z in (0.0, cfg["tower_span"]):
                    s_ = (z - za) / (zb - za)
                    X = min((1 - s_) * pa + s_ * pb for pa in (xa.min(), xa.max()) for pb in (xb.min(), xb.max()))
                    worst = max(worst, lim - X)
        return float(np.ceil(worst)) if worst > 0 else 0.0

    def planes(self, root_side):
        off = self.cfg["panel_offset"] if self.name == "wing" else self.cfg["tail_panel_offset"]
        if off == "center":
            off = 0.5 * (self.cfg["tower_span"] - self.span)
        if off + self.span > self.cfg["tower_span"]:
            raise ValueError(f"{self.name}: panel ({self.span} mm) + offset does not fit tower span")
        return (off, off + self.span) if root_side == "left" else (off + self.span, off)


def _kerf_nominal(cfg):
    return float(kerf_from_speed(np.array([cfg["cut_feed"]]), cfg["kerf"], cfg["cut_feed"], "a")[0])


def _block_z(blk, za, zb):
    blk = dict(blk)
    blk["z0"], blk["z1"] = min(za, zb), max(za, zb)
    return blk


def _closed(P):
    return np.r_[P, P[:1]]


def core_cut(p: Panel, root_side: str, name: str, title: str) -> Cut:
    """Full profile cut: lead-in at TE, around the airfoil, lead-out the same way."""
    cfg = p.cfg
    za, zb = p.planes(root_side)
    to, blk = p.frame()
    Ba, Bb = to(p.sec_a), to(p.sec_b)
    ka, kb = vertex_kerfs_closed(Ba, Bb, za, zb, cfg["tower_span"], cfg)
    for _ in range(4 if cfg["kerf"]["mode"] == "feed" else 1):
        # feed model: kerf depends on the speed along the *offset* (wire) path -> iterate
        Oa, Ob = offset_outward(Ba, 0.5 * ka), offset_outward(Bb, 0.5 * kb)
        ka, kb = vertex_kerfs_closed(Oa, Ob, za, zb, cfg["tower_span"], cfg)
    Oa, Ob = offset_outward(Ba, 0.5 * ka), offset_outward(Bb, 0.5 * kb)
    n = p.n
    if cfg["cut_order"] == "lower_first":
        Oa, Ob = Oa[::-1], Ob[::-1]
    x_start = blk["x0"] - cfg["block"]["lead_clear"]
    Ma, Mb = 0.5 * (Oa[0] + Oa[-1]), 0.5 * (Ob[0] + Ob[-1])
    Sa, Sb = np.array([x_start, Ma[1]]), np.array([x_start, Mb[1]])
    ia, ib = lead_in(Sa, Ma, Sb, Mb)
    oa, ob = lead_out(Ma, Sa, Mb, Sb)
    Pa = np.r_[ia, Oa, oa]
    Pb = np.r_[ib, Ob, ob]
    y_safe = blk["y1"] + 10.0
    dwell = {3: cfg["dwell_te_s"], 3 + n - 1: cfg["dwell_le_s"], 3 + 2 * n - 2: cfg["dwell_te_s"]}
    blk = _block_z(blk, za, zb)
    c_a, c_b = p.chord_a, p.chord_b
    setup = [f"{p.label}: root (plane a) chord {c_a:g} at z={za:g}, tip (plane b) chord {c_b:g} at z={zb:g}",
             "block flat on the bed, TE side facing the machine origin (low X); weight the top",
             f"order: {cfg['cut_order']} (TE -> {'upper' if cfg['cut_order']=='upper_first' else 'lower'} surface -> LE -> other surface -> TE), dwell at TE/LE",
             f"kerf mode {cfg['kerf']['mode']}: root kerf {ka.min():.2f}-{ka.max():.2f}, tip kerf {kb.min():.2f}-{kb.max():.2f} mm",
             "keep the upper and lower offcuts: they are the cradles (saddles) for the next operations"]
    return Cut(name, title, Pa, Pb, za, zb,
               approach=safe_approach(Pa[0], Pb[0], y_safe),
               retract=safe_retract(Pa[-1], Pb[-1], y_safe),
               dwell=dwell, setup=setup,
               targets={"a": [densify(_closed(Ba))], "b": [densify(_closed(Bb))], "kerf_comp": True},
               block=blk, meta={"kerf_a": [float(ka.min()), float(ka.max())],
                                "kerf_b": [float(kb.min()), float(kb.max())]})


def saddle_cut(p: Panel, root_side: str, which: str, name: str) -> Cut:
    """Separate bed: block cut along one surface (+ clearance) then out through the LE side."""
    cfg = p.cfg
    za, zb = p.planes(root_side)
    to, blk = p.frame()
    n = p.n
    clr = cfg["saddle_clearance"]
    Ba, Bb = to(p.sec_a), to(p.sec_b)
    sl = slice(0, n) if which == "upper" else slice(n - 1, 2 * n - 1)
    Ta, Tb = offset_outward(Ba, clr)[sl], offset_outward(Bb, clr)[sl]     # saddle surface
    if which == "lower":
        Ta, Tb = Ta[::-1], Tb[::-1]                                       # TE -> LE
    ka, kb = vertex_kerfs_open(Ta, Tb, za, zb, cfg["tower_span"], cfg)
    for it in range(5 if cfg["kerf"]["mode"] == "feed" else 1):
        Wa = offset_outward(Ba, clr - 0.5 * _expand(ka, n, which))[sl]
        Wb = offset_outward(Bb, clr - 0.5 * _expand(kb, n, which))[sl]
        if which == "lower":
            Wa, Wb = Wa[::-1], Wb[::-1]
        ka, kb = vertex_kerfs_open(Wa, Wb, za, zb, cfg["tower_span"], cfg)
    x_in = blk["x0"] - cfg["block"]["lead_clear"]
    x_out = blk["x1"] + cfg["block"]["lead_clear"]
    ia, ib = lead_in(np.array([x_in, Wa[0, 1]]), Wa[0], np.array([x_in, Wb[0, 1]]), Wb[0])
    oa, ob = lead_out(Wa[-1], np.array([x_out, Wa[-1, 1]]), Wb[-1], np.array([x_out, Wb[-1, 1]]))
    Pa = np.r_[ia, Wa[1:-1], oa]
    Pb = np.r_[ib, Wb[1:-1], ob]
    y_safe = blk["y1"] + 10.0
    keep = "below" if which == "lower" else "above"
    setup = [f"{p.label} {which} saddle (bed): fresh block of the same size and position as the core cut",
             f"keep the piece {keep} the wire; surface = {which} airfoil surface + {clr:g} mm clearance",
             "alternatively just use the offcuts of the core cut (zero clearance)"]
    return Cut(name, f"{p.label} {which} saddle", Pa, Pb, za, zb,
               approach=safe_approach(Pa[0], Pb[0], y_safe),
               retract=safe_retract(Pa[-1], Pb[-1], y_safe), setup=setup,
               dwell={len(Pa) - 3: cfg["dwell_le_s"]},
               targets={"a": [_trim_le(densify(Ta))], "b": [_trim_le(densify(Tb))], "kerf_comp": True},
               block=_block_z(blk, za, zb))


def _trim_le(T, r=2.0):
    """Saddle target without the first/last r mm (TE corner, LE): there the wire enters/leaves
    horizontally, so the saddle ends in a flat shelf / lip by construction."""
    return T[(np.linalg.norm(T - T[-1], axis=1) > r) & (np.linalg.norm(T - T[0], axis=1) > r)]


def _expand(k_open, n, which):
    """Map per-vertex kerf of one surface (TE->LE ordered) onto the full closed polygon."""
    full = np.full(2 * n - 1, float(np.mean(k_open)))
    if which == "upper":
        full[:n] = k_open
    else:
        full[n - 1:] = k_open[::-1]
    return full


def tube_slot_cut(p: Panel, root_side: str, name: str, label: str, x_c: float, z_c: float,
                  d: float, y_in: float, y_out: float, depth_strategy: str = "min",
                  note: str = "", min_skin: float | None = None):
    """U-slot opened from the lower surface for a straight spanwise tube/pin of diameter d whose
    axis is the line (x = x_c, z = z_c) between |y| = y_in and y_out (CAD: horizontal, 0 dihedral).

    The wire spans the whole panel, so the slot always runs the full panel length.  Its depth
    line is tilted: exactly tube-top at y_out and `extra` mm deeper at y_in, so outboard of the
    tube it gets shallower and finally leaves through the lower surface instead of breaking
    through the upper skin.  `extra` is the smallest value that keeps >= min_skin of foam above
    the slot everywhere.  The panel lies upside down in its upper saddle."""
    cfg = p.cfg
    sp = cfg["spar"]
    min_skin = sp["min_skin"] if min_skin is None else min_skin
    za, zb = p.planes(root_side)
    w = d + 2 * sp["clearance"]
    top_req = z_c + d / 2 + sp["clearance"]
    uL, uR = x_c - w / 2, x_c + w / 2
    uu = np.linspace(uL, uR, 25)
    ys = np.linspace(p.y0, p.y1, 141)
    vu_vl = [p.surfaces_at(p.section(y), uu) for y in ys]
    vu_min = np.array([vu.min() for vu, _ in vu_vl])
    vl_max = np.array([vl.max() for _, vl in vu_vl])

    def top(y, extra):
        return top_req + extra * (y_out - y) / (y_out - y_in)

    def skin(extra):
        t = top(ys, extra)
        inside = t > vl_max            # slot actually exists in the foam there
        return np.where(inside, vu_min - t, np.inf)

    extras = np.arange(0.0, 20.0001, 0.05)
    feasible = [e for e in extras if skin(e).min() >= min_skin]
    # "min": shallowest root over-depth (spar: least filler); "max": steepest depth line, so a short
    # slot (pin) runs out through the lower surface as soon as possible
    if feasible:
        extra = feasible[0] if depth_strategy == "min" else feasible[-1]
    else:
        extra = max(extras, key=lambda e: skin(e).min())
    sk = skin(extra)
    gone = ys[top(ys, extra) <= vl_max]
    info = {"label": label, "tube_d": d, "slot_width": round(w, 2), "x": x_c, "z_axis": round(z_c, 2),
            "tube_span_y": [y_in, y_out], "extra_depth_at_y_in": round(float(extra), 2),
            "min_skin": round(float(sk.min()), 2),
            "min_skin_at_y": round(float(ys[np.argmin(sk)]), 1),
            "slot_leaves_lower_surface_at_y": round(float(gone.min()), 1) if len(gone) else None,
            "warnings": []}
    for y in (y_in, y_out):   # axis vs local thickness centre (CAD keeps z constant)
        vu, vl = p.surfaces_at(p.section(y), x_c)
        info[f"axis_minus_thickness_centre_at_y{y:g}"] = round(float(z_c - 0.5 * (vu + vl)), 2)
    if not feasible:
        info["warnings"].append(f"{name}: only {sk.min():.2f} mm foam above the slot (< {min_skin} mm)")
    to, blk = p.frame(flipped=True)
    raw, targets = [], []
    for y, sec in ((p.y0, p.sec_a), (p.y1, p.sec_b)):
        vt = top(y, extra)
        vu, vl = p.surfaces_at(sec, uu)
        v_air = min(vl.min(), vt - 2.0) - sp["air_gap"]
        raw.append((vt, v_air))
        T = []
        vlL, vlR = p.surfaces_at(sec, uL)[1], p.surfaces_at(sec, uR)[1]
        if vt - 1.0 > max(vlL, vlR) + 0.5:   # slot exists in this plane: check its walls + bottom
            T = [to(np.c_[np.full(20, uL), np.linspace(vlL, vt - 1.0, 20)]),
                 to(np.c_[np.linspace(uL + 1.0, uR - 1.0, 20), np.full(20, vt)]),
                 to(np.c_[np.full(20, uR), np.linspace(vt - 1.0, vlR, 20)])]
        targets.append(T)
    rawP = [to(np.array([[uL, va], [uL, vt], [uR, vt], [uR, va]])) for vt, va in raw]
    t = segment_times(rawP[0], rawP[1], za, zb, cfg["tower_span"], cfg["cut_feed"], cfg["max_feed"])
    # kerf per side (left wall, bottom, right wall) from the speed each plane really sees; iterate
    # because the kerf offset itself changes the segment lengths
    def build(kk):
        return [to(np.array([[uL + ka[0] / 2, va], [uL + ka[0] / 2, vt - ka[1] / 2],
                             [uR - ka[2] / 2, vt - ka[1] / 2], [uR - ka[2] / 2, va]]))
                for (vt, va), ka in zip(raw, kk)]
    kk = [[_kerf_nominal(cfg)] * 3] * 2
    for _ in range(3):
        P = build(kk) if _ else rawP
        t = segment_times(P[0], P[1], za, zb, cfg["tower_span"], cfg["cut_feed"], cfg["max_feed"])
        kk = [list(kerf_from_speed(np.linalg.norm(np.diff(R, axis=0), axis=1) / t, cfg["kerf"], cfg["cut_feed"], key))
              for R, key in ((P[0], "a"), (P[1], "b"))]
    P = build(kk)
    k = [[round(float(v), 3) for v in a] for a in kk]
    Pa, Pb = P
    y_safe = blk["y1"] + 10.0
    setup = [f"{p.label}: {label}: slot {w:.1f} mm wide at x={x_c:g} for a {d:g} mm tube/pin, axis z={z_c:.2f} "
             f"(same as CAD), needed |y|={y_in:g}-{y_out:g}",
             "panel UPSIDE DOWN (lower surface up) in its upper saddle, LE towards the origin, same Z position",
             f"a straight wire cannot stop a slot: depth line tilted ({extra:.2f} mm deeper at |y|={y_in:g}, "
             f"tube-top at |y|={y_out:g}); outboard it runs out through the lower surface"
             + (f" at |y|~{info['slot_leaves_lower_surface_at_y']:g}" if info['slot_leaves_lower_surface_at_y'] else ""),
             (note or "glue the tube in with filled epoxy and cap the slot with a foam/balsa strip")
             + f"; min foam left above the slot {info['min_skin']:.2f} mm"]
    blk = _block_z(blk, za, zb)
    return Cut(name, f"{p.label} {label}", Pa, Pb, za, zb,
               approach=safe_approach(Pa[0], Pb[0], y_safe),
               retract=safe_retract(Pa[-1], Pb[-1], y_safe),
               dwell={1: cfg["dwell_te_s"], 2: cfg["dwell_te_s"]}, setup=setup,
               targets={"a": targets[0], "b": targets[1], "kerf_comp": True},
               block=blk, meta={"kerf": k, "slot": info}), info


def hinge_cut(p: Panel, root_side: str, name: str, y0: float, y1: float, chord_frac: float):
    """Vertical through-cut along the aileron hinge line (optional lower bevel wedge)."""
    cfg = p.cfg
    ai = cfg["aileron"]
    za, zb = p.planes(root_side)
    to, blk = p.frame()
    hinge_frac = 1.0 - chord_frac
    # hinge line through the y0 and y1 points; linear planform -> same as the hinge_frac line
    u0, u1 = p.u_frac(y0, hinge_frac), p.u_frac(y1, hinge_frac)
    u_at = lambda y: u0 + (u1 - u0) * (y - y0) / (y1 - y0)
    y_safe = blk["y1"] + 10.0
    paths, targets = [], []
    for y, sec in ((p.y0, p.sec_a), (p.y1, p.sec_b)):
        uh = u_at(y)
        vu, vl = p.surfaces_at(sec, uh)
        v_above = sec[:, 1].max() + 5.0
        v_below = vl - ai["hinge_below"]
        pts = [[uh, v_above], [uh, v_below]]
        if ai["bevel_deg"] > 0:
            H = [uh, vu - ai["hinge_top_skin"]]
            ub = uh + (H[1] - v_below) * np.tan(np.radians(ai["bevel_deg"]))
            pts += [[ub, v_below], H, [ub, v_below], [uh, v_below]]
        pts += [[uh, v_above]]
        paths.append(to(np.array(pts)))
        targets.append([to(np.c_[np.full(30, uh), np.linspace(vl, vu, 30)])])
    Pa, Pb = paths
    setup = [f"{p.label}: aileron hinge line at {hinge_frac*100:g}% chord (aileron y={y0:g}-{y1:g}, {chord_frac*100:g}% chord)",
             "panel back in its LOWER saddle exactly where it was cut (same block frame); wire comes down from above",
             "the wire spans the whole panel, so this separates the full-span TE strip: glue the strip back "
             f"outside y={y0:g}-{y1:g} (add a balsa/ply hinge-line false spar while it is open), skin the wing, "
             "then free the aileron ends with a saw",
             "not kerf-compensated: kerf = hinge gap" + (f"; {ai['bevel_deg']:g} deg lower bevel wedge on the aileron LE" if ai['bevel_deg'] > 0 else "")]
    return Cut(name, f"{p.label} aileron hinge cut", Pa, Pb, za, zb,
               approach=safe_approach(Pa[0], Pb[0], y_safe),
               retract=safe_retract(Pa[-1], Pb[-1], y_safe), setup=setup,
               targets={"a": targets[0], "b": targets[1], "kerf_comp": False},
               block=_block_z(blk, za, zb))


# --------------------------------------------------------------------------- builders
def wing_laws(params):
    """Planform/twist/thickness laws, identical to cad/build_airframe.py."""
    w = params["wing"]
    b2, cr, ct = w["span"] / 2, w["root_chord"], w["tip_chord"]
    chord = lambda y: cr - (cr - ct) * abs(y) / b2
    le_x = lambda y: 0.25 * (cr - chord(y))                       # unswept quarter chord
    twist = lambda y: w["incidence_root_deg"] - w["washout_deg"] * abs(y) / b2
    tc = lambda y: 0.10 - (0.10 - 0.089) * abs(y) / b2
    return chord, le_x, twist, tc


def wing_panel(params, cfg) -> Panel:
    w = params["wing"]
    n = cfg["airfoil"]["n_per_surface"]
    chord, le_x, twist, tc = wing_laws(params)
    y0, y1 = cfg["wing_root_y"], w["span"] / 2
    rg = A.load("rg15", n)
    root, tip = A.thicken(rg, tc(y0)), A.thicken(rg, tc(y1))
    root.name = f"RG15 thickened to {tc(y0)*100:.2f}% (wing root station y={y0:g})"
    tip.name = f"RG15 at {tc(y1)*100:.1f}% (wing tip)"
    tw = twist if cfg["include_incidence"] else (lambda y: twist(y) - twist(y0))
    return Panel("wing", root, tip, y0, y1, chord, le_x, tw, cfg, cfg["airfoil"]["te_min"], "wing half")


def htail_panel(params, cfg) -> Panel:
    h = params["htail"]
    n = cfg["airfoil"]["n_per_surface"]
    f = A.load(h["airfoil"], n)
    b2 = h["span"] / 2
    ch = lambda y: h["root_chord"] - (h["root_chord"] - h["tip_chord"]) * abs(y) / b2
    le = lambda y: 0.25 * (h["root_chord"] - ch(y))                 # as CAD: quarter chord unswept
    return Panel("htail", f, f, 0.0, b2, ch, le, lambda y: 0.0, cfg, cfg["tail_te_min"], "H-tail half")


def fin_panel(params, cfg) -> Panel:
    v = params["vtail"]
    n = cfg["airfoil"]["n_per_surface"]
    f = A.load(v["airfoil"], n)
    H = v["height"]
    ch = lambda h: v["root_chord"] - (v["root_chord"] - v["tip_chord"]) * h / H
    le = lambda h: 0.35 * (v["root_chord"] - ch(h))                 # as CAD: 35 % line unswept
    # CAD lofts the h=0 section 12 mm below the stab top (root buried in the tail mount)
    p = Panel("fin", f, f, 0.0, H, ch, le, lambda h: 0.0, cfg, cfg["tail_te_min"], "fin")
    emb = cfg["fin_root_embed"]
    if emb:
        p.y0, p.span = -emb, H + emb        # same two sections, ruled over the CAD length
    return p


def cad_axis_z(params, wing, x):
    """Root mid-thickness at x exactly as cad/build_airframe.py computes it (its 31-point
    cad/geom.py section, rounded to 0.01); falls back to our own root section."""
    try:
        import sys
        from .config import PROJECT
        sys.path.insert(0, str(PROJECT / "cad"))
        import geom  # noqa: E402  (read-only use of the CAD helper)
        ch, le, tw, tc = wing_laws(params)
        y = wing.y0
        sec = geom.section("rg15", ch(y), tw(y), le(y), 0.0, t=tc(y), n=31)
        up, lo = sec[:31], sec[30:]
        zu = np.interp(x, up[::-1, 0], up[::-1, 1])
        zl = np.interp(x, lo[:, 0], lo[:, 1])
        return round(float((zu + zl) / 2), 2)
    except Exception:
        return float(np.mean(wing.surfaces_at(wing.sec_a, x)))


def build_all(params, cfg):
    """Return (cuts, panels, info)."""
    cuts, info = [], {"warnings": []}
    wing = wing_panel(params, cfg)
    ail = params["wing"]["aileron"]
    sp = cfg["spar"]
    # tube axes exactly as CAD: z = thickness centre of the root section at the tube x
    z_spar = cad_axis_z(params, wing, sp["x"]) + sp["z_offset"]
    z_pin = cad_axis_z(params, wing, sp["pin_x"])
    slots = [("spar_main", f"main spar sleeve slot ({sp['main_d']:g} mm sleeve)", sp["x"], z_spar, sp["main_d"],
              wing.y0, sp["main_y_end"], "min",
              f"bond the {sp['main_d']:g}x{sp['main_tube_d']:g} sleeve into this slot with filled epoxy and cap the slot "
              f"with a foam/balsa strip; the {sp['main_tube_d']:g}x10 main tube is NOT glued into the panel - "
              "the panels slide onto it. Outboard of y=450 the (empty) slot runs out shallow with ~0.9 mm "
              "cover at the tip: the 25 mm glass strip over the slots goes from y=360 to the tip", sp["main_min_skin"]),
             ("spar_outer", "outer spar slot", sp["x"], z_spar, sp["outer_d"], sp["outer_y"][0], sp["outer_y"][1],
              "min", "glue the 10x8 outer tube in with filled epoxy, cap the slot with a foam/balsa strip, and lay "
              "a 25 mm wide glass strip over the slot from y=360 to the tip (only ~0.85-0.9 mm foam cover) before skinning", sp["outer_min_skin"]),
             ("pin", "locating-pin slot", sp["pin_x"], z_pin, sp["pin_d"], wing.y0, sp["pin_y_end"], "max",
              "glue the 4 mm pin in with filled epoxy and cap the slot with a foam/balsa strip", None),
             # wire tunnels of cad/harness.py: cut as slots from below like the tube slots, then capped with a foam strip
             ("tunnel_front", "front wire tunnel (8 mm): ESC power, ESC signal, tilt servo, airspeed", 44.0, 2.0, 8.0,
              wing.y0, 432.0, "min", "pull a draw string through, then cap the slot with a foam strip before skinning; "
              "it carries the nacelle harness to y = 270 and the airspeed cable to y = 430 on the starboard panel", None),
             ("tunnel_rear", "rear wire tunnel (6 mm): aileron servo lead", 82.0, 3.0, 6.0, wing.y0, 351.0, "min",
              "pull a draw string through, then cap the slot with a foam strip before skinning", None)]
    # starboard (right) half: +y = machine +Z -> root at the left tower; port mirrored
    for side, root_side in (("R", "left"), ("L", "right")):
        tag = f"wing_{side}"
        cuts.append(core_cut(wing, root_side, f"{tag}_core", f"{'right' if side=='R' else 'left'} wing panel core"))
        for which in ("lower", "upper"):
            cuts.append(saddle_cut(wing, root_side, which, f"{tag}_saddle_{which}"))
        if sp["enabled"]:
            for key, label, x, z, d, ya, yb, *strat in slots:
                c, si = tube_slot_cut(wing, root_side, f"{tag}_{key}_slot", label, x, z, d, ya, yb, *strat)
                cuts.append(c)
                info[f"{tag}_{key}_slot"] = si
                info["warnings"] += si["warnings"]
        cuts.append(hinge_cut(wing, root_side, f"{tag}_aileron_hinge", ail["y_start"], ail["y_end"], ail["chord_frac"]))
    ht = htail_panel(params, cfg)
    cuts.append(core_cut(ht, "left", "htail_core", "H-tail half panel (cut 2x; NACA0009 is symmetric, flip for the other side)"))
    for which in ("lower", "upper"):
        cuts.append(saddle_cut(ht, "left", which, f"htail_saddle_{which}"))
    fin = fin_panel(params, cfg)
    cuts.append(core_cut(fin, "left", "fin_core", "fin (vertical tail, on top of the stab), root at the left tower"))
    for which in ("lower", "upper"):
        cuts.append(saddle_cut(fin, "left", which, f"fin_saddle_{which}"))
    info["wing"] = {"root_y": wing.y0, "tip_y": wing.y1, "panel_length": wing.span,
                    "root_chord": round(wing.chord_a, 3), "tip_chord": wing.chord_b,
                    "twist_root_deg": round(wing.twist(wing.y0), 4), "twist_tip_deg": round(wing.twist(wing.y1), 4),
                    "dihedral_deg": params["wing"]["dihedral_deg"], "spar_axis_z": round(z_spar, 3),
                    "pin_axis_z": round(z_pin, 3),
                    "note": "0 deg dihedral: root faces cut square (block end), no bevel; sections cut at their "
                            "absolute twist relative to the saddle / block bottom (= aircraft horizontal)"}
    if params["wing"]["dihedral_deg"]:
        info["warnings"].append("params say dihedral != 0 but the panels are cut for a straight spar (no root bevel)")
    return cuts, {"wing": wing, "htail": ht, "fin": fin}, info
