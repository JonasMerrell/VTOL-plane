"""2D/3D helpers: rotation, kerf offsets, ruled-surface projection, segment timing, kerf model."""
from __future__ import annotations

import numpy as np


def rotate_nose_up(p: np.ndarray, deg: float, pivot) -> np.ndarray:
    """Rotate section points (u aft, v up) nose-up by deg about pivot."""
    a = np.radians(deg)
    q = np.asarray(p, float) - pivot
    ca, sa = np.cos(a), np.sin(a)
    return np.c_[q[:, 0] * ca + q[:, 1] * sa, -q[:, 0] * sa + q[:, 1] * ca] + pivot


def signed_area(P: np.ndarray) -> float:
    x, y = P[:, 0], P[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def _unit(v):
    n = np.linalg.norm(v, axis=-1, keepdims=True)
    return v / np.where(n < 1e-15, 1.0, n)


def offset_polyline(P: np.ndarray, d, closed: bool, side: str = "left",
                    max_miter: float = 4.0) -> np.ndarray:
    """Offset a polyline by d (scalar or per-vertex) with miter joins, keeping the point count.

    side="left": offset to the left of the travel direction (outward for a clockwise polygon,
    inward for CCW).  For closed polygons use offset_outward().
    """
    P = np.asarray(P, float)
    d = np.broadcast_to(np.asarray(d, float), (len(P),))
    if closed:
        e_in = _unit(P - np.roll(P, 1, axis=0))
        e_out = _unit(np.roll(P, -1, axis=0) - P)
    else:
        e = _unit(np.diff(P, axis=0))
        e_in = np.r_[e[:1], e]
        e_out = np.r_[e, e[-1:]]
    # left normal of direction (dx, dy) is (-dy, dx)
    n_in = np.c_[-e_in[:, 1], e_in[:, 0]]
    n_out = np.c_[-e_out[:, 1], e_out[:, 0]]
    bis = _unit(n_in + n_out)
    cos_half = np.clip(np.sum(bis * n_in, axis=1), 1.0 / max_miter, 1.0)
    sgn = 1.0 if side == "left" else -1.0
    return P + sgn * bis * (d / cos_half)[:, None]


def offset_outward(P: np.ndarray, d) -> np.ndarray:
    """Offset a closed polygon outward by d (scalar or per-vertex), any orientation."""
    side = "right" if signed_area(P) > 0 else "left"   # CCW -> outward is to the right
    return offset_polyline(P, d, closed=True, side=side)


def project(Pa: np.ndarray, Pb: np.ndarray, za: float, zb: float, z: float) -> np.ndarray:
    """Point on the straight wire through Pa (plane z=za) and Pb (plane z=zb) at plane z."""
    s = (z - za) / (zb - za)
    return Pa + (Pb - Pa) * s


def to_towers(Pa, Pb, za, zb, span):
    if abs(zb - za) < 1e-9:          # 2-axis cut: identical sections
        return np.array(Pa, float), np.array(Pa, float)
    return project(Pa, Pb, za, zb, 0.0), project(Pa, Pb, za, zb, span)


def segment_times(Pa, Pb, za, zb, span, cut_feed, max_feed):
    """Time (min) per segment so the faster PANEL end moves at cut_feed, slowed down further
    if either tower carriage would exceed max_feed.  Both ends always share the same time ->
    synchronised wire."""
    L, R = to_towers(Pa, Pb, za, zb, span)
    la = np.linalg.norm(np.diff(Pa, axis=0), axis=1)
    lb = np.linalg.norm(np.diff(Pb, axis=0), axis=1)
    lL = np.linalg.norm(np.diff(L, axis=0), axis=1)
    lR = np.linalg.norm(np.diff(R, axis=0), axis=1)
    t = np.maximum(np.maximum(la, lb) / cut_feed, np.maximum(lL, lR) / max_feed)
    return np.maximum(t, 1e-9)


def kerf_from_speed(v, kcfg: dict, cut_feed: float, which: str):
    """Total kerf width at a panel plane.  which: 'a' (root plane) or 'b' (tip plane)."""
    mode = kcfg["mode"]
    v = np.asarray(v, float)
    if mode == "fixed":
        return np.full_like(v, kcfg["kerf"])
    if mode == "per_side":
        return np.full_like(v, kcfg["kerf_root"] if which == "a" else kcfg["kerf_tip"])
    v_ref = kcfg.get("v_ref") or cut_feed
    vv = np.maximum(v, 0.05 * v_ref)
    k = kcfg["wire_d"] + (kcfg["kerf_ref"] - kcfg["wire_d"]) * (v_ref / vv) ** kcfg["exponent"]
    return np.clip(k, kcfg["kerf_min"], kcfg["kerf_max"])


def vertex_kerfs_closed(Pa, Pb, za, zb, span, cfg):
    """Per-vertex kerf for two matched closed polygons cut as one loop (feed model aware)."""
    Ca, Cb = np.r_[Pa, Pa[:1]], np.r_[Pb, Pb[:1]]
    t = segment_times(Ca, Cb, za, zb, span, cfg["cut_feed"], cfg["max_feed"])
    va = np.linalg.norm(np.diff(Ca, axis=0), axis=1) / t
    vb = np.linalg.norm(np.diff(Cb, axis=0), axis=1) / t
    ka = kerf_from_speed(va, cfg["kerf"], cfg["cut_feed"], "a")
    kb = kerf_from_speed(vb, cfg["kerf"], cfg["cut_feed"], "b")
    # vertex i sits between segment i-1 and segment i
    return 0.5 * (ka + np.roll(ka, 1)), 0.5 * (kb + np.roll(kb, 1))


def vertex_kerfs_open(Pa, Pb, za, zb, span, cfg):
    t = segment_times(Pa, Pb, za, zb, span, cfg["cut_feed"], cfg["max_feed"])
    va = np.linalg.norm(np.diff(Pa, axis=0), axis=1) / t
    vb = np.linalg.norm(np.diff(Pb, axis=0), axis=1) / t
    ka = kerf_from_speed(va, cfg["kerf"], cfg["cut_feed"], "a")
    kb = kerf_from_speed(vb, cfg["kerf"], cfg["cut_feed"], "b")
    f = lambda k: np.r_[k[0], 0.5 * (k[1:] + k[:-1]), k[-1]]
    return f(ka), f(kb)


def point_polyline_distance(pts: np.ndarray, poly: np.ndarray, return_s: bool = False):
    """Distance from each point to a polyline; also returns index of the nearest segment."""
    A = poly[:-1][None, :, :]
    B = poly[1:][None, :, :]
    P = pts[:, None, :]
    AB = B - A
    L2 = np.maximum(np.sum(AB * AB, axis=2), 1e-18)
    s = np.clip(np.sum((P - A) * AB, axis=2) / L2, 0.0, 1.0)
    D = np.linalg.norm(P - (A + s[..., None] * AB), axis=2)
    j = np.argmin(D, axis=1)
    r = np.arange(len(pts))
    if return_s:
        return D[r, j], j, s[r, j]
    return D[r, j], j


def densify(poly: np.ndarray, step: float = 0.5) -> np.ndarray:
    out = [poly[:1]]
    for a, b in zip(poly[:-1], poly[1:]):
        n = max(1, int(np.ceil(np.linalg.norm(b - a) / step)))
        s = np.linspace(0, 1, n + 1)[1:, None]
        out.append(a + (b - a) * s)
    return np.vstack(out)


def lead_in(Sa, Ma, Sb, Mb):
    """Lead-in from outside points S to entry points M on both planes such that the final
    approach to M is cut at the same speed on both ends: the end with the longer lead moves
    first on its own (the other waits in the air outside the block)."""
    la, lb = np.linalg.norm(Ma - Sa), np.linalg.norm(Mb - Sb)
    c = min(la, lb)
    mid = lambda S, M, l: S + (M - S) * (1 - c / l) if l > 1e-9 else S
    return np.array([Sa, mid(Sa, Ma, la), Ma]), np.array([Sb, mid(Sb, Mb, lb), Mb])


def lead_out(Ma, Sa, Mb, Sb):
    """Mirror of lead_in: both ends leave together, the longer one finishes alone."""
    a, b = lead_in(Sa, Ma, Sb, Mb)
    return a[::-1], b[::-1]
