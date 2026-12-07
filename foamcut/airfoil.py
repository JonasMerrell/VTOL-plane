"""Airfoil handling: load, resample to matched cosine stations, thicken about the camber
line, enforce a minimum trailing-edge thickness, write Selig .dat files.

A resampled foil is (x, yu, yl): n chordwise stations x in [0, 1] with cosine spacing,
x[0] = 0 (LE, yu[0] == yl[0]) and x[-1] = 1 (TE).  Root and tip foils resampled with the
same n share identical x stations, so point i of the root and point i of the tip lie at the
same chord fraction and the wire stays synchronised along the whole contour.
"""
from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline


@dataclass
class Foil:
    x: np.ndarray   # chord fraction stations, LE -> TE
    yu: np.ndarray  # upper surface / chord
    yl: np.ndarray  # lower surface / chord
    name: str = ""

    @property
    def thickness(self):
        return self.yu - self.yl

    @property
    def camber(self):
        return 0.5 * (self.yu + self.yl)

    def max_thickness(self) -> float:
        return float(self.thickness.max())


def cosine_stations(n: int) -> np.ndarray:
    return 0.5 * (1.0 - np.cos(np.linspace(0.0, np.pi, n)))


def raw_coordinates(name: str) -> np.ndarray:
    import aerosandbox as asb
    c = np.asarray(asb.Airfoil(name).coordinates, dtype=float)
    if c is None or len(c) < 10:
        raise ValueError(f"no coordinates for {name}")
    return c


def resample(coords: np.ndarray, n: int, name: str = "") -> Foil:
    """Resample Selig-ordered coordinates (TE upper -> LE -> TE lower) to n cosine stations
    per surface using a cubic spline on cumulative chord length."""
    c = np.asarray(coords, float)
    keep = np.r_[True, np.linalg.norm(np.diff(c, axis=0), axis=1) > 1e-12]
    c = c[keep]
    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(c, axis=0), axis=1))]
    sx, sy = CubicSpline(s, c[:, 0]), CubicSpline(s, c[:, 1])
    ss = np.linspace(0, s[-1], 40001)
    xs, ys = sx(ss), sy(ss)
    i_le = int(np.argmin(xs))
    x_le, y_le = xs[i_le], ys[i_le]
    x_te = 0.5 * (xs[0] + xs[-1])
    chord = x_te - x_le
    xs = (xs - x_le) / chord
    ys = (ys - y_le) / chord
    up_x, up_y = xs[: i_le + 1][::-1], ys[: i_le + 1][::-1]   # LE -> TE
    lo_x, lo_y = xs[i_le:], ys[i_le:]
    x = cosine_stations(n)
    yu = _interp_monotone(x, up_x, up_y)
    yl = _interp_monotone(x, lo_x, lo_y)
    yu[0] = yl[0] = 0.0
    return Foil(x, yu, yl, name)


def _interp_monotone(x, xp, yp):
    # surfaces are monotone in x apart from spline wiggle at the very LE: enforce
    xp = np.maximum.accumulate(xp)
    xp, idx = np.unique(xp, return_index=True)
    return np.interp(x, xp, yp[idx])


def load(name: str, n: int) -> Foil:
    return resample(raw_coordinates(name), n, name)


def thicken(f: Foil, t_target: float) -> Foil:
    """Scale the thickness distribution about the camber line so max t/c == t_target."""
    k = t_target / f.max_thickness()
    c, t = f.camber, f.thickness * k
    return Foil(f.x.copy(), c + 0.5 * t, c - 0.5 * t, f"{f.name} t={t_target:.3f}")


def scaled_surfaces(f: Foil, chord: float, te_min: float = 0.8, te_blend: float = 25.0,
                    te_mode: str = "blend"):
    """Scale to chord (mm, LE at origin, chord along +x) and thicken the TE region so the TE
    is at least te_min mm thick (added symmetrically about the camber line, blended linearly
    over the last te_blend mm).  Returns (upper, lower) arrays of shape (n, 2), LE -> TE."""
    x = f.x * chord
    c = f.camber * chord
    t = f.thickness * chord
    if te_mode == "linear":           # cad/geom.py: th += te/2 * x  ->  t += te_min * x / c
        t = t + te_min * x / chord
    else:
        need = max(0.0, te_min - t[-1])
        blend = min(te_blend, 0.5 * chord)
        ramp = np.clip((x - (chord - blend)) / blend, 0.0, 1.0)
        t = t + need * ramp
        tail = x > chord - blend
        t[tail] = np.maximum(t[tail], te_min)
    up = np.c_[x, c + 0.5 * t]
    lo = np.c_[x, c - 0.5 * t]
    up[0, 1] = lo[0, 1] = c[0]
    return up, lo


def write_dat(path: Path, f: Foil, title: str | None = None) -> None:
    """Selig format: TE upper -> LE -> TE lower, unit chord."""
    pts = np.r_[np.c_[f.x, f.yu][::-1], np.c_[f.x, f.yl][1:]]
    lines = [title or f.name] + [f"{px: .6f} {py: .6f}" for px, py in pts]
    Path(path).write_text("\n".join(lines) + "\n")


def read_dat(path: Path) -> np.ndarray:
    rows = []
    for ln in Path(path).read_text().splitlines()[1:]:
        p = ln.split()
        if len(p) == 2:
            rows.append([float(p[0]), float(p[1])])
    return np.array(rows)


def te_fixed_foil(f: Foil, chord: float, te_min: float, te_blend: float, te_mode: str = "blend") -> Foil:
    """Unit-chord Foil including the TE thickening a cut at `chord` will have (for .dat export)."""
    up, lo = scaled_surfaces(f, chord, te_min, te_blend, te_mode)
    return Foil(f.x.copy(), up[:, 1] / chord, lo[:, 1] / chord, f.name)
