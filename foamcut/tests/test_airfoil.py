import numpy as np
import pytest

from foamcut import airfoil as A
from foamcut.config import load_config, load_params
from foamcut.parts import wing_panel, htail_panel, fin_panel


@pytest.fixture(scope="module")
def cfg():
    return load_config()


@pytest.fixture(scope="module")
def params():
    return load_params()


def test_matched_cosine_stations(cfg, params):
    w = wing_panel(params, cfg)
    n = cfg["airfoil"]["n_per_surface"]
    assert len(w.sec_a) == len(w.sec_b) == 2 * n - 1
    assert np.allclose(w.foil_a.x, w.foil_b.x)
    assert np.allclose(w.foil_a.x, A.cosine_stations(n))


def test_root_thickened_about_camber_line(cfg):
    rg = A.load("rg15", cfg["airfoil"]["n_per_surface"])
    root = A.thicken(rg, 0.10)
    assert rg.max_thickness() == pytest.approx(0.0893, abs=5e-4)     # stock RG15 8.9 %
    assert root.max_thickness() == pytest.approx(0.10, abs=1e-9)
    assert np.allclose(root.camber, rg.camber)                       # camber line unchanged
    assert np.allclose(root.thickness[1:-1] / rg.thickness[1:-1], 0.10 / rg.max_thickness())


def test_resample_matches_source_coordinates():
    """Resampled RG15 reproduces the original aerosandbox points to < 0.03 mm at 230 mm chord."""
    from foamcut.geometry import point_polyline_distance
    raw = A.raw_coordinates("rg15")
    f = A.load("rg15", 100)
    poly = np.r_[np.c_[f.x, f.yu][::-1], np.c_[f.x, f.yl][1:]]
    d, _ = point_polyline_distance(raw, poly)
    assert d.max() * 230 < 0.03


@pytest.mark.parametrize("which", ["wing_a", "wing_b", "htail_b", "fin_b"])
def test_te_min_thickness(cfg, params, which):
    name, end = which.split("_")
    p = {"wing": wing_panel, "htail": htail_panel, "fin": fin_panel}[name](params, cfg)
    sec = p.sec_a if end == "a" else p.sec_b
    te = np.linalg.norm(sec[0] - sec[-1])
    assert p.te_min - 0.01 <= te <= p.te_min + 0.2     # linear TE opening as in cad/geom.py
    u = np.linspace(sec[:, 0].max() - 20, sec[:, 0].max() - 0.01, 50)
    vu, vl = p.surfaces_at(sec, u)
    assert (vu - vl).min() >= p.te_min - 0.02


def test_wing_laws_match_design_v02(cfg, params):
    """Root face at y=46 (chord from the taper law), twist(y) = 1.5 - 1.5|y|/750 absolute."""
    w = wing_panel(params, cfg)
    assert w.y0 == 46 and w.span == pytest.approx(704)
    assert w.chord_a == pytest.approx(230 - 85 * 46 / 750)
    n = w.n
    for sec, y in ((w.sec_a, w.y0), (w.sec_b, w.y1)):
        le, te = sec[n - 1], 0.5 * (sec[0] + sec[-1])
        ang = np.degrees(np.arctan2(le[1] - te[1], te[0] - le[0]))   # + = nose up
        assert ang == pytest.approx(1.5 - 1.5 * y / 750, abs=0.03)
    assert w.u_frac(w.y0, 0.25) == pytest.approx(w.u_frac(w.y1, 0.25))   # quarter chord unswept


def test_wing_sections_match_cad_geom(cfg, params):
    """cad/geom.py section() points lie on our cut sections (< 0.1 mm)."""
    import sys
    from foamcut.config import PROJECT
    from foamcut.geometry import point_polyline_distance
    from foamcut.parts import wing_laws
    sys.path.insert(0, str(PROJECT / "cad"))
    geom = pytest.importorskip("geom")
    w = wing_panel(params, cfg)
    ch, le, tw, tc = wing_laws(params)
    for y, sec in ((w.y0, w.sec_a), (w.y1, w.sec_b)):
        c = geom.section("rg15", ch(y), tw(y), le(y), 0.0, t=tc(y), n=31)
        d, _ = point_polyline_distance(c, np.r_[sec, sec[:1]])
        assert d.max() < 0.1


def test_dat_roundtrip(tmp_path):
    f = A.load("naca0009", 80)
    A.write_dat(tmp_path / "t.dat", f)
    c = A.read_dat(tmp_path / "t.dat")
    assert len(c) == 2 * 80 - 1
    assert c[0, 0] == pytest.approx(1.0) and c[-1, 0] == pytest.approx(1.0)
    assert c[:, 0].min() == pytest.approx(0.0)
