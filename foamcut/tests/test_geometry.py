import numpy as np
import pytest

from foamcut.config import load_config
from foamcut.geometry import (kerf_from_speed, lead_in, offset_outward, point_polyline_distance,
                              project, segment_times, to_towers)


def test_offset_square_both_orientations():
    sq = np.array([[0, 0], [10, 0], [10, 10], [0, 10]], float)
    for P in (sq, sq[::-1]):
        O = offset_outward(P, 0.6)
        assert O[:, 0].min() == pytest.approx(-0.6) and O[:, 1].max() == pytest.approx(10.6)


def test_offset_circle_distance():
    t = np.linspace(0, 2 * np.pi, 400, endpoint=False)
    C = np.c_[20 * np.cos(t), 20 * np.sin(t)]
    O = offset_outward(C, 0.6)
    assert np.allclose(np.linalg.norm(O, axis=1), 20.6, atol=1e-3)


def test_projection_is_a_straight_wire():
    Pa = np.array([[10.0, 5.0], [20.0, 7.0]])
    Pb = np.array([[30.0, 9.0], [35.0, 6.0]])
    L, R = to_towers(Pa, Pb, 50, 800, 850)
    # back-projecting the tower points onto the panel planes recovers the sections
    assert np.allclose(L + (R - L) * 50 / 850, Pa)
    assert np.allclose(L + (R - L) * 800 / 850, Pb)
    assert np.allclose(project(Pa, Pb, 50, 800, 425), 0.5 * (L + R))


def test_segment_times_synchronised_and_capped():
    Pa = np.array([[0, 0], [100, 0], [100, 50]], float)
    Pb = np.array([[0, 0], [60, 0], [60, 30]], float)
    t = segment_times(Pa, Pb, 50, 800, 850, 200, 1200)
    la = np.linalg.norm(np.diff(Pa, axis=0), axis=1)
    assert np.allclose(la / t, 200)              # the longer (root) side runs at cut_feed
    t2 = segment_times(Pa, Pb, 50, 800, 850, 200, 150)   # tower cap below cut feed
    L, R = to_towers(Pa, Pb, 50, 800, 850)
    assert (np.linalg.norm(np.diff(L, axis=0), axis=1) / t2).max() <= 150 + 1e-9


def test_kerf_feed_model_slower_burns_wider():
    cfg = load_config(overrides={"kerf": {"mode": "feed"}})
    k = kerf_from_speed(np.array([200.0, 120.0, 60.0]), cfg["kerf"], 200.0, "b")
    assert k[0] == pytest.approx(cfg["kerf"]["kerf_ref"]) and k[0] < k[1] < k[2]
    cfg = load_config(overrides={"kerf": {"mode": "per_side", "kerf_root": 1.1, "kerf_tip": 1.5}})
    assert kerf_from_speed(np.ones(2), cfg["kerf"], 200, "a")[0] == 1.1
    assert kerf_from_speed(np.ones(2), cfg["kerf"], 200, "b")[0] == 1.5


def test_lead_in_equal_final_segment():
    a, b = lead_in(np.array([0.0, 0]), np.array([10.0, 0]), np.array([0.0, 0]), np.array([70.0, 0]))
    assert np.allclose(a[1], a[0])                       # short side waits outside
    assert np.linalg.norm(a[2] - a[1]) == pytest.approx(np.linalg.norm(b[2] - b[1]))


def test_point_polyline_distance():
    d, j = point_polyline_distance(np.array([[5.0, 2.0]]), np.array([[0.0, 0], [10, 0], [10, 10]]))
    assert d[0] == pytest.approx(2.0) and j[0] == 0
