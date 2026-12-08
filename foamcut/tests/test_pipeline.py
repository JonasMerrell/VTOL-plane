"""End-to-end: generate every file, parse it back with the simulator, check sections/limits."""
import json

import numpy as np
import pytest

from foamcut.build import run
from foamcut.config import load_config, load_params
from foamcut.simulate import parse, verify

EXPECTED = {f"wing_{s}_{k}" for s in "RL" for k in
            ("core", "saddle_lower", "saddle_upper", "spar_main_slot", "spar_outer_slot", "pin_slot", "tunnel_front_slot",
             "tunnel_rear_slot",
             "aileron_hinge")} | \
           {"htail_core", "htail_saddle_lower", "htail_saddle_upper", "fin_core", "fin_saddle_lower",
            "fin_saddle_upper"} | \
           {f"fuselage_ring_{t}" for t in ("00a", "00b", "01", "02", "03", "04", "05", "06", "07", "08", "09", "10", "11a", "11b",
                                           "12a", "12b", "13a", "13b", "14a", "14b", "15")} | \
           {f"fuselage_ring_{t}_lid" for t in ("02", "03", "04", "05", "08", "09", "10", "11a", "11b")}


@pytest.fixture(scope="module")
def default_run(tmp_path_factory):
    out = tmp_path_factory.mktemp("default")
    return out, run(load_config(), out, plots=False, verbose=False)


def test_all_files_generated_and_verified(default_run):
    out, rep = default_run
    assert set(rep["files"]) == EXPECTED
    for name, r in rep["files"].items():
        assert r["ok"], (name, r["problems"])
        assert max(r["section_error_mm"].values()) < 0.2
        assert (out / "gcode" / f"{name}.gcode").exists()
    for f in ("wing_root_y46_rg15.dat", "wing_tip_rg15.dat", "tail_naca0009.dat"):
        assert (out / "airfoils" / f).exists()
    assert (out / "fuselage_profiles.json").exists()


def test_g93_every_cut_line_has_F(default_run):
    out, _ = default_run
    lines = (out / "gcode" / "wing_R_core.gcode").read_text().splitlines()
    i0, i1 = lines.index("G93"), lines.index("G94", lines.index("G93"))
    moves = [l for l in lines[i0 + 1:i1] if l.startswith("G1")]
    assert moves and all(" F" in l for l in moves)


def test_wing_core_is_synchronised(default_run):
    out, _ = default_run
    meta, moves, _ = parse((out / "gcode" / "wing_R_core.gcode").read_text())
    hot = [m for m in moves if m["hot"]]
    W = meta["tower_span"]
    for z in (meta["za"], meta["zb"]):
        v = [np.linalg.norm((m["b"][:2] + (m["b"][2:] - m["b"][:2]) * z / W)
                            - (m["a"][:2] + (m["a"][2:] - m["a"][:2]) * z / W)) / m["dt"] for m in hot]
        assert max(v) <= meta["cut_feed"] * 1.001
    # at every segment one of the panel ends runs at the cut feed (unless a tower is capped)
    va = np.array([np.linalg.norm(np.diff([m["a"][:2] + (m["a"][2:] - m["a"][:2]) * meta["za"] / W,
                                           m["b"][:2] + (m["b"][2:] - m["b"][:2]) * meta["za"] / W], axis=0)) / m["dt"] for m in hot])
    vb = np.array([np.linalg.norm(np.diff([m["a"][:2] + (m["a"][2:] - m["a"][:2]) * meta["zb"] / W,
                                           m["b"][:2] + (m["b"][2:] - m["b"][:2]) * meta["zb"] / W], axis=0)) / m["dt"] for m in hot])
    fast = np.maximum(va, vb)
    assert np.median(fast) == pytest.approx(meta["cut_feed"], rel=0.01)


def test_left_and_right_wing_are_mirrored(default_run):
    out, _ = default_run
    mR, _, _ = parse((out / "gcode" / "wing_R_core.gcode").read_text())
    mL, _, _ = parse((out / "gcode" / "wing_L_core.gcode").read_text())
    assert mR["za"] < mR["zb"] and mL["za"] > mL["zb"]          # root at left / right tower


def test_verifier_catches_wrong_kerf(default_run, tmp_path):
    """The section check is not vacuous: claim a different kerf in the metadata -> fail."""
    out, _ = default_run
    txt = (out / "gcode" / "htail_core.gcode").read_text().replace('"kerf":1,', '"kerf":2.0,').replace('"kerf":1.0', '"kerf":2.0')
    (tmp_path / "x.gcode").write_text(txt)
    (tmp_path / "x.target.json").write_text((out / "gcode" / "htail_core.target.json").read_text())
    r = verify(tmp_path / "x.gcode")
    assert not r["ok"] and max(r["section_error_mm"].values()) > 0.3


def test_alternative_machine_xyza_g94_feed_kerf(tmp_path):
    cfg = load_config(overrides={"axes": ["X", "Y", "Z", "A"], "feed_mode": "g94",
                                 "kerf": {"mode": "feed"}, "tower_span": 800.0, "panel_offset": 25.0})
    rep = run(cfg, tmp_path, plots=False, verbose=False)
    bad = {k: v["problems"] for k, v in rep["files"].items() if not v["ok"]}
    assert not bad
    txt = (tmp_path / "gcode" / "wing_R_core.gcode").read_text()
    assert "G93" not in txt and " Z" in txt and " A" in txt and " U" not in txt
    # slower tip side gets the wider kerf
    meta = json.loads((tmp_path / "gcode" / "wing_R_core.target.json").read_text())["meta"]
    assert meta["kerf_b"][1] > meta["kerf_a"][1] + 0.3 and meta["kerf_b"][0] >= meta["kerf_a"][0]


def test_panel_must_fit_between_towers():
    from foamcut.parts import build_all
    cfg = load_config(overrides={"tower_span": 740.0})
    with pytest.raises(ValueError):
        build_all(load_params(), cfg)


def test_tube_slots(default_run):
    _, rep = default_run
    info = rep["info"]
    main, outer, pin = (info[f"wing_R_{k}_slot"] for k in ("spar_main", "spar_outer", "pin"))
    assert main["min_skin"] >= 0.9 and main["tube_d"] == 14.0   # 14x12 sleeve slot, no breakthrough
    assert main["tube_span_y"] == [46.0, 450.0] and outer["tube_span_y"] == [360.0, 700.0]
    assert main["z_axis"] == outer["z_axis"] == pytest.approx(info["wing"]["spar_axis_z"], abs=0.01)
    assert info["wing"]["spar_axis_z"] == pytest.approx(3.06, abs=0.02)   # CAD SPAR_Z = mid-thickness - 0.5
    assert outer["min_skin"] >= 0.85
    assert pin["min_skin"] >= 1.0 and pin["slot_leaves_lower_surface_at_y"] < 380   # groove ends before the aileron


def test_fuselage_matches_cad_stations():
    from foamcut.fuselage import Pod, load_sections
    st, n, wall = load_sections()
    pod = Pod()
    zt, zb, hw = pod.profile(st[:, 0])
    assert np.allclose(2 * hw, st[:, 1]) and np.allclose(zt - zb, st[:, 2])
    assert np.allclose(0.5 * (zt + zb), st[:, 3]) and np.allclose(pod.n(st[:, 0]), n)


def test_fuselage_rings(default_run):
    _, rep = default_run
    f = rep["info"]["fuselage"]
    assert f["method"] == "rings" and f["wall"] == 5.0
    r = f["rings"]
    assert r[0]["x"][0] == -326.0 and r[-1]["x"] == [424.0, 440.0]
    assert sorted({q["i"] for q in r if q["hatch"] == "battery"}) == [2, 3, 4, 5]        # hatch x -226..-26
    assert sorted({q["i"] for q in r if q["hatch"] == "avionics"}) == [8, 9, 10, 11]     # hatch x 74..274
    assert sorted({q["i"] for q in r if q["inside"] != "cavity"}) == [14, 15]            # solid tail rings, boom bore
    # the mid body is cut as true tapers; the nose and the tail cone do not fit the 200 mm vertical travel
    assert [q["tag"] for q in r if not q["straight_sided"]] == ["01", "02", "03", "04", "05", "06", "07", "08", "09", "10"]
    assert f["max_step_to_sand_mm"] < 8


def test_fuselage_plug_method_still_builds(tmp_path):
    cfg = load_config(overrides={"fuselage": {"method": "plug"}})
    rep = run(cfg, tmp_path, plots=False, verbose=False)
    fus = {k: v for k, v in rep["files"].items() if k.startswith("fuselage")}
    assert len(fus) == 6 and all(v["ok"] for v in fus.values())
