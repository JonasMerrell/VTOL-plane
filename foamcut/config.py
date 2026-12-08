"""Machine / cutting configuration.

Defaults live in DEFAULTS; foamcut/machine.json (if present) and any --config file are
deep-merged on top, then CLI overrides.  All lengths mm, feeds mm/min, times s.
"""
from __future__ import annotations

import copy
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent
PARAMS_JSON = PROJECT / "design" / "params.json"

DEFAULTS = {
    # Axis letters in order: left tower horizontal, left vertical, right horizontal, right vertical.
    # GRBL-4axis / LinuxCNC style: X Y U V.  Many 4-axis GRBL forks: X Y Z A.
    "axes": ["X", "Y", "U", "V"],
    "tower_span": 850.0,          # distance between the two wire carriages (wire length), >= 800
    "panel_offset": 50.0,         # distance from left tower to the left end of the foam block (wing, fuselage)
    "tail_panel_offset": "center",  # H-tail / fin blocks: number (mm from left tower) or "center"
                                    # (centring short tapered panels halves the tower extrapolation)
    "travel": {"h": [0.0, 1000.0], "v": [0.0, 450.0]},   # per tower: horizontal / vertical travel
    "max_feed": 1200.0,           # max carriage speed per tower
    "travel_feed": 600.0,         # cold moves (wire off) in air
    "cut_feed": 200.0,            # wire speed through the foam on the FASTER panel end
    "feed_mode": "g93",           # "g93" inverse-time (recommended) or "g94" per-segment F scaling
    "heat_on": "M3 S{power}",
    "heat_off": "M5",
    "wire_power": 1000,
    "preheat_s": 3.0,
    "dwell_cmd": "G4 P{s:.2f}",   # GRBL/LinuxCNC: P in seconds.  Marlin: "G4 S{s:.2f}"
    "dwell_le_s": 0.5,            # pause at LE / sharp corners so the lagging wire catches up
    "dwell_te_s": 0.5,
    "decimals": 3,
    "return_home": True,
    "kerf": {
        "mode": "fixed",          # "fixed" | "per_side" | "feed"
        "kerf": 1.2,              # fixed: total kerf width (path offset = kerf/2)
        "kerf_root": 1.2,         # per_side: kerf at the panel root plane ...
        "kerf_tip": 1.6,          # ... and at the tip plane (slower side burns wider)
        "wire_d": 0.3,            # feed model: kerf(v) = wire_d + (kerf_ref - wire_d) * (v_ref / v) ** exponent
        "kerf_ref": 1.2,          #   kerf measured at v_ref
        "v_ref": None,            #   None -> cut_feed
        "exponent": 1.0,
        "kerf_min": 0.4,
        "kerf_max": 3.0,
    },
    # te_mode "linear": thickness opened by te_min * x/c over the whole chord (= cad/geom.py, so the
    # foam matches the CAD model); "blend": only the last te_blend_mm are thickened.
    "airfoil": {"n_per_surface": 100, "te_min": 0.8, "te_blend_mm": 25.0, "te_mode": "linear"},
    "tail_te_min": 0.6,           # CAD uses 0.6 mm TE on the NACA0009 tail surfaces
    "wing_root_y": 46.0,          # wing panel root face (butts against the fuselage side), CAD Y_ROOT
    "fin_root_embed": 12.0,       # CAD lofts the fin root section 12 mm into the tail mount
    "block": {
        "x": 40.0,                # machine X of the block face the wire enters from
        "bed_y": 10.0,            # machine Y of the block bottom (top of the bed / table)
        "aft_margin": 10.0,       # foam behind the TE (or in front of the nose for the fuselage)
        "fwd_margin": 10.0,
        "bottom": 15.0,           # foam under the lowest point -> lower saddle thickness
        "top": 15.0,
        "lead_clear": 5.0,        # wire starts this far outside the block face
        "side_margin": 10.0,      # fuselage block extra width/height
    },
    "cut_order": "upper_first",   # "upper_first" | "lower_first"
    "include_incidence": True,    # sections cut at their absolute twist(y) = 1.5 - 1.5|y|/750 relative to the
                                  # saddle (block bottom = aircraft horizontal); False: relative to the root
    "saddle_clearance": 0.3,      # extra gap in the separate saddle beds (skin / bagging allowance)
    # tube slots (design v0.2 / CAD): axes horizontal at z = root-section thickness centre
    # main slot takes the 14x12 sleeve bonded into the panel (the 12x10 main tube slides in, not glued)
    "spar": {"enabled": True, "x": 64.0, "main_d": 14.0, "main_tube_d": 12.0, "main_y_end": 450.0,
             "outer_d": 10.0, "outer_y": [360.0, 700.0], "outer_min_skin": 0.85, "main_min_skin": 0.9,
             "pin_x": 165.0, "pin_d": 4.0, "pin_y_end": 130.0,
             "z_offset": -0.5,          # CAD SPAR_Z = root mid-thickness at x - 0.5 mm (12 and 10 mm tubes)
             "clearance": 0.3, "min_skin": 1.0, "air_gap": 5.0},
    "aileron": {"bevel_deg": 0.0, "hinge_below": 3.0, "hinge_top_skin": 1.0},
    # fuselage pod (stations from cad/fuselage_sections.json)
    "fuselage": {"method": "rings",    # "rings": glued 50 mm rings, wire along x (true 5 mm shell); "plug": old 2-axis box method
                 "ring_length": 50.0,  # = foam sheet thickness
                 "x_start": -326.0,    # the nose is cut off here for the dome module
                 "cavity_end": 374.0,  # aft of this the rings are solid with the boom bore
                 "boom": {"d": 16.3, "z": -5.0},
                 "split_x": "auto",   # "auto" (split if too long for the X travel), [] or e.g. [-136]
                 "auto_split_at": [-136.0],
                 "wall": None,         # inner pocket wall; None -> wall_mm from cad/fuselage_sections.json
                 "pocket_width": "battery",  # box width: "battery" (fit the bay box), None (largest), or fraction
                 # battery envelope (6S3P, worst case) from the CAD model; design/params.json still has the old bay
                 "battery_bay": {"w": 70.0, "z": [-66.0, -22.0], "x": [-93.0, 97.0], "clearance": 3.0,
                                 "floor_clearance": 0.0},   # clearance = per side (pocket 76 wide)
                 # hatch splits (CAD): the wire cuts ONE lid line along the whole pod: z of each hatch over its
                 # x range, straight ramps in between; saw the hatch ends free afterwards
                 "hatches": [{"name": "battery", "x": [-226.0, -26.0], "z": 2.0},
                             {"name": "avionics", "x": [74.0, 274.0], "z": 6.0}],
                 "pocket": True},
}


def deep_merge(base: dict, over: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in (over or {}).items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def load_config(path: str | Path | None = None, overrides: dict | None = None) -> dict:
    cfg = copy.deepcopy(DEFAULTS)
    default_file = HERE / "machine.json"
    if default_file.exists():
        cfg = deep_merge(cfg, _read_json(default_file))
    if path:
        cfg = deep_merge(cfg, _read_json(Path(path)))
    cfg = deep_merge(cfg, overrides or {})
    validate(cfg)
    return cfg


def _read_json(p: Path) -> dict:
    d = json.loads(Path(p).read_text())
    return {k: v for k, v in d.items() if not k.startswith("_")}


def validate(cfg: dict) -> None:
    ax = cfg["axes"]
    if isinstance(ax, str):
        cfg["axes"] = ax = list(ax)
    if len(ax) != 4 or len(set(ax)) != 4:
        raise ValueError(f"axes must be 4 distinct letters, got {ax}")
    if cfg["feed_mode"] not in ("g93", "g94"):
        raise ValueError("feed_mode must be g93 or g94")
    if cfg["kerf"]["mode"] not in ("fixed", "per_side", "feed"):
        raise ValueError("kerf.mode must be fixed, per_side or feed")
    if cfg["cut_order"] not in ("upper_first", "lower_first"):
        raise ValueError("cut_order must be upper_first or lower_first")


def load_params() -> dict:
    return json.loads(PARAMS_JSON.read_text())
