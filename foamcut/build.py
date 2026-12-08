"""Generate every hot-wire file for the VTOL plane, verify it and write previews.

    python3 -m foamcut.build                      # defaults + foamcut/machine.json
    python3 -m foamcut.build --axes XYZA --kerf-mode feed --feed-mode g94 --tower-span 900
    python3 -m foamcut.build --config my_machine.json --set cut_feed=150 --set block.bed_y=20

Outputs (all under foamcut/):
    gcode/<part>.gcode (+ .target.json sidecar for the verifier), gcode/setup_sheet.txt (incl. wing/slot/pod info),
    gcode/report.json, previews/*.png, airfoils/*.dat, fuselage_profiles.json
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

from . import airfoil as A
from .config import HERE, load_config, load_params
from .fuselage import export_json, fuselage_cuts, ring_cuts
from .gcode import sidecar, write_gcode
from .parts import build_all
from .simulate import verify


def _parse_set(items):
    out = {}
    for it in items or []:
        k, v = it.split("=", 1)
        try:
            v = json.loads(v)
        except json.JSONDecodeError:
            pass
        d = out
        parts = k.split(".")
        for p in parts[:-1]:
            d = d.setdefault(p, {})
        d[parts[-1]] = v
    return out


def export_airfoils(panels, cfg, out: Path):
    out.mkdir(parents=True, exist_ok=True)
    af = cfg["airfoil"]
    w, h, f = panels["wing"], panels["htail"], panels["fin"]
    files = {
        "wing_root_y46_rg15.dat": (w, w.foil_a, w.chord_a, f"{w.foil_a.name}, chord {w.chord_a:.2f}"),
        "wing_tip_rg15.dat": (w, w.foil_b, w.chord_b, f"{w.foil_b.name}, chord {w.chord_b:g}"),
        "tail_naca0009.dat": (h, h.foil_a, h.chord_b, "NACA0009 (H-tail and fin)"),
    }
    written = []
    for fn, (p, foil, chord, title) in files.items():
        A.write_dat(out / fn, foil, f"{title} - sharp TE, unit chord")
        te = A.te_fixed_foil(foil, chord, p.te_min, af["te_blend_mm"], af["te_mode"])
        fn2 = fn.replace(".dat", f"_te{p.te_min:g}mm_c{chord:.0f}.dat")
        A.write_dat(out / fn2, te, f"{title} - TE opened to {p.te_min:g} mm ({af['te_mode']}) at {chord:.1f} mm chord (as cut)")
        written += [fn, fn2]
    return written


def overview_plot(panels, out: Path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(3, 1, figsize=(10, 8))
    for ax, key in zip(axs, ("wing", "htail", "fin")):
        p = panels[key]
        for sec, lab, c in ((p.sec_a, "root", "#c0392b"), (p.sec_b, "tip", "#2c6fbb")):
            ax.plot(*np.r_[sec, sec[:1]].T, color=c, lw=1, label=f"{lab} (c={p.chord_a if lab=='root' else p.chord_b:g})")
        ax.set_aspect("equal"); ax.grid(alpha=0.3); ax.legend(fontsize=7)
        ax.set_title(f"{p.label}: section frame (u aft from root LE, v up)", fontsize=9)
    fig.tight_layout()
    fig.savefig(out / "sections_overview.png", dpi=110)
    plt.close(fig)


def fuselage_plot(path_json: Path, out: Path, cfg: dict):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    d = json.loads(path_json.read_text())
    s = d["stations"]
    x = np.array([r["x"] for r in s]); zt = np.array([r["z_top"] for r in s])
    zb = np.array([r["z_bottom"] for r in s]); hw = np.array([r["half_width"] for r in s])
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 5.5), sharex=True)
    a1.fill_between(x, zb, zt, color="#e8a33d", alpha=0.6); a1.set_title("side profile (x-z)", fontsize=9)
    a1.axhline(0, color="k", lw=0.5); a1.plot([0, 230], [0, 0], "k-", lw=3, label="wing root chord")
    bay = cfg["fuselage"]["battery_bay"]
    a1.add_patch(plt.Rectangle((bay["x"][0], bay["z"][0]), bay["x"][1] - bay["x"][0], bay["z"][1] - bay["z"][0],
                               fill=False, ec="#c0392b", lw=0.8, label="battery (6S3P envelope)"))
    a2.fill_between(x, -hw, hw, color="#e8a33d", alpha=0.6); a2.set_title("plan profile (x-y)", fontsize=9)
    a2.add_patch(plt.Rectangle((bay["x"][0], -bay["w"] / 2), bay["x"][1] - bay["x"][0], bay["w"],
                               fill=False, ec="#c0392b", lw=0.8))
    for a in (a1, a2):
        a.set_aspect("equal"); a.grid(alpha=0.3)
    a1.legend(fontsize=7)
    fig.tight_layout(); fig.savefig(out / "fuselage_profiles.png", dpi=110); plt.close(fig)


def run(cfg, outdir: Path = HERE, plots=True, verbose=True):
    params = load_params()
    gdir, pdir = outdir / "gcode", outdir / "previews"
    gdir.mkdir(parents=True, exist_ok=True)
    pdir.mkdir(parents=True, exist_ok=True)
    cuts, panels, info = build_all(params, cfg)
    fjson = outdir / "fuselage_profiles.json"
    export_json(fjson, params["fuselage"])
    cuts += (ring_cuts if cfg["fuselage"].get("method", "rings") == "rings" else fuselage_cuts)(params, cfg, info=info)
    dats = export_airfoils(panels, cfg, outdir / "airfoils")
    report = {"config": cfg, "files": {}, "warnings": list(info["warnings"]), "info": {k: v for k, v in info.items() if k != "warnings"}}
    sheet = ["foamcut setup sheet (generated by foamcut/build.py)", "=" * 60,
             f"axes {''.join(cfg['axes'])}, tower span {cfg['tower_span']:g} mm, feed mode {cfg['feed_mode']}, "
             f"foam speed {cfg['cut_feed']:g} mm/min, kerf mode {cfg['kerf']['mode']}", ""]
    for c in cuts:
        text, stats = write_gcode(c, cfg)
        gp = gdir / f"{c.name}.gcode"
        gp.write_text(text)
        (gdir / f"{c.name}.target.json").write_text(json.dumps(sidecar(c)) + "\n")
        r = verify(gp, 0.2, pdir if plots else None)
        report["files"][c.name] = {**stats, **r}
        sheet += [f"[{c.name}.gcode] {c.title}",
                  f"  block X {c.block['x0']:.0f}..{c.block['x1']:.0f}, Y {c.block['y0']:.0f}..{c.block['y1']:.0f}, "
                  f"Z {c.block['z0']:.0f}..{c.block['z1']:.0f} mm from left tower",
                  *[f"  {s}" for s in c.setup],
                  f"  cut time {r['cut_time_min']:.1f} min, max carriage {r['max_tower_speed']:.0f} mm/min, "
                  f"section error {r.get('section_error_mm')}, {'OK' if r['ok'] else 'PROBLEMS: ' + '; '.join(r['problems'])}", ""]
        if verbose:
            print(f"{'OK ' if r['ok'] else 'BAD'} {c.name:28s} {r['cut_time_min']:6.1f} min  "
                  f"vmax={r['max_tower_speed']:7.1f}  err={r.get('section_error_mm')}  {'; '.join(r['problems'])}")
    sheet += ["Wing: " + json.dumps(info["wing"]), ""]
    for k, v in info.items():
        if k.endswith("_slot") and k.startswith("wing_R"):
            sheet += [f"{k[7:]}: " + json.dumps({a: b for a, b in v.items() if a != "warnings"})]
    sheet += [""]
    if report["warnings"]:
        sheet += ["WARNINGS:"] + [f"  - {w}" for w in report["warnings"]]
    (gdir / "setup_sheet.txt").write_text("\n".join(sheet) + "\n")
    report["airfoils"] = dats
    (gdir / "report.json").write_text(json.dumps(report, indent=1, default=float) + "\n")
    if plots:
        overview_plot(panels, pdir)
        fuselage_plot(fjson, pdir, cfg)
    if verbose and report["warnings"]:
        print("WARNINGS:\n  " + "\n  ".join(report["warnings"]))
    return report


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", help="JSON machine config merged over foamcut/machine.json")
    ap.add_argument("--axes", help="4 axis letters, e.g. XYUV or XYZA")
    ap.add_argument("--feed-mode", choices=["g93", "g94"])
    ap.add_argument("--kerf-mode", choices=["fixed", "per_side", "feed"])
    ap.add_argument("--kerf", type=float, help="fixed kerf width (mm)")
    ap.add_argument("--tower-span", type=float)
    ap.add_argument("--set", action="append", help="dotted.key=json_value override (repeatable)")
    ap.add_argument("--no-plots", action="store_true")
    ap.add_argument("--out", default=str(HERE))
    a = ap.parse_args(argv)
    ov = _parse_set(a.set)
    if a.axes:
        ov["axes"] = list(a.axes)
    if a.feed_mode:
        ov["feed_mode"] = a.feed_mode
    if a.tower_span:
        ov["tower_span"] = a.tower_span
    if a.kerf_mode or a.kerf:
        ov.setdefault("kerf", {})
        if a.kerf_mode:
            ov["kerf"]["mode"] = a.kerf_mode
        if a.kerf:
            ov["kerf"]["kerf"] = a.kerf
    cfg = load_config(a.config, ov)
    rep = run(cfg, Path(a.out), plots=not a.no_plots)
    bad = [k for k, v in rep["files"].items() if not v["ok"]]
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
