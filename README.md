<img src="assets/icon.svg" width="64" height="64" alt="">

# VTOL-plane: 1.5 m tilt-rotor tricopter FPV long-ranger

A twin-tilt-motor + rear-lift-motor VTOL (Altus-style tricopter) for long-range Walksnail HD FPV on 6S, built from CNC hot-wire-cut XPS foam skinned in glass, with 3D-printed / CNC hard points. Everything is parametric from [`design/params.json`](design/params.json).

| Cruise | Hover |
|---|---|
| ![Cruise configuration](docs/img/nose_nacelle_closeup.png) | ![Hover configuration](docs/img/hover_closeup.png) |

Tilt mechanism in hover (printed tilt pod in orange, tilt head with its gear sector in black):

![Tilt mechanism](docs/img/tilt_mechanism_hover.png)

## Design summary (v0.5)

| | |
|---|---|
| Span / area / AR | 1500 mm / 0.281 m² / 8.0 — root 230, tip 145 mm, unswept ¼-chord, 0° dihedral, 1.5° washout |
| Airfoil | RG15 thickened to 10 % (root) → stock RG15 8.9 % (tip); tail NACA0009 + turbulator tape |
| Length | 1290 mm (fuselage pod 800 mm + 16 mm CF boom) |
| Mass | empty 1639 g · AUW 2.54 kg (6S2P 21700) / 2.99 kg (6S3P, at the 3.0 kg limit) / 2.39 kg (LiPo 6S 5000) |
| CG | x = 63 mm aft of root LE (28 % MAC), range 63–70 (77 abs. aft limit, only with tail turbulators) |
| Propulsion | 3× Hobbywing XRotor 2812 900KV; front APC 10x8E on tilting heads (0–105°), rear APC 12x6E fixed, stopped in cruise; 3× 60 A ESC |
| Speeds | stall 11.7 m/s · best L/D 15.7 m/s (L/D 13.5) · cruise 20–25 m/s · 36 m/s (80 mph) at ~51–58 % throttle · capped at ~40 m/s (THR_MAX 55) |
| Endurance @ 22 m/s (realistic, CD0 0.033) | 6S2P P50B **67 min / 88 km** · 6S3P P50B **100 min / 131 km** · LiPo 5000 33 min (pessimistic case: 51 / 77 / 25 min) |
| Hover | 8.3 N per motor, ~47 % throttle, ~510 W; 60–68 % thrust headroom; transition 6 s, 0.4 m altitude loss |
| Avionics | Matek H743-WING V3 (ArduPilot), Walksnail Avatar HD Pro kit, M10Q-5883 GPS, RadioMaster RP4TD ELRS 2.4, Matek DLVR airspeed |

### Layout highlights
- **Hover balance:** front thrust lines pass through the tilt pivots (x = −110) and the rear motor sits at x = 409, so with the CG at 63 each motor carries exactly ⅓ of the weight → same motor ×3.
- **Battery bay** under the wing (x −136…106, 76 mm wide pocket), loaded through the top hatch and slid aft under the spar; one bay fits 6S2P (126×70×44) or 6S3P (189×70×44) 21700 Li-ion or 6S LiPo. Per-pack CG positions are in `design/out_mass_cg.json` (6S2P centre at x = −19, 6S3P at +8, which uses the bay to within 2 mm of the aft bulkhead); use a printed spacer per pack type.
- **Wings** slide onto one straight 12×10 CF tube through the fuselage (14×12 sleeve bonded in each panel) + 10×8 outer tubes and a 4 mm anti-rotation pin — they come off for transport.
- **Tilt heads:** KST X10 → module-1.5 z16 pinion → z24 gear sector that is part of the printed tilt head (1.5:1); the head pivots on a 5 mm steel shaft in 2× 695 bearings; front ESCs in the nacelles under a vented cover.
- **RF:** Walksnail VTX + camera in the nose (coax ≤ 200 mm), dual LHCP VTX antennas in a V on the nose top; GPS on a 40 mm mast on the avionics hatch (x = 235, ≥ 90 mm from the FC/power wiring, ≥ 0.5 m from the VTX); ELRS antennas orthogonal (one vertical up, one horizontal out the starboard side) on the aft pod, away from the VTX and clear of the carbon spar; pitot on the starboard wing LE at y = 430, outside the prop wash.
- **Landing:** 6 mm CF skid bow at x = −150 (300 mm track) + ventral skid-fin; props clear the ground at every tilt angle.

## Repository

| Path | What |
|---|---|
| `design/params.json`, `design/mass_cg.py` | design parameters; itemised mass & CG (solves battery position) |
| `cad/build_airframe.py` → `cad/VTOL Plane.json` | generates the full rCAD model: three Part Studios (*Airframe*, *Tilt nacelles (printed)*, *Pylon, tail mount, mast, clamp (printed)*) and the assemblies *Cruise configuration*, *Hover configuration* and *Printed parts*. Run `python3 cad/build_airframe.py` (~20 min); `VTOL_DEV=<dir>` builds only the printed-part studios into `<dir>/dev.json` (~8 min). The document also lives on the rCAD server as project "VTOL Plane" |
| `analysis/` | aero & stability (`aero_model.py`, AeroBuildup + VLM + NeuralFoil), structures (`structures_all.py`: spars, skins, flutter/divergence, nacelle joint, boom, fuselage, landing gear), propulsion & mission (`propulsion_*.py`, `mission_sim.py`, APC data) — results in `out_*.json`, plots in `analysis/plots/` |
| `sim/` | 6-DOF tricopter tilt-rotor sim with an ArduPilot-like controller: hover margins, transitions, back-transitions, 36 m/s trim, servo loads (`python3 sim/run_all.py`). **`sim/vtol_starter.param`** (+ `vtol_starter_lipo.param`) = ArduPilot starter parameters |
| `foamcut/` | 4-axis hot-wire toolchain: airfoils, kerf compensation, synchronized G-code for wing/tail cores, saddles, spar/pin slots, aileron hinge, fuselage cut plan; G-code simulator + tests (`python3 -m foamcut.build`, `python3 -m pytest foamcut/tests`) |
| `data/` | researched component specs, motor data, reference aircraft, APC prop tables (with sources) |
| `docs/design_review.md` | independent design review (issues found and how they were resolved, see below) |
| `tests/check_cad_fit.py` | CAD fit/interference check of the internal components (slow via `rcad run`: the document rebuilds on open; the same points were checked in the rCAD session — all clear, incl. the 6S3P envelope) |

## Printed parts

All in the *Printed parts* assembly of the rCAD document (export it as STEP for one body per part; the STEP exports in `cad/export/` are large and not kept in git).

| Part | Qty | What is in it | Est. mass |
|---|---|---|---|
| Tilt pod | L + R | Slides onto the wing from the leading edge (wing-shaped slot back to the spar line, bond + 2× M3 through-bolts). Nose tongue with two 695 bearing seats on the tilt axis, servo pocket with side window, pinion pocket and gear slot, motor-wire duct, hollow ESC bay with a bottom hatch, power-lead port into the wing | ~58 g each |
| Tilt head | L + R | Two cheeks around the tongue, motor plate (4× M3 on a 19 mm circle, 10 mm centre hole), z24 module-1.5 involute gear sector on the outboard cheek covering 0–105° plus margin, 5 mm shaft bores with M3 set screws. Print in PA-CF on its side so the tooth profile is in the layer plane | ~15 g each |
| Tilt pinion z16 | L + R | Involute, 6 mm face, socket for the servo spline and horn screw hole. Print solid; a brass or steel pinion is better if you can get one (printed teeth pass static stall torque with margin 0.9 but not repeated stall) | ~3 g each |
| ESC cover, servo cover | L + R | Vented hatch the ESC is taped to; plug for the servo window | ~3 g per side |
| Nacelle tail fairing | L + R | 0.8 mm shell, slides onto the wing from the trailing edge | ~10 g each |
| Rear motor pylon | 1 | Hollow mast bonded onto the tail boom through a pocket in the foam; open at the bottom so the 4 motor screws go in from below; phase wires run inside to the ESC | ~18 g |
| Tail mount | 1 | Split clamp on the boom (2× M3 pinch bolts), stab seat (4× M3 nylon bolts), fin-root slot, lug posts for the elevator servo | ~13 g |
| GPS mast | 1 | Saddle flange on the avionics hatch (2× M2), 10/6 mm tube with the cable inside, tray with rim | ~5 g |
| Skid bow clamp | 1 | Traps the CF bow under the belly, 4× M3 into a ply plate in the floor | ~7 g |
| Battery spacer | 1 per pack type | Open box that sets the pack position for the CG | ~12 g |

Masses assume 2 walls of 0.4 mm and 10 % infill in ASA (PA-CF, 40 % infill for the heads). They are in `design/mass_cg.py`; the detailed nacelle parts came out 112 g heavier than the earlier estimate, which is where the AUW change from v0.4 comes from.

To check against the parts in hand before printing: KST X10 lug positions and spline (the pocket is the 30 × 10 × 29.5 body with 0.3 mm clearance), the motor's wire exit direction, bearing seat fit (modelled 13.1 mm for a 13 mm bearing).

## Status & open items
- Printed parts are detailed (see above) but not yet test-printed or sliced for your printer; expect a fit iteration on the bearing seats, servo pocket and gear backlash (0.12 mm modelled).
- Not modelled: wiring channels in the wing foam from the nacelle to the root, the elevator joiner wire, pushrods and control horns, the ply hard points the clamp and hatch screws go into.
- Foam-cutter G-code is generic GRBL 4-axis (XYUV, G93 inverse-time). Machine travel/kerf/heat commands must be set in `foamcut/machine.json` once the cutter is finished.
- Verify on the bench: tilt servo travel (≥ 160° at the servo for 0–105° at the motor), Matek `MatekH743-bdshot` firmware target, motor directions (front-left CCW, front-right CW from above), compass-motor calibration.
- Glide-test before relying on aft CG: the tail stays effective at low speed only with turbulator tape.
