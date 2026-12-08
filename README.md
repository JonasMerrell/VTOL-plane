<img src="assets/icon.svg" width="64" height="64" alt="">

# VTOL-plane: 1.5 m tilt-rotor tricopter FPV long-ranger

A twin-tilt-motor + rear-lift-motor VTOL (Altus-style tricopter) for long-range Walksnail HD FPV on 6S, built from CNC hot-wire-cut XPS foam skinned in glass, with 3D-printed / CNC hard points. Everything is parametric from [`design/params.json`](design/params.json).

| Cruise | Hover | 9.3 N per motor at 2.84 kg, ~50 % throttle, ~600 W; thrust-to-weight about 2.6 at 3.7 V per cell |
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
| Mass | empty 1957 g · AUW **2.86 kg with the 6S2P 21700 pack** (the design case). Structures are checked to 3.3 kg |
| CG | x = 63 mm aft of root LE (28 % MAC), range 63–70 (77 abs. aft limit, only with tail turbulators) |
| Propulsion | 3× Hobbywing XRotor 2812 900KV; front APC 10x8E on tilting heads (0–105°), rear APC 12x6E fixed, stopped in cruise; 3× 60 A ESC |
| Speeds | stall 12.4 m/s · best L/D ~16 m/s · cruise 20–25 m/s · 36 m/s (80 mph) at ~55–60 % throttle · capped at ~40 m/s (THR_MAX 55) |
| Endurance @ 22 m/s, 6S2P P50B | realistic drag **65 min / 84 km**, pessimistic 49 min / 64 km |
| Hover | 8.3 N per motor (2.54 kg), ~47 % throttle, ~510 W; thrust-to-weight 2.9 (2.6 kg) / 2.55 (3.0 kg) at 3.7 V per cell, 1.9 per motor at 3.0 kg with the pack at 20 %; transition 0.4 m altitude loss |
| Avionics | Matek H743-WING V3 (ArduPilot), Walksnail Avatar GT VTX + HD Pro camera on a 2-axis servo gimbal in a clear nose dome, M10Q-5883 GPS, RadioMaster RP4TD ELRS 2.4, Matek DLVR airspeed (in the starboard wing), 8.4 V BEC for the tilt servos |

### Layout highlights
- **Hover balance:** front thrust lines pass through the tilt pivots (x = −110) and the rear motor sits at x = 409, so with the CG at 63 each motor carries exactly ⅓ of the weight → same motor ×3.
- **Battery bay** under the wing (x −136…106, 76 mm wide pocket), loaded through the top hatch and slid aft under the spar. The 6S2P 21700 pack (126×70×44) sits centred at x = −2 with a printed spacer ahead of it; its XT60 is made under the battery hatch, and the FC pigtail runs back along the starboard side above the pack.
- **Wings** slide onto one straight 12×10 CF tube through the fuselage (14×12 sleeve bonded in each panel) + 10×8 outer tubes and a 4 mm anti-rotation pin — they come off for transport.
- **Tilt heads:** KST X10 (run it from an 8.4 V BEC, see *VTOL strength check*) → module-1.5 z16 pinion → z24 gear sector that is part of the printed tilt head (1.5:1); the head pivots on a 5 mm steel shaft in 2× 695 bearings; front ESCs in the nacelles under a vented cover.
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
| `cad/harness.py`, `cad/harness_report.py`, `tests/check_harness.py` | every electrical part, wire, fastener and cut-out as data; the report writes `docs/wiring_and_fasteners.md`; the check tests wire routes and screwdriver access against the built model |
| `tests/check_cad_fit.py` | CAD fit/interference check of the internal components (slow via `rcad run`: the document rebuilds on open; the same points were checked in the rCAD session — all clear, incl. the 6S3P envelope) |

## Printed parts

All in the *Printed parts* assembly of the rCAD document (export it as STEP for one body per part; the STEP exports in `cad/export/` are large and not kept in git).

| Part | Qty | What is in it | Est. mass |
|---|---|---|---|
| Tilt pod | L + R | Slides onto the wing from the leading edge (wing-shaped slot back to the spar line, bond + 2× M3 through-bolts). Nose tongue with two 695 bearing seats on the tilt axis, servo pocket with side window, pinion pocket and gear slot, motor-wire duct, hollow ESC bay with a bottom hatch, power-lead port into the wing | ~58 g each |
| Tilt head | L + R | Two cheeks around the tongue, motor plate (4× M3 on a 19 mm circle, 10 mm centre hole), z24 module-1.5 involute gear sector on the outboard cheek covering 0–105° plus margin, 5 mm shaft bores with M3 set screws. Print in PET-CF on its side so the tooth profile is in the layer plane | ~15 g each |
| Tilt pinion z16 | L + R | Involute, 6 mm face, socket for the servo spline and horn screw hole. Print solid; a brass or steel pinion is better if you can get one (printed teeth pass static stall torque with margin 0.9 but not repeated stall) | ~3 g each |
| ESC cover, servo cover | L + R | Vented hatch the ESC is taped to; plug for the servo window | ~3 g per side |
| Nacelle tail fairing | L + R | 0.8 mm shell, slides onto the wing from the trailing edge | ~10 g each |
| Rear motor pylon | 1 | Hollow mast bonded onto the tail boom through a pocket in the foam; open at the bottom so the 4 motor screws go in from below; phase wires run inside to the ESC | ~18 g |
| Tail mount | 1 | Split clamp on the boom (2× M3 pinch bolts), stab seat (4× M3 nylon bolts), fin-root slot, lug posts for the elevator servo | ~13 g |
| GPS mast | 1 | Saddle flange on the avionics hatch (2× M2), 10/6 mm tube with the cable inside, tray with rim | ~5 g |
| Skid bow clamp | 1 | Traps the CF bow under the belly, 4× M3 into a ply plate in the floor | ~7 g |
| Battery spacer | 1 per pack type | Open box that sets the pack position for the CG | ~12 g |

Masses assume 2 walls of 0.4 mm and 10 % infill in ABS (PET-CF, 40 % infill for the heads). They are in `design/mass_cg.py`; the detailed nacelle parts came out 112 g heavier than the earlier estimate, which is where the AUW change from v0.4 comes from.

To check against the parts in hand before printing: KST X10 lug positions and spline (the pocket is the 30 × 10 × 29.5 body with 0.3 mm clearance), the motor's wire exit direction, bearing seat fit (modelled 13.1 mm for a 13 mm bearing).

## Building the fuselage
The fuselage is hot-wired as rings and glued end to end; see [`docs/build_fuselage.md`](docs/build_fuselage.md). The mid body is ten 50 mm rings cut as true tapers with the 5 mm shell; the nose and tail cone exceed the cutter's 200 mm vertical travel as tapers and are cut as 25 mm straight-sided slices that are sanded fair. Hatch edges sit on the ring joints.

## Wiring, fasteners, electronics (v0.7)
Every electrical part, wire, screw, nut, linkage and hard point is in the model, generated from one data file, [`cad/harness.py`](cad/harness.py). The tables (wire lengths, screw sizes, tools, what has to be off to reach each screw, assembly order) are in [`docs/wiring_and_fasteners.md`](docs/wiring_and_fasteners.md).

| Systems with the shells hidden | Nose: gimbal, VTX on its sled |
|---|---|
| ![Systems](docs/img/systems_avionics_bay.png) | ![Nose](docs/img/systems_nose_gimbal.png) |

![Nose dome](docs/img/nose_gimbal.png)

The rCAD document has a third assembly, *Systems (shells hidden)*, that shows exactly this.

`python3 tests/check_harness.py` checks the built model: every wire's route must be free of solid material (tunnels, ducts and holes are cut for them), and the driver path above every screw must be free of the parts fitted at that moment.

- **Wing wiring:** two tunnels are hot-wired into each wing core before skinning: 12 mm ahead of the spar (ESC power, ESC signal, tilt servo; airspeed on the starboard side) and 6 mm behind it (aileron servo). The pigtails pass through a slot in the fuselage side and plug in inside (XT60 + signal + aileron).
- **Camera gimbal in a nose dome:** the nose is a removable module held by two M3 screws: a printed nose ring with a clear 60 mm hemisphere, the pan frame on two pivot screws in the ring, the camera in a cradle on the tilt servo, and the pan servo on a shelf behind driving the frame with a pushrod (about ±50° pan, ±60° tilt). ArduPilot drives it as a servo mount (stabilised or head-tracked). It adds no drag, and the camera can look down for landing.
- **Reference models:** the motor, VTX and camera STEP files you supplied are imported from `cad/ref/` (not in git). The motor is the 3115 model scaled to the 2812's 35 mm can.

### Materials
| Material | Parts |
|---|---|
| PET-CF (printed) | tilt heads, tilt pinions, gimbal pan frame and cradle, control horns, wing root blocks |
| ABS (printed) | tilt pods, covers, nacelle tail fairings, rear pylon, tail mount, GPS mast, skid clamp, VTX sled, nose ring with servo shelf, battery spacer |
| TPU (printed) | FC soft standoffs |
| Clear polycarbonate or acrylic | 60 mm camera dome (bought hemisphere) |
| Aluminium (3-axis CNC) | rear motor plate (3 mm, 2D profile). The tilt pinion can also be milled (2D involute profile) if the printed one wears; it then needs a servo-horn adapter instead of the spline socket |
| Plywood | bulkheads, avionics tray, nose floor, hatch tongues and screw plates, nut plates, fin tongue |

## VTOL strength check (v0.6)
Checked against the parts as modelled, with the largest thrust the motors can really make (front 2.5 kgf, rear 2.7 kgf at full pack; the earlier checks used 1.8 kgf), gyroscopic moments at full rpm and servo stall, all × 1.5. Details: `analysis/structures_nacelle.py` → `analysis/out_structures_nacelle.json`, hover and transition cases in `sim/out_sim.json`.

| Item | Result |
|---|---|
| Hover thrust | T/W 2.9 at 2.6 kg, 2.55 at 3.0 kg (3.7 V/cell); 1.9 per motor at 3.0 kg with the pack at 20 %. No motor saturates in the gust, 8 m/s crosswind or transition cases |
| Yaw in hover | 8 m/s wind from the right uses 91 % of the ±15° tilt range without weathervaning, 19 % with `Q_WVANE_GAIN` 0.3 (set in the starter parameters) |
| Tilt servo | 1.75 × the worst simulated pivot torque at 7.2 V, **2.1 × at 8.4 V** → power the two tilt servos from an 8.4 V BEC; keep `Q_A_RATE_R_MAX` at 120°/s |
| Gear teeth | printed z24 sector: 2 × margin on a single servo stall. Printed z16 pinion: 1.8 × once, but not for repeated stalls → brass/steel pinion, and set the servo end points so it never drives into a stop |
| Shaft and 695 bearings | bearing load 224 N vs 430 N static rating; 5 mm steel shaft 7 × margin |
| Tilt head (FEA, PET-CF) | factor of safety 4 at the shaft bore, > 10 elsewhere, 0.1 mm deflection; halve for layer adhesion. Print with ≥ 4 walls / 60 % infill |
| Tilt pod (FEA, ABS) | factor of safety > 8 including the 1.6 mm shell around the ESC bay, tongue tip moves 0.27 mm. Keep that shell at 4 perimeters |
| Pod on the wing | must be **bonded** to the glass skin over the whole grip: dry, the peak pressure (0.23 MPa) is at the foam's crush strength. Sleeve the two M3 through-bolts |
| Wing in hover | spar 7.6 ×, skin 9 × margin at one motor at full thrust; root pin 62 N |
| Rear pylon | wall and boom bond > 6 × margin; thrust pulls it up off the boom, so add a glass-tow wrap over the keel ends |

Not covered by calculation: a motor or ESC failure in hover (a tricopter cannot hover on two motors; the sim loses 3.8 m in the first second), and the tilt head's wobble frequency against the 1/rev of the props (depends on the servo's stiffness, which I do not have) → balance the props and do a tied-down run-up sweep at hover tilt before the first flight.

## Status & open items
- Printed parts are detailed (see above) but not yet test-printed or sliced for your printer; expect a fit iteration on the bearing seats, servo pocket and gear backlash (0.12 mm modelled).
- Servo, FC and connector sizes are from data sheets, not measured parts; check the KST X10 lugs, the Avatar GT mounting holes and the camera's side threads against the hardware before printing.
- Flutter and the 6-DOF sim were not re-run at 2.86 kg (the sim covers 2.6 and 3.0 kg). The dome is modelled as a plain hemisphere; optical distortion with the camera 5 mm behind its centre is not assessed.
- Foam-cutter G-code is set up for your cutter design (grblHAL, X/Y + Z/A towers, 1064 mm wire, 1000 x 200 mm travel). Wire power and kerf in `foamcut/machine.json` are starting values to replace after a test cut.
- Verify on the bench: tilt servo travel (≥ 160° at the servo for 0–105° at the motor), Matek `MatekH743-bdshot` firmware target, motor directions (front-left CCW, front-right CW from above), compass-motor calibration.
- Glide-test before relying on aft CG: the tail stays effective at low speed only with turbulator tape.
