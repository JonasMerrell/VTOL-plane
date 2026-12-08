# VTOL plane v0.3: independent design review

Date: 2026-12-06. Reviewed against `design/params.json` v0.3, `design/mass_cg.py` / `out_mass_cg.json`,
`cad/build_airframe.py` (+ `.script.json`, `fuselage_sections.json`), all `analysis/out_*.json`, `sim/out_sim.json`,
`sim/vtol_starter.param`, `foamcut/gcode/report.json` + `setup_sheet.txt`, `data/*.json`.
No project files were changed. The cross-check script is in the session scratchpad, and its numbers are quoted below.
Axes follow the project: x is measured aft from the wing-root LE, z is up, units are mm.

Ground line used below: the front skid bow is at z=-111 (y=±150, x=-150) and the ventral skid at z=-100 (x≈855),
so ground z(x) = -111 + 11·(x+150)/1005.

---

## CRITICAL: fix before cutting foam or a first hover

### C1. The front props hit the ground when the tilt is below about 12°
- CAD: the pivot is at (x=-110, z=0). The prop plane is 74 mm ahead of the pivot, R=127, so at 0° tilt the tip reaches z=-127 at x=-184. The ground there is at z=-111.4.
- Sweep of the lowest prop point above ground: 0° gives **-15.6 mm**, 5° gives -8.6, 10° gives -0.6, 15° gives +8.2, 20° gives +17.8.
- ArduPilot sends tilt servos to forward flight in the FW modes, including on the ground when disarmed. A blade that stops pointing down gets driven into the ground and stalls the servo.
- Fix: lower the skid bow by ≥30 mm (feet at z≈-145, track 300), or raise the pivot. Test it by commanding the servos through 0-110° on the ground.

### C2. The battery pocket has zero clearance
- `foamcut/config.py` has battery_bay `w 70, clearance 0.0`. `report.json` gives `pocket_at_bay_w_floor_roof [70.0,…]` and `margins_mm.width 0.0`.
- The 21700 packs are 70 mm wide before shrink wrap, and the pocket gets an inner glass layer on top. `params.json` assumes `inner_w 76`.
- Fix: set clearance to 3 (a 76 mm pocket), then re-run `foamcut/build.py` and check the `min_floor_slice_at_plug_edge` and corner walls.

### C3. The tilt head cannot be built as modelled
- The ESC and the tilt servo overlap. The servo box is at x -82..-46, z ±15, y NY±5. The ESC box is at x -62..-25, z ±3, y NY±7.25. That is **16 mm of overlap**.
- `tests/check_cad_fit.py` does not check anything inside the nacelles, so it misses this.
- `params.json` says "direct drive", but the KST X10 spline is at x≈-74 or -54. The pivot is at -110 and sits ahead of the nacelle nose (-92), so a linkage or gear is needed.
- The servo torque sources disagree:
  - `out_structures.json` → nacelle.tilt_servo asks for **≥2.2 N·m (~23 kg·cm)** of stall torque.
  - `out_sim.json` → servo_sizing gives 7.9 kg·cm peak at e=45 mm and 2.7 kg·cm at e=0.
  - The X10 is rated 10.8 kg·cm at **8.4 V**. The H743-WING V3 servo rail is jumper-selected and tops out at about 7.2 V (verify), which means roughly 9.5 kg·cm.
- Fix:
  - Design the tilt head in CAD: shaft on 2× MR105 bearings, plus a servo coaxial with the shaft or a 2:1 gear.
  - Move the ESC to x≈-45..-8.
  - Choose either a servo of ≥20 kg·cm at 7.2 V, or a justified gyro-rate limit, and record the decision in params.

### C4. No current limit, while the full-throttle hover draw exceeds the pack and connector ratings
- `out_propulsion.json` current_budget, 6S2P P50B at 90 % SOC: full-hover-throttle draw is **139 A**. That is 70 A per cell against a 60 A rating, ok_cell_current=0, and above the XT90's 90 A continuous rating.
- The P45B pack is limited to 90 A.
- The param file has `Q_M_BAT_CURR_MAX,0`.
- Fix:
  - Set `Q_M_BAT_CURR_MAX` to 90 for 6S2P and 120 for 6S3P.
  - Add `BATT_..._MAX` checks.
  - Keep `Q_TILT_MAX 60`.

### C5. The ELRS "vertical" antenna is the lowest point of the aircraft
- CAD: the antenna runs from z -125 to -60 at x=244. The ground there is at **-106.7**, so the antenna sits 18 mm below the skid line.
- It will be the first thing to touch down on every landing, which means link loss.
- Fix: fit it horizontally along the belly, or fit both antennas in a V on the upper aft pod or the fin root.

---

## SHOULD-FIX

### S1. Analyses run on outdated layouts
| Output | Stale assumption | Current |
|---|---|---|
| `sim/out_sim.json` | battery x=-220, point-mass CG **-20 mm**; front thrust line **45 mm ahead of the pivot** (hover split 31/31/39 %); Iyy 0.176; tilt range 0..100 | battery at -28, CG 63, e=0 in CAD (split 33/33/33); aero Iyy 0.120; 0..110 |
| `out_structures.json` fuselage | hover xcg **4.9 / -26.9 mm**, rear share 0.22 / 0.16; battery bulkheads at x=-300/-110 | xcg 63, rear share 0.333; bulkheads at -136/106 |
| `out_structures.json` spar_arrangement / REC | "12x10 to 450, **8x6** outer 380-680" | 10x8 at 360-700 (the "CAD-mod" row exists: MS 2.17, tip 24.6 mm, but it is not the reported one) |
| `out_structures_tail.json` | "two fins at the stab tips" | single top fin + 95 mm ventral |
| `out_aero.json` | m_empty 1.54, x_battery 18 / 33 mm; nacelle -170..-20; ventral 66 mm tall | 1.458 kg, -28 / 2 mm; nacelle -92..235; ventral 95 mm |
| propulsion/mission | empty 1.70 kg → AUW 2.52 kg (6S2P) | mass_cg: 2.358 kg (conservative, acceptable) |
| `build_airframe.py` comments | "4-in-1 ESC in the fuselage", "landing leg", "Rear prop disc (10in…)" | singles in nacelles, skids, 12" |

Fix: have every script import `design/mass_cg.py`, then re-run the sim (e=0, real inertia), `structures_fuselage`, `structures_tail` and the wing summary. Also note that `cad/VTOL Plane.json` (22:54) is older than the script (23:11) and `cad/build.log` is empty, so the fit test runs on an outdated document.

### S2. Level top speed exceeds the structural V_D
- Propulsion gives vmax_sustained of **50-54 m/s** (CD0 0.033: 50.2).
- Structures uses V_D = 42 m/s, and aeroelastic requirement_V is 50.4.
- The TN4197 flutter speed is 72.5 m/s (1x80), so flutter is acceptable, but the strength cases are not.
- Fix: either cap `THR_MAX` at about 75 % in FW modes, or set V_D to 58 m/s and re-run the 6 g/V_D cases.

### S3. The GPS/compass sits over the power path
- The GPS is at x=150, z=33. The FC with its built-in PDB/current sensor is at x 95..149, z -18..-5, so the compass is about 40 mm above 20-30 A in hover and 139 A peak.
- `mass_cg.py` puts the GPS at **x=-40**, while the CAD and params put it at 150.
- Fix: route the pack through a separate PDB or current sensor at the front of the bay, and keep only signal wiring at the FC. Otherwise move the GPS ≥120 mm from the power wiring, for example onto a new aft hatch at x≈250. Run COMPASS_MOT.

### S4. No access to the avionics, and no cooling
- The only hatch spans x -215..-5. The FC (95..149, USB/SD), airspeed sensor (175..198), RX (232..256), VTX (-300..-266) and rear ESC (335..372) are sealed inside the glass shell.
- The VTX sits in an insulated XPS nose and will thermal-throttle on the ground.
- The nacelle ESCs (≈18-21 A hover, 50 A peak) and the rear ESC are in closed volumes.
- Fix:
  - Add a top hatch at x≈75..260, with the GPS mounted on it.
  - Give the VTX a NACA inlet and outlet, with its heatsink against the skin.
  - Vent the nacelle and tail-cone ESCs into the prop wash.

### S5. Gap between the wing root and the fuselage
- The root rib is at y=46. The fuselage half-width at z=0 is 46.6 at x=0 (0.6 mm interference), but it narrows to 43.8, 42.3 and **40.2** at x=180, 200 and 230. That leaves a 2-6 mm slot at the root TE, and the root rib no longer bears on the fuselage aft of x≈150.
- Fix: keep the pod at 92-94 mm wide to x≈240 (station 150 moves to 240), or add a printed root fairing.

### S6. Conflicts in the spar and assembly
- `setup_sheet.txt` says to glue the 12 mm tube into a slot that runs out through the skin. `params.json` and the nacelle saddle (12.2 mm bore) say the panels **slide on**.
- `out_structures_wing.outer_tube_sleeve` gives a radial gap of **0.0 mm** between the 10x8 tube and the 12x10 bore.
- The foam over the outer slot is only 0.9 mm (report warning).
- Fix: glue a 14x12 sleeve or tube into each panel slot for the slide-on joint, specify the 10x8 fit (measure the ID and sand), and accept or fix the 0.9 mm foam.

### S7. Param file does not match the hardware
- `ARSPD_TYPE,1` (MS4525) is wrong for the Matek ASPD-DLVR, which is **9** (DLVR-10in). The comment "8 = DLVR" is also wrong, because 8 is DroneCAN.
- The voltage and failsafe settings are for Li-ion only. On LiPo, `BATT_LOW_VOLT 19.2` (3.2 V/cell) is far too low. Ship one param set per pack.
- `BATT_CAPACITY 9000` is the P45B figure. `mass_cg` and the propulsion choice use P50B, which is 10000.
- `SERVO7/8` at 1000-2000 µs must give 0-110°. Check the X10 travel, since about 900-2100 µs may be needed.
- There are no SERIALn settings for CRSF (23), GPS, or MSP DisplayPort for the Walksnail OSD (42/OSD_TYPE 5).
- `AIRSPEED_MAX 36` equals the 35.8 m/s requirement. Raise it to 40.

### S8. Prop-to-nacelle clearance at maximum tilt
- At 110° tilt the prop comes within **6.1 mm** of the nacelle top at x≈35. It is 18.6 mm at 105° and 30.8 mm at 100°.
- Fix: lower the nacelle crown aft of the LE, or limit the tilt to 105° and set `Q_TILT_YAW_ANGLE 15`.

### S9. Low-speed stability depends on the turbulators
- `out_aero.json` neutral_point.15ms: x_np 71.2 mm, SM **4.3 %** with an untripped tail. Tripped, it is 95.3 mm (17 %).
- `params.cg_range_x` allows up to 77 mm.
- Fix: the zig-zag tape is mandatory. Keep the aft limit at 70 mm until a glide test.

### S10. CG depends on placing each battery exactly
- The CG target is met only when each pack sits at its own mark. If a pack goes on the wrong mark, the CG moves to 48 mm (6S3P at the 6S2P mark), 75 mm (6S2P at the 6S3P mark) or 69 mm (LiPo 5000 at the 6S2P mark).
- Fix: printed end-stops for each pack type, and a pre-flight CG check on the skid.

---

## NICE-TO-HAVE
- `mass_cg.py` positions differ from the CAD: airspeed sensor 100 vs 186, RX 212 vs 244, GPS -40 vs 150. That moves the CG about 1.5 mm aft.
- The 90 g wiring allowance is probably about 120-130 g: 14 AWG × 2 m to the nacelles is about 44 g, plus tail and servo leads. The 240 g margin against 2.6 kg covers it.
- The slide-on panels need wing-root disconnects: about 50 A power plus 3 signals each (tilt servo, aileron, DShot).
- The hatch split at z=2 passes through the spar and pin bores. Drill those bores after the lid is re-glued, and bond in the PA-CF saddles.
- The ELRS antennas are 56 mm ahead of the CF boom, and the spar shadows them toward the front. A fin-mounted or wing-mounted dipole would give a cleaner pattern.
- Losing the rear motor in hover tips the aircraft 45° in 0.48 s (sim). This is inherent to a tricopter and should be accepted knowingly.
- At 0° dihedral the spiral mode doubles in 18.7 s; 1° gives 32 s. This is acceptable with ArduPilot.
- AM32 cannot park the rear prop fore-aft, so plan for a random stop: about 1.0 N and 37 W of drag at 36 m/s (`out_aero.json`).
- The airframe document is kept locally (`cad/VTOL Plane.json`), whereas the machine notes say rCAD documents should live on the rCAD server.
- `check_cad_fit.py` should also cover the nacelle internals and the swept volume of the props from 0 to 110° against the ground, nacelle and wing.

---

## Resolution (v0.4)

| Review item | Resolution |
|---|---|
| C1 front props hit the ground below ~12° tilt | Skid bow feet lowered to z = −152, ventral skid to z = −113 → prop tip (z −127 at x −184) clears the ground line (bow bottom z −155 → skid z −113) at 0° tilt by ~29 mm. |
| C2 battery pocket zero clearance | Fuselage bay sections widened to 98 mm; foam pocket 76 mm (3 mm/side). |
| C3 tilt head unbuildable / servo torque | ESC moved to x −45…−8; KST X10 drives the 5 mm shaft (2× 695 bearings) through a 1.5:1 m1.5 spur pair (z16/z24, 6 mm face, 27 MPa Lewis vs ~60 PA-CF). 12 kg·cm at the pivot vs 6.9 kg·cm worst case (sim incl. gyro at Q_A_RATE limits); thrust line through the pivot. Servo must be set for ≥160° travel. |
| C4 no current cap | Q_M_BAT_CURR_MAX 120 (6S2P P50B) / 90 (P45B) / 135 (6S3P); ≥1.92× hover share kept at 20 % SoC. |
| C5 ELRS antenna lowest point | Vertical ELRS antenna now points up from the aft pod top (x 205); horizontal one out the starboard side. |
| S1 stale layouts in analyses | Sim, structures, mission now import `design/mass_cg.py`; all rerun on the v0.4 layout. |
| S2 Vmax vs dive speed | Structures re-checked at a 58 m/s dive (holds; load factor is the limit) → THR_MAX 55 (~40 m/s level), AIRSPEED_MAX 40, PTCH_RATE_MAX 60. |
| S3 GPS near power | GPS moved to a 40 mm mast on the new avionics hatch (x 235); twist all power leads; compass-motor calibration. |
| S4 access / cooling | Second (avionics) hatch x 80…262. Vents (NACA inlet for the VTX, ESC exits into the prop wash) still to be added in the printed-part detail design. |
| S5 wing-root gap | Fuselage kept 92–98 mm wide back to x = 250. |
| S6 wing joint | Slide-on: 14×12 sleeve bonded in each panel on the 12×10 tube; 10×8 outer tube snug in the 10 mm bore; glass strip over the outer slot. |
| S7 param file | ARSPD_TYPE 9, BATT_CAPACITY 10000, serial ports per the MatekH743 hwdef, AIRSPEED_MAX 40, LiPo variant file. |
| S8 prop vs nacelle at 110° | Tilt range limited to 0–105°, Q_TILT_YAW_ANGLE 15, weathervaning on. |
| S9 low-speed tail | Turbulator tape mandatory; CG ≤ 70 until glide-tested. |
| S10 CG per pack | Printed spacer per pack type; positions in `design/out_mass_cg.json`. |

## v0.5: printed parts detailed (2026-12-07)

The printed parts are now real geometry instead of envelopes (see "Printed parts" in the README). What changed as a result:

| Item | Before | Now |
|---|---|---|
| Tilt drive | separate z24 gear on the shaft, torque through the shaft | gear sector is part of the tilt head; the shaft is only a pivot pin |
| Nacelle | one revolved shell, 40 mm diameter | tilt pod (58 x 44 mm oval at the servo, needed to enclose the KST X10 with its output axis along the tilt axis) + thin tail fairing |
| Nacelle + tilt mass | 100 g estimate | 212 g from CAD volumes (2 walls, 10 % infill) |
| Empty mass / AUW 6S2P / 6S3P | 1527 / 2427 / 2877 g | 1639 / 2539 / 2989 g |
| Battery position for CG 63 (6S2P / 6S3P) | -30.8 / +0.4 | -18.9 / +8.4 (6S3P ends 1.6 mm from the aft bulkhead) |
| Endurance at 22 m/s (realistic) | 68 / 101 min | 67 / 100 min |
| Tail servos | one block that intersected the stabiliser | elevator servo on the tail mount under the stab, rudder servo flat in the fin |

Re-run on the new masses: `mission_sim.py`, `structures_all.py --skip-flutter` (same pass/fail as v0.4; the only negative margins are the rejected options). The 6-DOF sim already covers 2.6 and 3.0 kg. The tilt head was checked against the pod at 105 deg tilt, and both battery envelopes against the shell, spar, pin and bulkheads, with `classify_points` on the built model.

Not re-run: flutter (nacelle mass per side went from 0.20 to 0.25 kg, ahead of the elastic axis, which is the favourable direction) and the aero drag build-up (the wider pod adds roughly 1 % to the drag area).

## v0.6: VTOL strength check on the as-built parts (2026-12-07)

- Loads raised to the real maximum static thrust (front 2.50 kgf, rear 2.70 kgf; was 1.8 kgf) in `structures_common.py`, used by the wing, fuselage and nacelle scripts.
- `structures_nacelle.py` rewritten for the v0.5 hardware (it still described the v0.3 saddle, MR105 bearings and a 2:1 gear). New checks: gear z16/z24, shaft and 695 bearings, tilt head, pod tongue, ESC-bay shell, pod-to-wing grip, rear pylon, tilt-axis wobble mode.
- Sim corrected to the 1.5:1 gear (it assumed 2:1) and to the new mass item names, then re-run. Tilt servo margin on the worst transient drops from 2.3 to 1.75 at 7.2 V; 2.1 at 8.4 V.
- FEA in rCAD (scratch copy of the model, not saved to the server): tilt head and tilt pod at ultimate loads, solid isotropic material. The pod only meshes properly at 1.5 mm elements because of the 1.6 mm shell around the ESC bay.
- Actions from the check: 8.4 V BEC for the tilt servos, metal pinion, bond the pods to the wing skin, sleeve the through-bolts, glass wrap on the pylon keel, tied-down run-up sweep.
- No geometry was changed.

## v0.7: every wire, screw and electrical part modelled (2026-12-07)

Jonas: 6S2P 21700 pack; prints in PET-CF, ABS, TPU; aluminium on a 3-axis mill; 2-axis gimbal for the camera; STEP models of the Avatar GT VTX, the HD Pro camera and a motor family supplied.

What the detailed model and `tests/check_harness.py` found, and what changed:

| Finding | Change |
|---|---|
| Front motor screws cannot be reached once the head is on the pod (the tongue is behind them) | motor goes on the head first; the head comes off by pushing the shaft out (set screws reachable from below). Screw heads recessed 2.5 mm so M3x8 gives 4.5 mm in the motor |
| Rear motor screws were under the motor, over the boom, inside a bonded pylon | separate 3 mm aluminium motor plate: motor on the plate from below on the bench, plate onto the pylon with 2 M3 from above; pylon top lengthened to 60 mm |
| The pinion could not be fitted: its pocket was closed on all sides | side window in the pod with a printed gear cover (2 M2), pinion screw reachable through a hole in the cover |
| Tilt servo had a body pocket but no lug seat or screws | lug slot, 2 M2 from the inboard window |
| GPS mast screws were under the GPS tray | flange enlarged, screws moved to y = +-16 outside the tray, ply backing plates with nuts inside the hatch |
| Fin passed through the stabiliser; stab overlapped the boom by 3 mm | fin stands on the stab with a ply tongue through it into the tail mount; boom groove in the stab |
| Tail boom was a solid rod in the model | bored to 16 x 14; servo leads run inside and leave through a 6 mm hole on the port side at x = 764 |
| Wing root overlapped the fuselage wall | seats cut in the fuselage sides and the avionics hatch |
| No path for any wire in the wing | two tunnels in each core (12 mm ahead of the spar, 6 mm behind), feed bore to the nacelle, slot in the fuselage side for the pigtails |
| Wires through the spar, the locating pin, the FC standoffs, the receiver, the tilt pod | rerouted (under the spar, along the tray edges, through enlarged ports) |
| Airspeed sensor in the fuselage, pitot on a removable wing | sensor moved into the starboard wing next to the pitot; 4-wire I2C through the root connector |
| Hatches, wings, FC, VTX had no fastening | hatch tongue + one M3 nylon screw each; one M3 wing bolt per side from inside; FC on TPU standoffs; VTX on a sled held by 2 M3 |
| Camera fixed in the nose | 2-axis servo gimbal on the nose top; nose closed; VTX antennas moved aft |

Mass: the modelled wiring (9.6 m), connectors, fasteners, ply hard points, the heavier GT VTX and the gimbal add about 300 g. Empty 1935 g, 2.84 kg with the 6S2P pack, battery centre at x = -9.4. `params.json` design mass 2.8 kg, maximum 3.3 kg; mission and structures re-run (`mission_sim.py`, `structures_all.py --skip-flutter`). Not re-run: flutter, the 6-DOF sim (it covers 2.6 and 3.0 kg), the aero build-up (gimbal drag not included).

Not modelled as geometry: the copper inside connectors, heat-shrink, cable ties, tape hinges, epoxy fillets (listed as joints in `docs/wiring_and_fasteners.md`). Servo and FC dimensions are from data sheets, not measured parts.

## v0.8: camera gimbal moved into a clear nose dome (2026-12-08)

Jonas asked for the camera in a clear half-sphere dome at the front instead of on top of the nose.

- The foam nose is cut off at x = -326. A printed nose ring fairs the fuselage section into a 65 mm circle and carries a bought 60 mm clear hemisphere in a rebate.
- Pan frame (a rectangular hoop around the camera) on two M2 pivot screws through the ring, top and bottom. Tilt as before: cradle on a sub-micro servo in the frame.
- The pan servo cannot sit on the pan axis (27 mm of servo does not fit above or below the camera sphere inside a 74 mm nose), so it stands on a shelf behind and drives the frame through a 48 mm pushrod on 10 mm arms: about +-50 deg of pan.
- Ring, dome, gimbal, pan servo and shelf form one module that comes off with two M3 screws through the fuselage sides, so every gimbal screw is done on the bench.
- VTX and sled moved 45 mm aft to clear the pan servo; nose floor shortened; MIPI cable 140 mm.
- Mass: empty 1957 g, 2.86 kg with the 6S2P pack; battery centre x = -1.6. No external gimbal drag any more.
