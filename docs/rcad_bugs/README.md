# rCAD bug report (found on rcad 0.9.1, both still present in 0.13.0; Linux, `rcad run`)

Found while generating the VTOL model (about 3000 scripted calls) with the `rcad` on PATH, which is 0.9.1 from 2026-11-28. Re-tested on 2026-12-07 with `~/build/target-cache` (0.12.0) and `~/build/target-theme` (0.13.0): the union still hangs (stopped after 60 s), and `scaling_120.json` takes 28 s against 32 s on 0.9.1. Repro scripts: `python3 make_repros.py` writes them here.

## 1. Boolean union never returns (hang)

**Repro:** `rcad run union_hang.json`
**Expected:** step 57 (the union) finishes or fails with an error.
**Actual:** steps 1–56 succeed in under a second; step 57 does not return. Stopped by `timeout` after 150 s here, and after 60 minutes in the full build. The kernel worker sits at 100 % CPU, and it keeps running after `rcad run` itself is killed.

The script makes one 2.8 mm "cable" from 10 short solids that overlap at their ends: 5 axis-aligned extruded circles and 5 single-line sweeps of a circle along a slanted line (the profile circle is on an origin-offset plane, so it is not perpendicular to the path). The last step is one `boolean` `union` of all 10.

Likely trigger: tangent or nearly coincident cylindrical faces where the pieces overlap, some with sheared end caps. Related: several similar unions returned "the parts don't touch, so they can't be joined" although the solids overlap by 0.8 × radius.

**Wanted:** a time limit or iteration cap in the fuse that turns this into an error, so a script can continue; and the kernel worker should exit with its parent.

## 2. Build time grows with the square of the feature count in a Part Studio

**Repro:** `rcad run scaling_60.json`, `scaling_120.json`, `scaling_240.json` (N separate extruded circles, 3 calls each).

| Bodies | Calls | Wall time | CPU time |
|---|---|---|---|
| 60 | 180 | 10 s | 2.5 s |
| 120 | 360 | 32 s | 7.8 s |
| 240 | 720 | 121 s | 32 s |

Each call appears to rebuild every feature of the active studio and to return the full parts list, so the cost per call is proportional to the number of features. In the VTOL airframe studio (about 600 features with lofts and booleans on them) the build takes over 50 minutes; the same number of simple parts spread over 15 small studios builds in 4 minutes.

Wall time is also 3–4 × CPU time in these runs, so something waits besides the geometry kernel.

**Wanted, any of:**
- rebuild only from the changed feature onward (a feature appended at the end needs no rebuild of the earlier ones);
- a batch call, or a `run` flag, that defers the rebuild to the end of a group of calls;
- an option to leave the parts list out of each result.

## 3. Smaller things

- **`derived` feature:** every later call in that studio re-evaluates the whole source studio (57 s per step here).
- **`set_parts`:** one missing body makes the whole call fail, so none of the other parts in the list get their names or colours.
- **Mesh export drops a face of a mirrored body:** in the OBJ and STL of the airframe studio the starboard wing (a `mirror` of the port one) has no triangles on the wall of its 6 mm tunnel, while the port wing has 177 there and `classify_points` shows the tunnel exists on both sides.
- **STL export:** the wing lofts export with gaps ("Meshes with gaps here" warning), and parts are not separable in the STL; OBJ keeps one object per part.
- **Sweep along a multi-segment polyline** with segments shorter than about the profile radius fails with "the sweep produced invalid geometry".
- **FEA:** with `refine: true` the tilt pod asked for 6.5 million unknowns and ran out of memory; with a coarse mesh the 1.6 mm shell meshed with holes and the solver reported "not held well enough" instead of a meshing error.
