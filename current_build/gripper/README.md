# Spanner-inspired gripper (concept + CAD; print v4)

**Print v4:** `GripperSpannerHead_v4`, `GripperSpannerSlider_v4`, `GripperSpannerPinion_v4` and `GripperSpannerJaw_v2` (parts 8–11 in [`../README.md`](../README.md#parts-to-print-12)).

## At a glance (v4, 16 Dec 2026)

| | |
| --- | --- |
| How it works | One jaw is part of the head (fixed, a datum). The other jaw sits on a slider that runs in a 30° dovetail; a pinion on the gripper servo drives the slider's rack. Gap = `1 + 10 mm × servo angle (rad)` |
| Opening | **1.0 – 25.4 mm** over 140° of servo, 0.175 mm per degree |
| Pinion | module 1, **20 teeth**, R = 10 mm, pressed onto the SG90 spline |
| Grip force | 15.8 N at servo stall (after dovetail friction); a 5 g object needs far less |
| End stop | The head's closed +y end wall stops the slider 1.0 mm (5.7°) past full open, with the rack still meshed, so the slider can't fall out |
| Fixing | 2 × M2 × 10 bolts through the head, servo tabs and FrontPlate into the ArmFront posts |
| Checks | No interference over the whole stroke; meshed at all 141 steps; backlash 0.23 mm; contact ratio 1.77; every stress check passes (`gripper_v4_checks.txt`, [`sim/simulation_report.md`](sim/simulation_report.md)) |
| Video | [`renders/gripper_v4_demo.mp4`](renders/gripper_v4_demo.mp4): the whole arm, then the gripper being assembled and gripping 22 mm, 15 mm and 8 mm objects |

**Files here**

| File | What it does |
| --- | --- |
| `make_gripper_v4.py` | **Builds the v4 parts** into `../stl/` and writes `gripper_v4_checks.txt`. It reuses the v3 generators below in a frame shifted 2 mm |
| `make_head_v3.py`, `make_slider_v3.py`, `make_pinion_v3.py` | v3 generators, kept because v4 is built from them. Run on their own they rebuild the archived v3 parts in `old_data/` |
| `spanner_gripper.py` | The base geometry and parameters (`P`) every version starts from. On its own it writes the old v2 set: don't print that |
| `simulate.py` → `sim/` | Mechanism simulation (gear mesh, backlash, play, stresses) |
| `render_v4.py` → `renders/gripper_v4_vs_v3.png` | v3 vs v4 sections |
| `demo/gen_grip_v4.py` | Makes the demo video |

Sections 1–3 below are the design reasoning (useful for the report), 4–7 are how to print, fit and calibrate it, 8–9 are tests and risks, and 10 is how the design got from v1 to v4.

**Status: designed and checked in CAD only. Not yet printed or tested.** Nothing here
is a measured result. The trial tables in `08_tests/` are still empty.

![v3 vs v4](renders/gripper_v4_vs_v3.png)

(Older renders are in `old_data/other_designs/superseded_parts/spanner_gripper_v3/renders/`.)

## 1. The idea: what a spanner does well

| Spanner feature | Why it works on a spanner | How this gripper copies it |
| --- | --- | --- |
| **Fixed jaw is part of the handle** | One rigid reference face; only one part moves | The fixed jaw is printed as part of the head. It is a **datum**: one side of the object is always at the same place. |
| **Sliding jaw runs in a guided slot** | The moving jaw cannot twist, so the faces stay parallel | The moving jaw sits on a slider that runs in a **dovetail channel**. The channel holds it down and square. |
| **Worm + rack sets the jaw** | Fine, single-mesh adjustment | **One pinion and one rack.** A worm is not usable because the SG90 only turns about 180°. |
| **Pre-set size, then grip** | You roll the jaw to the nut size, then apply force | *(v1–v2 only)* Range presets by re-meshing the slider one tooth along. **Not possible since Head v3**: the closed channel end stops it. v4 gets the range from a bigger pinion instead. |
| **Parallel flat jaws, multi-flat contact (hex)** | Grips on flats, not corners | Flat parallel faces with a **90° V-groove** along each jaw. Round objects self-centre on 4 lines of contact. Shallow **serrations** near the tips add grip. |

## 2. Compared with the original rack-and-pinion gripper

The original drive is a 10-tooth gear (pitch radius about 4.5 mm, rack pitch 2.96 mm)
between two loose racks. Each rack carries one jaw. Nothing guides the racks apart from
the gear and the front plate.

| Item | Original (from the STLs) | Spanner gripper (from the CAD) |
| --- | --- | --- |
| Moving parts | gear + 2 racks + 2 jaws | pinion + 1 slider/jaw |
| Gear meshes in the backlash chain | 2 | 1 |
| Jaw guidance | none (racks rest on the plate) | 30° dovetail channel, 34 mm slider (v4; v3: 29 mm) |
| Jaw reference | both jaws float | fixed datum jaw |
| Opening per servo degree | 2 × 4.5 × π/180 ≈ 0.157 mm/° | v4: 10 × π/180 = **0.175 mm/°** (v3: 0.140) |
| Opening range | ≈ 18.8 mm over 120° | v4: **1.0 – 25.4 mm over 140°** (v3: 1.0 – 20.5 mm) |
| Ideal grip force at SG90 stall (≈0.18 N·m) | T/(2r) ≈ 20 N | T/r ≈ 18 N (v4; v3: 22 N); 15.8 N after dovetail friction (`sim/`) |
| Printed volume (100 % solid) | 5.2 cm³ + plate 1.1 cm³ | 14.3 cm³ + the **original plate, kept** |
| Changes to other parts | – | none. Uses 2 longer screws. |

**Costs of this design (state these in the trade-off section):**
- **Heavier:** about 9 cm³ more plastic. At 20 % infill that is roughly 5 g more at the end of the arm. Weigh the printed parts and recheck the arm 2 / swing servo load.
- **Not centred:** the grasp centre is at `y = 10.75 + gap/2` in plate coordinates. The arm axis is at `y = 17.5`. So the tool-centre offset is **`gap/2 − 6.75` mm** sideways. It is zero for a 13.5 mm object and −6.25 mm for a 1 mm gap. Kinematics must add this offset, or place objects against the fixed jaw (datum) side.
- **Wider:** 30 mm across, compared with 23.6 mm for the original jaws.
- **Longer (v2):** the jaw tips are 46.3 mm in front of the FrontPlate (v1: 38 mm), because the mechanism now sits on the real spline. The grasp point (TCP) is 39.3 mm in front of the plate.

## 3. Concepts considered (for the brief's "two concepts and a justified selection")

| | A. Worm-drive spanner (literal copy) | **B. Fixed jaw + pinion-driven sliding jaw (selected)** | C. Original symmetric rack-and-pinion with guides added |
| --- | --- | --- | --- |
| Holding without servo torque | yes (worm does not back-drive) | no (servo holds) | no |
| Works with the 180° SG90 | no: needs a continuous servo and position feedback | yes | yes |
| Speed | very slow | same as the original | same |
| Backlash | low | 1 mesh | 2 meshes |
| Centred grasp | no | no (fixed offset) | yes |
| Parts / complexity | high | 4 printed parts | 5 or more |

B keeps most of the spanner's benefits (datum jaw, guided slide, single mesh, presets) and
works with the supplied servo. C is the fallback if the sideways offset proves hard to
handle in kinematics.

## 3a. Simulation (`simulate.py` → `sim/`)

A rigid-body sweep runs from closed to fully open, 141 steps of 1°. At every step it checks:
- collisions between every pair of parts
- that the pinion is meshed, by turning it both ways until the teeth touch
- backlash
- how far the rack extends past the pinion
- slider lift and side play
- tooth, jaw and joint stresses at SG90 stall

**All 12 checks pass.** See [`sim/simulation_report.md`](sim/simulation_report.md),
`sim/simulation_plots.png` and the animation `sim/spanner_open_close.gif`.

The first run **failed** the slider-capture check. With the original 15° dovetail and
0.3 mm clearance, the slider could lift about 1.1 mm. The dovetail was changed to 30°
with 0.2 mm clearance, which brings lift play down to 0.38 mm. These figures are for rigid
nominal geometry; they are not a substitute for printed trials.

## 4. Parts and bill of materials

| File (`current_build/stl/`) | Qty | Print orientation | Notes |
| --- | --- | --- | --- |
| `GripperSpannerHead_v4.stl` (made by `make_gripper_v4.py`) | 1 | plinth face (the face that sits on the servo tabs) on the bed | no supports (the plinth pockets bridge ≤ 10 mm); 3 perimeters |
| `GripperSpannerSlider_v4.stl` (made by `make_gripper_v4.py`) | 1 | bottom face on the bed (the fin grows up from the slant, no supports) | teeth stand vertical; 100 % infill |
| `GripperSpannerJaw_v2.stl` | 1 | **jaw face down** (rotate in the slicer) | no supports |
| `GripperSpannerPinion_v4.stl` (20 teeth, spline socket from the supplied `GripperGear`, made by `make_gripper_v4.py`) | 1 | flat | 100 % infill; 0.12 mm layers if you can |
| Original `FrontPlate` | 1 | – | unchanged |
| M2 × 10 bolts (M2 × 10–12; the supplied SG90 tab screws are too short) | 2 | – | through the head counterbores (Ø2.8), servo tabs and FrontPlate, threaded into the ArmFront posts |
| M2 × 8 screw | 1 | – | jaw to slider (self-tapping into a 1.6 mm pilot hole) |
| SG90 horn screw (supplied) | 1 | – | holds the pinion on the spline |

The servo horns supplied with the SG90s are not used on the gripper: the pinion goes straight onto the spline, as the supplied `GripperGear` does. Keep a single-arm horn spare. If the printed spline bore is too loose, trim a horn to its hub and glue it into the pinion's bore instead.

Gear (v4): module 1, 20 teeth, 20° pressure angle, 0.15 mm backlash per side (v3: 16 teeth). The CAD sweep
shows **zero interference** between any two parts across the full stroke (`gripper_v4_checks.txt`, `sim/`).

## 5. Before printing: measure these on your arm

The script uses a model of the SG90. Measure the real arm and change `P` in
`spanner_gripper.py` if any value is different:

1. **Which end of the window the servo shaft is at.** Default: the shaft is toward the
   high-y end, at `(-10, 22.85)`, 5.35 mm from the window centre. If it is at the other
   end, run `python3 spanner_gripper.py --shaft-low`. This writes a mirrored set named `*_shaftlow.stl`.
2. **`boss_top`:** height of the top of the servo's round boss (where the spline starts) above the FrontPlate's front face, with the servo tabs on the plate (default 10.8 mm, from the datasheet). Measure it with calipers. If it is different, change `boss_top` and regenerate: the whole mechanism moves with it.
3. **`spline_d`:** size of the pinion bore for a press fit on the spline (default 4.7 mm). Print the pinion first as a test.

```
pip install manifold3d trimesh numpy matplotlib
python3 spanner_gripper.py --check   # interference sweep only
python3 make_gripper_v4.py           # regenerate Head/Slider/Pinion v4 into ../stl/ + gripper_v4_checks.txt
python3 render_v4.py                 # renders/gripper_v4_vs_v3.png
python3 simulate.py                  # v4 motion + statics check -> sim/  (~30 s)
# spanner_gripper.py on its own writes the old v2 set: don't print it
```

## 6. Assembly

1. Hold the FrontPlate on the ArmFront end. Push the gripper servo in case-first through the plate window into the ArmFront bay. The tabs end up on the plate's front face, and the wire comes out at the shaft end inside the bay (as in the supplied build).
2. Put the head on (plinth onto the tabs, case through its window). Drive the two M2 × 10 bolts down the counterbores through head, tab and plate into the ArmFront posts. Fit these screws **before** the pinion, because the pinion covers one of them.
3. Slide the slider into the channel from the **−y (fixed-jaw) end**, teeth toward the shaft. Since Head v3 the +y end is closed.
4. Command the servo to the calibrated **CLOSED** angle. Press the pinion onto the spline
   so the jaw gap is about 1 mm, then fit the horn screw.
5. Push the jaw's tenon into the slider socket and fit the M2 × 8 screw.
6. Sweep CLOSED to OPEN slowly while watching the servo current. Fix any binding first:
   ease the dovetail with fine sandpaper.

**Range preset (the spanner adjustment): no longer used.** Head v3 and v4 close the channel end so the slider can't run out. That also stops the slider being moved a tooth further open. v4 gets the larger range from the bigger pinion instead (1.0 – 25.4 mm).

## 7. Firmware and calibration (agree with the firmware/kinematics owners)

- Gap in mm = `gap_closed + 0.1745 × (θ − θ_closed)` (v4, R = 10 mm; v3 was 0.1396). Calibrate `θ_closed` and the slope
  with a vernier caliper at 3 or more angles, and record them in `04_hardware/calibration_table.csv`.
- Set the firmware OPEN limit about 5° short of the end wall (the wall is 5.7° past full open in v4).
- To grip, command `gap = object width − 1.0 mm` (a light squeeze), not full closure. This limits stall current and protects the object.
- Lateral tool-centre offset = `gap/2 − 6.75` mm (see section 2).

## 8. Suggested requirements and tests (fill in with measured data)

| ID | Requirement | Method |
| --- | --- | --- |
| GRIP-01 | Opening range of at least 18 mm, measured with calipers | 5 angles, 3 repeats |
| GRIP-02 | Jaw faces parallel within 0.5 mm over 20 mm | feeler gauge at the jaw root and tip |
| GRIP-03 | Backlash at the jaw ≤ 0.5 mm (original: measure) | reverse direction at the same command, use a caliper |
| GRIP-04 | At least 5 of 5 transfers per object, for 2 objects, with no slip or damage | `08_tests/gripper_trials.csv`, original vs spanner |
| GRIP-05 | Same object placement repeatable within ±1 mm using the datum jaw | place, photograph against a grid, 5 trials |

## 9. Known risks and limits

- SG90 position and shaft height are modelled, not measured (see section 5).
- The dovetail clearance is 0.2 mm: tight for FDM. Print the slider first and test it in the head. If it binds, ease it with sandpaper or scale the slider 98 % in x. Rerun the simulation if you change `slide_clear`.
- The end wall stops the slider at full open and the jaws stop each other at closed, but the servo will stall against either. The firmware limits (`build_guide/README.md` step 10b) must stop it short of both.
- If the object or table is hit, the head's fixed jaw takes the load through the two M2 screws. Check the screws after a crash.

## 10. Version history

How the gripper got from v1 to v4. Numbers in the v2 and v3 notes are for the 16-tooth pinion. The superseded parts are in `old_data/other_designs/superseded_parts/`.

### v4 (16 Dec 2026): opens 5 mm wider

The jaw only opened to 20.5 mm, and Head v3's end wall (rightly) blocks the old "move the slider one tooth" preset. The gap is `1 + R × servo angle`, so v4 uses a **bigger pinion: m1, 20 teeth, R = 10 mm** (v3: 16 teeth, R = 8 mm). Over the same 140° the gap is now **1.0 – 25.4 mm** (0.175 mm/°), and it still closes to 1 mm. The slider and dovetail sit 2 mm further from the shaft so the rack meshes with the bigger pinion. The slider's rack is 34 mm long (was 29 mm), and the head is 5 mm longer at each end. Head v3's end wall, fin slot and 2.8 mm screw holes are all kept. `make_gripper_v4.py` builds the parts by running the v3 generators in a frame shifted 2 mm; checks are in `gripper_v4_checks.txt`.

Checks: no interference between any parts over the whole stroke. The end wall stops the slider 1.0 mm past full open with the rack still meshed (3.7 mm past the mesh point). The slider slides in from the −y end, and the fin still blocks lifting and sideways escape. `simulate.py` (now v4): meshed at all 141 steps, 0.23 mm backlash, contact ratio 1.77, every stress check passes. Whole arm (`../build_guide/`): fit check OK; all 10 pick-and-place tasks pass. **Trade-off:** grip force at stall is 15.8 N (v3: 19.7 N), still far above what a 5 g object needs. Head, slider and pinion together are 4.6 g heavier if printed solid (less at the print settings), and servo load is up 1–2 %. Comparison: `renders/gripper_v4_vs_v3.png`. Demo video: `renders/gripper_v4_demo.mp4` (made by `demo/gen_grip_v4.py`).

The v3 parts and their evidence (renders, checks, video named below) are in `old_data/other_designs/superseded_parts/spanner_gripper_v3/`.

### Slider v3 (9 Dec 2026, group's idea): fin stops the slider escaping sideways

The dovetail holds the slider only on its +x side; on the rack (−x) side nothing holds it, so if the dovetail's thin lip bends the slider can shift toward the pinion, lift and come out. `make_slider_v3.py` adds a **1.2 mm fin standing up from the slider's slanted face**, running in a **slot cut up into Head v3's slanted wall** (0.25 mm clearance; the wall is raised to z 10 outside the jaw's path so the slot has a 2.5 mm roof). The fin hooks behind the slot's inner lip: the slider can't move sideways off the dovetail, and the dovetail and slot roof stop it lifting (checks: `slider_v3_checks.txt`, section: `renders/slider_v3_section.png`). An earlier version also had a flange under the pinion; it was removed because there is little or no room under the real pinion. Slider v3 only fits Head v3. Jaw v2 and pinion v3 unchanged; +0.15 g.

### Head v3 (9 Dec 2026): end wall stops the slider falling out

On the build the moving finger fell off because the **slider slid out of the open +y end of the channel**. In v2 the channel is open at both ends and the slider's front is only 1.0 mm from the end at full open, with the rack ~1.4 teeth past the pinion: any over-travel (pinion on the wrong spline tooth, uncalibrated firmware limits) runs the rack off the pinion and the slider is free. `make_head_v3.py` adds a **2 mm end wall** at the +y end. The slider now stops 1.0 mm (~7° of servo) past full open with the rack still meshed (3.5 mm past the mesh point), and it goes in from the **−y (fixed-jaw) end**. Slider, jaw and pinion v3 are unchanged; Head v2 is in `old_data/other_designs/superseded_parts/`. Then calibrate the gripper limits (`build_guide/README.md` step 10b). Section: `renders/head_v3_end_wall.png`. Demo video (CAD animation): `renders/gripper_head_v3_demo.mp4`, made by `demo/`.

### v2: fits the real SG90 stack

v1 assumed the servo case stuck out only 2.3 mm past the FrontPlate and put the head's base flat on the plate. On the real arm (measured from the supplied `ArmFront` and `FrontPlate` slots and the SG90 datasheets), the case passes **through** the FrontPlate window and the servo **tabs sit on the plate's front face**. Above them: the case top is at 6.8 mm, the round boss reaches 10.8 mm and the spline about 13.5 mm. So the v1 head base sat where the tabs are, and the v1 pinion was ~8 mm below the spline. v1 can't be assembled.

v2 (`GripperSpanner*_v2.stl`, made by `spanner_gripper.py` with no flags) keeps the v1 mechanism exactly and lifts it **8.3 mm**, so the pinion sits on the spline just above the boss. The head stands on a **plinth that rests on the servo tabs**: the case and boss pass through the plinth window, and the plinth is hollowed from underneath with 2.4 mm walls. The two head screws are **counterbored** and go through 1.5 mm of head, the 2.5 mm tab and the 2 mm plate into the 3 mm ArmFront post. **Build note (Dec 2026):** the supplied SG90 tab screws were too short for this stack and the holes too tight, so Head v3 opens the holes to Ø2.8 and the parts list now calls for **2 × M2 × 10 bolts** (M2 × 12 also fits: the space under the posts is clear). Every v2 dimension, assembly step and wire path is checked in `../build_guide/fit_check.py`. The mechanism (sections 1–3a above) is unchanged from v1.
