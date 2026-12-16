# current_build: D6, the arm the group is building

**This folder is the current build. Everything else that is CAD lives in [`old_data/`](../old_data/README.md) and is history: don't print, simulate or make videos from it.**

**D6 = spanner gripper (Head/Slider/Pinion v4, Jaw v2) + swing counterweight with twist lock + wide base.** D6 confirmed 26 Nov 2026; gripper v4 16 Dec 2026. Everything the group builds, tests and reports on starts from this folder.

## Parts to print: `stl/` (12 parts)

| # | Part | Status |
| --- | --- | --- |
| 1 | `Foot_v2_wide.stl` | new (wide base around the supplied foot) |
| 2 | `Swing_v4_counterweight_twistlock.stl` | new (supplied swing + counterweight pocket + horn lock + 4 twist-lock hooks, 9 Dec 2026). `Swing_v3_counterweight_hornlock.stl` is kept here as its source and for the sim model: don't print it |
| 3 | `Swing_v2_counterweight_lid.stl` | new |
| 4 | `ArmSpring.stl` | supplied, unchanged (link 1) |
| 5 | `Arm.stl` | supplied, unchanged (link 2) |
| 6 | `ArmFront.stl` | supplied, unchanged |
| 7 | `FrontPlate.stl` | supplied, unchanged |
| 8 | `GripperSpannerHead_v4.stl` | new (16 Dec 2026): Head v3 (closed channel end, fin slot, 2.8 mm screw holes) rebuilt for the v4 stroke: channel 2 mm further from the shaft, 5 mm longer at each end |
| 9 | `GripperSpannerSlider_v4.stl` | new (16 Dec 2026): Slider v3 (with fin) with a 34 mm rack (was 29 mm). Fits Head v4 only |
| 10 | `GripperSpannerJaw_v2.stl` | new, unchanged in v4 |
| 11 | `GripperSpannerPinion_v4.stl` | new (16 Dec 2026): 20 teeth (was 16), 22 mm across the tips, SG90 spline socket as v3. **Opens the gripper to 25.4 mm (v3: 20.5 mm)** over the same 140° |
| 12 | `SwingTrack_v2_twistlock.stl` | new (9 Dec 2026): ring under the Swing disc that carries the arm on the base, with a notched lip the Swing's hooks lock under so it can't lift off |

Plus 7 × UK 2p coins (or about 50 g of filler) in the counterweight pocket, 5 × SG90 with their horns and screws, 2 × M2 × 6 self-tapping screws to fix the base horn to the Swing, and 2 × M2 × 10 bolts for the gripper head (the supplied servo tab screws are too short).

The same 12 parts, already in print orientation with settings, are in [`print_package/D6_print_files.zip`](print_package/) (`PRINT_SHEET.txt` inside).

## Folders

| Folder | Contents |
| --- | --- |
| [`spanner_build/`](spanner_build/README.md) | **Start here.** Objectives check, servo fit / hand assembly / wiring check, key dimensions, assembly order, simulation results, firmware notes |
| [`spanner_gripper/`](spanner_gripper/README.md) | Spanner gripper source (`spanner_gripper.py`; v4 parts from `make_gripper_v4.py`, which reuses the v3 generators), renders, mechanism simulation, demo video `renders/gripper_v4_demo.mp4` |
| [`counterweight/`](counterweight/README.md) | Swing counterweight calculation and generator |
| [`wide_base/`](wide_base/README.md) | Wide base generator and preview |
| [`print_package/`](print_package/) | Print zip and the script that makes it |
| [`assembly/`](assembly/) | Whole D6 arm in a straight pose (`D6_assembly_straight.stl`, built by `build_assembly.py`). The CAD link lengths in `07_kinematics/cad_link_dimensions.md` come from it |
| [`swing_track/`](swing_track/README.md) | Swing support track v1 (superseded by `twist_lock/`; v2 reuses its legs) |
| [`twist_lock/`](twist_lock/README.md) | Twist lock (track v2 + Swing v4): generator, checks, fitting steps, demo video `twist_lock_demo.mp4` |
| `sim_model/` | `arm_model.py`: the arm model used by every check and simulation; `simulate_designs.py`: the collision / tipping / torque / workspace checks `spanner_build/simulate_build.py` uses (both also used by the old D0–D6 comparison) |
| `stl/` | The 12 print files above, plus `Swing_v3_counterweight_hornlock.stl` (source of v4, not printed) |

## Re-running the checks

```bash
pip install trimesh manifold3d shapely scipy networkx rtree
cd current_build/spanner_build && python3 fit_check.py
```

The rest: `spanner_build/simulate_build.py` (whole arm, ~1 min; also needs `pip install python-fcl`), `spanner_gripper/make_gripper_v4.py` and `spanner_gripper/simulate.py` (gripper mechanism).

Every FIT / ASSY / WIRE line should read `clear` or `OK`. The FIT check samples part surfaces at random, so a few `0.00 mm` rows can appear or disappear between runs.
