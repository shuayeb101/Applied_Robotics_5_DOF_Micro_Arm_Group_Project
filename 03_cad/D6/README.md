# D6: the current design (base design for the build)

**D6 = spanner gripper v2 (pinion v3) + swing counterweight + wide base.** Confirmed 26 Nov 2026; print package sent 29 Nov 2026. Everything the group builds, tests and reports on starts from this folder.

Older designs (the original supplied arm, D0–D5, mini claw, superseded parts) are in [`old_data/`](../../old_data/README.md). Don't print from there.

## Parts to print: `stl/` (12 parts)

| # | Part | Status |
| --- | --- | --- |
| 1 | `Foot_v2_wide.stl` | new (wide base around the supplied foot) |
| 2 | `Swing_v3_counterweight_hornlock.stl` | new (supplied swing + counterweight pocket + horn lock so it can't come off the base servo, 9 Dec 2026) |
| 3 | `Swing_v2_counterweight_lid.stl` | new |
| 4 | `ArmSpring.stl` | supplied, unchanged (link 1) |
| 5 | `Arm.stl` | supplied, unchanged (link 2) |
| 6 | `ArmFront.stl` | supplied, unchanged |
| 7 | `FrontPlate.stl` | supplied, unchanged |
| 8 | `GripperSpannerHead_v2.stl` | new |
| 9 | `GripperSpannerSlider_v2.stl` | new |
| 10 | `GripperSpannerJaw_v2.stl` | new |
| 11 | `GripperSpannerPinion_v3.stl` | new (fits the SG90 spline) |
| 12 | `SwingTrack_v1.stl` | new (9 Dec 2026): ring under the Swing disc that carries the arm on the base instead of on the base servo |

Plus 7 × UK 2p coins (or about 50 g of filler) in the counterweight pocket, 5 × SG90 with their horns and screws, and 2 × M2 × 6 self-tapping screws to fix the base horn to the Swing.

The same 12 parts, already in print orientation with settings, are in [`print_package/D6_print_files.zip`](print_package/) (`PRINT_SHEET.txt` inside).

## Folders

| Folder | Contents |
| --- | --- |
| [`spanner_build/`](spanner_build/README.md) | **Start here.** Objectives check, servo fit / hand assembly / wiring check, key dimensions, assembly order, simulation results, firmware notes |
| [`spanner_gripper/`](spanner_gripper/README.md) | Spanner gripper source (`spanner_gripper.py`, `make_pinion_v3.py`), renders, mechanism simulation |
| [`counterweight/`](counterweight/README.md) | Swing counterweight calculation and generator |
| [`wide_base/`](wide_base/README.md) | Wide base generator and preview |
| [`print_package/`](print_package/) | Print zip and the script that makes it |
| [`assembly/`](assembly/) | Whole D6 arm in a straight pose (`D6_assembly_straight.stl`, built by `build_assembly.py`). The CAD link lengths in `07_kinematics/cad_link_dimensions.md` come from it |
| [`swing_track/`](swing_track/README.md) | Swing support track: generator, checks, sections |
| `sim_model/` | `arm_model.py`: the arm model used by every check and simulation (also used by the old D0–D6 comparison) |
| `stl/` | The 11 print files above |

## Re-running the checks

```bash
pip install trimesh manifold3d shapely scipy networkx
cd 03_cad/D6/spanner_build && python3 fit_check.py
```

Every FIT / ASSY / WIRE line should read `clear` or `OK`. The FIT check samples part surfaces at random, so a few `0.00 mm` rows can appear or disappear between runs.
