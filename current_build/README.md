# current_build: D6, the arm the group is building

**Start here.** This folder holds everything for the arm we are building. Anything CAD-related outside it (in [`old_data/`](../old_data/README.md)) is history: don't print, simulate or make videos from it.

![D6 overview, numbered parts](assembly/D6_overview.png)

**D6** is the supplied 5-DOF arm with three changes:

- **Spanner gripper v4** (parts 8–11): one jaw is fixed, the other slides on a rack driven by a 20-tooth pinion on the gripper servo. It opens **1.0–25.4 mm**.
- **Counterweight swing with twist lock** (parts 2, 3, 12): coins in a pocket behind the shoulder balance the arm, and hooks under a track glued to the base stop the swing lifting off.
- **Wide base** (part 1): a Ø180 mm plate around the supplied foot so the arm can't tip.

The links (parts 4–7) are the supplied parts, unchanged.

**Status:** designed and checked in CAD and simulation (fit, assembly, wiring, tipping, servo load, 10 pick-and-place tasks). **Not yet printed or tested**: nothing here is a measured result. Confirmed as the build on 26 Nov 2026; gripper v4 added 16 Dec 2026.

## I want to…

| I want to… | Go to |
| --- | --- |
| **Print the parts** | [`print_package/D6_print_files.zip`](print_package/README.md): all 12 parts in print orientation, with `PRINT_SHEET.txt` (settings for each part). Single STLs: [`stl/`](stl/README.md) |
| **Know what to buy or collect** | [Other parts](#other-parts-not-printed) below |
| **Assemble the arm** | [`build_guide/README.md` → Hand-assembly order](build_guide/README.md#hand-assembly-order-all-steps-checked) (steps 1–10b) |
| **Fit the gripper** | [`gripper/README.md` → Assembly](gripper/README.md#6-assembly) |
| **Fit the swing and twist lock** | [`twist_lock/README.md`](twist_lock/README.md) |
| **See it working** | Videos: [`gripper/renders/gripper_v4_demo.mp4`](gripper/renders/gripper_v4_demo.mp4) (whole arm, then gripper assembly and grips) and [`twist_lock/twist_lock_demo.mp4`](twist_lock/twist_lock_demo.mp4) |
| **Set the firmware limits** | [`build_guide/README.md` → step 10b](build_guide/README.md#hand-assembly-order-all-steps-checked) (gripper limits) and [Firmware notes](build_guide/README.md#firmware-and-test-notes-for-the-other-subsystems) (floor height, work area, tool point) |
| **Check the design meets the brief** | [`build_guide/README.md` → Objectives check](build_guide/README.md#objectives-check-26-nov-2026) |
| **Get numbers for the report** | Simulated performance and key dimensions in [`build_guide/`](build_guide/README.md); gripper mechanism in [`gripper/sim/simulation_report.md`](gripper/sim/simulation_report.md); link lengths in [`07_kinematics/cad_link_dimensions.md`](../07_kinematics/cad_link_dimensions.md) |
| **Re-run the checks** | [Re-running the checks](#re-running-the-checks) below |
| **Change a part** | Follow the checklist in [`CLAUDE.md`](../CLAUDE.md#when-a-part-changes): new STL with a version suffix, update every script that names it, re-run the checks, move the old one to `old_data/` |

## Parts to print (12)

The numbers match the picture above and the file names in the print zip.

| # | File (in `stl/`) | What it is | Made by |
| --- | --- | --- | --- |
| 1 | `Foot_v2_wide.stl` | Wide base: Ø180 × 1.6 mm plate around the supplied foot, with a wire lane and engraved pick/place targets | [`wide_base/`](wide_base/README.md) |
| 2 | `Swing_v4_counterweight_twistlock.stl` | Swing with a coin pocket at the back, a recess that locks the servo horn, and 4 twist-lock hooks | [`twist_lock/`](twist_lock/README.md) |
| 3 | `Swing_v2_counterweight_lid.stl` | Lid for the coin pocket | [`counterweight/`](counterweight/README.md) |
| 4 | `ArmSpring.stl` | Link 1 | supplied, unchanged |
| 5 | `Arm.stl` | Link 2 | supplied, unchanged |
| 6 | `ArmFront.stl` | Wrist link, holds the gripper servo | supplied, unchanged |
| 7 | `FrontPlate.stl` | Plate the gripper servo passes through | supplied, unchanged |
| 8 | `GripperSpannerHead_v4.stl` | Gripper body with the fixed jaw and the dovetail channel; screws to the servo tabs | [`gripper/`](gripper/README.md) |
| 9 | `GripperSpannerSlider_v4.stl` | Slider with the 34 mm rack; runs in the head's dovetail | [`gripper/`](gripper/README.md) |
| 10 | `GripperSpannerJaw_v2.stl` | Moving jaw, screws onto the slider | [`gripper/`](gripper/README.md) |
| 11 | `GripperSpannerPinion_v4.stl` | 20-tooth pinion, pressed onto the gripper servo's spline | [`gripper/`](gripper/README.md) |
| 12 | `SwingTrack_v2_twistlock.stl` | Ring glued to the base under the swing; the swing's hooks lock under its lip | [`twist_lock/`](twist_lock/README.md) |

Gripper parts 8, 9 and 11 are **v4 and only fit each other**: don't mix them with older versions.

### Other parts (not printed)

- 5 × SG90 servos, with their horns and screws
- 7 × UK 2p coins (or about 50 g of filler) and a felt shim for the counterweight pocket; 1 × M3 × 10 self-tapping screw for the lid
- 2 × M2 × 6 self-tapping screws: base servo horn to the swing
- 2 × M2 × 10 bolts (10–12 mm): gripper head through the servo tabs (the supplied tab screws are too short)
- 1 × M2 × 8 self-tapping screw: jaw to slider
- 2-part epoxy (or gel superglue), isopropyl alcohol, fine sandpaper: to glue the track to the base

## What's in each folder

| Folder | What it's for | Main files |
| --- | --- | --- |
| [`build_guide/`](build_guide/README.md) | **The build manual and the evidence**: objectives check, assembly order, wiring, simulated performance, key dimensions, firmware notes | `README.md`; `fit_check.py` (servo fit, assembly, wiring), `simulate_build.py` (whole arm), `results/` |
| [`stl/`](stl/README.md) | The 12 print files | `*.stl` |
| [`print_package/`](print_package/README.md) | Ready-to-slice zip of the 12 parts with print settings | `D6_print_files.zip`, `make_print_package.py` |
| [`gripper/`](gripper/README.md) | Spanner gripper: design notes, generators, mechanism simulation, demo video | `make_gripper_v4.py`, `simulate.py`, `sim/`, `renders/` |
| [`twist_lock/`](twist_lock/README.md) | Swing v4 + track v2: generator, checks, fitting steps, video | `make_twist_lock.py`, `twist_lock_demo.mp4` |
| [`counterweight/`](counterweight/README.md) | How much counterweight, and the swing/lid generators | `counterweight_calc.py`, `make_swing_counterweight.py` |
| [`wide_base/`](wide_base/README.md) | Wide base generator and preview | `make_wide_foot.py`, `preview.png` |
| [`assembly/`](assembly/README.md) | The whole arm as one STL, and the overview picture above | `build_assembly.py`, `D6_assembly_straight.stl`, `D6_overview.png` |
| [`sim_model/`](sim_model/README.md) | The arm model every check and simulation uses | `arm_model.py`, `simulate_designs.py` |
| [`swing_track/`](swing_track/README.md) | **Old (v1) swing track, superseded by `twist_lock/`.** Kept because the v2 track reuses its legs | – |

## Re-running the checks

```bash
pip install numpy scipy trimesh manifold3d shapely networkx rtree python-fcl matplotlib
```

```bash
python3 current_build/build_guide/fit_check.py
```

```bash
python3 current_build/build_guide/simulate_build.py
```

```bash
python3 current_build/gripper/simulate.py
```

- `fit_check.py` (a few seconds): every FIT / ASSY / WIRE line should read `clear` or `OK`. It samples part surfaces at random, so a few `0.00 mm` rows can come and go between runs.
- `simulate_build.py` (about a minute): tipping, servo load, joint limits and the 10 pick-and-place tasks; should end with 10/10 PASS.
- `gripper/simulate.py`: gear mesh, backlash, dovetail play and stresses; should end with ALL CHECKS PASS.
