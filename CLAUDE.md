# Notes for AI assistants (and everyone else)

## Which design is the build

- **The arm being built is D6, in [`current_build/`](current_build/README.md).** Read `current_build/README.md` first.
  - D6 = spanner gripper v4 (Head/Slider/Pinion v4, Jaw v2) + swing counterweight with twist lock (`Swing_v4_counterweight_twistlock`, `SwingTrack_v2_twistlock`) + wide base (`Foot_v2_wide`).
  - It reuses four supplied parts unchanged (ArmSpring, Arm, ArmFront, FrontPlate). Copies of them are in `current_build/stl/`.
- **Do not** design, modify, simulate, render or make videos from:
  - `old_data/`: the original supplied design (including its rack-and-pinion gripper, `GripperLeft/Right`, `GripperRack*`), the D0–D6 comparison, the mini claw and superseded parts.
  - `00_baseline/`: the brief and the starter code, kept unchanged.
- Some `current_build` generator scripts read source geometry from `old_data/` (e.g. the original Foot/Swing STLs). That is fine. Their output goes to `current_build/stl/`.
- If a request is about "the gripper", "the base" or "the arm", it means the D6 part in `current_build/stl/`. If unsure, ask before working on anything outside `current_build/`.

## When a part changes

- Add the new version to `current_build/stl/` with a version suffix, and update every place that names the part:
  - `current_build/README.md` (parts list)
  - `current_build/sim_model/arm_model.py`
  - `current_build/build_guide/fit_check.py`, `render_fit.py` and `drawing.py`
  - `current_build/assembly/build_assembly.py` and `current_build/assembly/overview/gen_overview.py` (then re-make `D6_overview.png`, see `current_build/assembly/README.md`)
  - `current_build/print_package/make_print_package.py`
- Then re-run `fit_check.py` and `simulate_build.py` in `current_build/build_guide/`.
- Move the replaced part (and anything only it used) into `old_data/other_designs/superseded_parts/`. Add a row to `old_data/README.md`.
