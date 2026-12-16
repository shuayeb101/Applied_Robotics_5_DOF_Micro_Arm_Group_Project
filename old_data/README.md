# ⚠️ OLD DATA: not the current design

**Do not print, build, simulate or make videos from this folder.** The group's design is **D6** (spanner gripper v4 + swing counterweight + wide base), in [`current_build/`](../current_build/README.md).

Everything here is kept for traceability and for the report: the brief asks you to show the original design, the concepts you compared, and why you chose D6. Nothing here was deleted. It was moved with `git mv`, so each file's history is still there.

| Folder | What it is | Why it is old |
| --- | --- | --- |
| [`original_design/3d_models/`](original_design/3d_models/) | The 11 supplied STLs, unchanged (was `00_baseline/3d_models/`) | Original design (D0). D6 replaces the Foot, Swing and gripper. D6 uses Arm, ArmSpring, ArmFront and FrontPlate unchanged; copies of those four are in `current_build/stl/`. Some D6 generator scripts still read the original Foot, Swing and GripperGear from here as their source geometry. |
| [`other_designs/full_designs_D0-D6_comparison/`](other_designs/full_designs_D0-D6_comparison/README.md) | The seven full-arm designs (D0–D6) simulated side by side: comparison tables, assemblies, BOMs, videos | Design-selection evidence. D6 was chosen from it. The shared simulation model and checks it uses are now `current_build/sim_model/arm_model.py` and `current_build/sim_model/simulate_designs.py` (the current build uses them too). |
| [`other_designs/mini_claw/`](other_designs/mini_claw/README.md) | Mini geared claw gripper concept (C6, used in D2/D3) | Not chosen |
| [`other_designs/superseded_parts/spanner_gripper_v1/`](other_designs/superseded_parts/spanner_gripper_v1/README.md) | Spanner gripper v1 | Does not fit the real SG90. Replaced by v2. |
| [`other_designs/superseded_parts/GripperSpannerPinion_v2.stl`](other_designs/superseded_parts/) | Spanner pinion v2 | Plain bore doesn't grip the SG90 spline. Replaced by v3 for printing. The D6 simulation still uses its geometry (same teeth). |
| [`other_designs/superseded_parts/Swing_v2_counterweight.stl`](other_designs/superseded_parts/) | Counterweight Swing v2 | Came off the base servo (no horn lock). Replaced by `Swing_v3_counterweight_hornlock` on 9 Dec 2026. Still the source geometry for v3's generator. |
| [`other_designs/superseded_parts/spanner_gripper_v3/`](other_designs/superseded_parts/spanner_gripper_v3/) | Spanner gripper Head v3, Slider v3, Pinion v3 (16 teeth), their checks, renders, mechanism simulation and the Head v3 demo video and generator, and the old whole-arm render `D6_assembly_iso_gripper_v3.png` | Opened only to 20.5 mm. Replaced on 16 Dec 2026 by Head/Slider/Pinion v4 (20-tooth pinion, 25.4 mm). `current_build/gripper/make_head_v3.py` and `make_slider_v3.py` stay in the current build because the v4 generator reuses them; run on their own, they rebuild these archived v3 STLs here. `render.py` and `render_head_v3.py` here expect to be run from `current_build/gripper/`. |
| [`other_designs/stabiliser_for_original_design/`](other_designs/stabiliser_for_original_design/stabiliser_design.md) | Base plate, Swing horn recess, gripper lock key (9 Dec 2026) | **Made for the original Foot, Swing and rack-and-pinion gripper by mistake, not for D6.** Does not apply to the build. |

Paths written inside these old files (BOM CSVs, READMEs) were updated to the new layout where they point at files that moved.
