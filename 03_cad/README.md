# 03_cad (G1, G6)

## Current design: [`../current_build/`](../current_build/README.md)

**The arm being built is D6 (spanner gripper v4 + swing counterweight with twist lock + wide base), in `current_build/` at the top of the repo.** Print only from `current_build/stl/` or the print zip in `current_build/print_package/`. All checks, simulations, assembly instructions and videos are there.

- `flaw_log.csv`: flaws found in printed parts (G1). Log D6 build problems here.
- New or changed D6 parts go in `current_build/stl/` with a clear version name (e.g. `GripperSpannerJaw_v3_tpu-pad.stl`). Move the part they replace into `old_data/other_designs/superseded_parts/`.
- CAD source files (Fusion 360 / Onshape exports), dimensioned drawings, slicer screenshots: put them under `current_build/`.

## Old data: [`../old_data/`](../old_data/README.md)

The original supplied design, the D0–D6 comparison, the mini claw, superseded parts and the stabiliser made for the original design. Kept for the report (design history and selection). **Not for printing.**
