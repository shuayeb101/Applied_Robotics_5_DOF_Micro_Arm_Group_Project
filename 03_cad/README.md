# 03_cad (G1, G6)

- `flaw_log.csv` — flaws found in the supplied printed parts (G1)
- `stl/` — **new or modified** parts only (originals stay in `00_baseline/3d_models/`). Name them clearly, e.g. `GripperLeft_v2_tpu-pad.stl`
- CAD source files (Fusion 360 / Onshape exports), dimensioned drawings, slicer screenshots, gripper concept sketches and decision matrix (G6)
- `assembly/` — the D6 arm (spanner gripper v2 + counterweight swing + wide base) assembled in a straight pose: `D6_assembly_straight.stl`, built by `build_assembly.py`. Link dimensions taken from it: `07_kinematics/cad_link_dimensions.md`
- `stl/` here holds copies of the D6 parts the assembly uses (identical to the design branch)
