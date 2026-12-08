# 03_cad (G1, G6)

- `flaw_log.csv` — flaws found in the supplied printed parts (G1)
- `stl/` — **new or modified** parts only (originals stay in `00_baseline/3d_models/`). Name them clearly, e.g. `GripperLeft_v2_tpu-pad.stl`
- CAD source files (Fusion 360 / Onshape exports), dimensioned drawings, slicer screenshots, gripper concept sketches and decision matrix (G6)
- `assembly/` — full assembled arm (`MicroArm_assembly_straight.stl`, straight pose) built from the supplied STLs by `build_assembly.py`, with renders. Link dimensions taken from it: `07_kinematics/cad_link_dimensions.md`
