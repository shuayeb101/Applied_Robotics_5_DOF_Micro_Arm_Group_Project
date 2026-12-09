# 03_cad (G1, G6)

- `flaw_log.csv` — flaws found in the supplied printed parts (G1)
- `stl/` — **new or modified** parts only (originals stay in `00_baseline/3d_models/`). Name them clearly, e.g. `GripperLeft_v2_tpu-pad.stl`
- CAD source files (Fusion 360 / Onshape exports), dimensioned drawings, slicer screenshots, gripper concept sketches and decision matrix (G6)

## Current changes

- [`stabiliser_design.md`](stabiliser_design.md): base stabiliser (arm tipping or Swing coming off the base servo) and gripper finger lock key (finger falling off the rack). Source: `src/stabiliser_parts.py`. Parts: `stl/`. Previews: `renders/`.
