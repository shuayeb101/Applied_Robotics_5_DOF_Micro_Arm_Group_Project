# assembly: the whole D6 arm

| File | What it is |
| --- | --- |
| `D6_overview.png` | The arm with every part numbered (numbers match the print list in [`../README.md`](../README.md#parts-to-print-12)) |
| `D6_assembly_straight.stl` | All 12 parts and the 5 servos as one STL, every joint straight, arm along +X. Open it in any STL viewer |
| `build_assembly.py` | Builds that STL from `../stl/` (numpy only). Each placement is checked against features in the parts; see the notes at the top of the script. The CAD link lengths in `07_kinematics/cad_link_dimensions.md` come from it |
| `overview/` | Makes `D6_overview.png`: `python3 gen_overview.py`, then serve the folder (`python3 -m http.server 8767`) and run `node shot.js` (needs three.js and Playwright: `node_modules` is linked from `../gripper/demo/`) |

Re-run `build_assembly.py` (and the overview) whenever a part in `../stl/` changes.
