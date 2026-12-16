# stl: the D6 print files

The 12 parts of the arm, one STL each. Numbers, descriptions and the screws and other bits you also need are in [`../README.md`](../README.md#parts-to-print-12). For printing, the zip in [`../print_package/`](../print_package/README.md) is easier: same parts, already in print orientation, with settings.

| File | Print? |
| --- | --- |
| `Foot_v2_wide.stl` | yes (1) |
| `Swing_v4_counterweight_twistlock.stl` | yes (2) |
| `Swing_v2_counterweight_lid.stl` | yes (3) |
| `ArmSpring.stl`, `Arm.stl`, `ArmFront.stl`, `FrontPlate.stl` | yes (4–7), copies of the supplied parts. Repair the non-closed ones in the slicer |
| `GripperSpannerHead_v4.stl`, `GripperSpannerSlider_v4.stl`, `GripperSpannerJaw_v2.stl`, `GripperSpannerPinion_v4.stl` | yes (8–11) |
| `SwingTrack_v2_twistlock.stl` | yes (12) |
| `Swing_v3_counterweight_hornlock.stl` | **no.** It is the source `twist_lock/make_twist_lock.py` builds Swing v4 from, and the sim model still reads it |

These files are written by the generators in the other folders (`gripper/`, `twist_lock/`, `counterweight/`, `wide_base/`). Don't edit them by hand: change the generator and re-run it. When a part changes, follow [`CLAUDE.md`](../../CLAUDE.md#when-a-part-changes).
