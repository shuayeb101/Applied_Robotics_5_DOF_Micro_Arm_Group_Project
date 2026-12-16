# Link dimensions from the CAD assembly: design D6 (spanner gripper)

**Source:** `current_build/assembly/D6_assembly_straight.stl`, built by `current_build/assembly/build_assembly.py`. D6 is the design the group is building: spanner gripper v2 + swing counterweight + wide base (`03_cad/spanner_build/` on the design branch).
**Status:** CAD nominal values. They agree with the group's design model (`current_build/sim_model/arm_model.py`: shoulder axis 46.6 mm, spanner TCP 39.3 mm in front of the FrontPlate). Confirm them with callipers on the built arm; measured values go in `link_measurements.md`, table 2.

![Link lengths from the D6 CAD assembly](link_lengths_cad.png)

## Values for the two-link model

Frame and symbols follow `link_measurements.md`: O = shoulder axis (Arm One, ch 2), E = elbow axis (Arm Two, ch 3), T = fixed tool point.

> **Naming:** the D6 design files call the swing servo (ch 1) the "shoulder", Arm One the "elbow" and Arm Two the "wrist". The table below uses the kinematics names from `link_measurements.md`.

| Quantity | CAD value (mm) | How it was obtained |
|---|---|---|
| L1: shoulder O to elbow E | **49.5** | `Arm.stl`: fork pivot (x=0) to its servo's output shaft (x=49.5), axis to axis |
| L2: elbow E to fixed tool T | **84.6** | 45.3 (E to the FrontPlate's front face: ArmFront face 43.3 + plate 2.0) + 39.3 (plate to grasp centre, spanner v2) |
| Offset of T normal to the E line | 0.0 | The grasp centre is level with the arm axis |
| E to jaw tips (for clearance checks) | 91.6 | 45.3 + 46.3 |
| Swing axis (ch 1) height above the table | 46.6 | Swing underside 33.7 (base servo + horn stack) + 12.9 |
| Shoulder O height above the table | 46.6 + 49.5·sin(φ) | φ = ArmSpring angle above horizontal; 96.1 mm with ArmSpring vertical (D6 HOME: shoulder 90°) |

**Tool point T:** a point on the face of the **fixed (datum) jaw**, at the depth of the grasp centre: 39.3 mm in front of the FrontPlate, in the middle of the 14 mm serrated grip zone. The fixed jaw was chosen because:
- it is part of the spanner head and does not move, so L2 stays constant, as `link_measurements.md` requires;
- objects are always pushed against it.

**Sideways offset:** T is 6.2 mm to the side of the arm's centre plane, and the grasp centre is `gap/2 − 6.75` mm off it (spanner README). Both offsets lie along the pitch axes, so they do not change L1, L2 or the planar model. They matter only for the base-rotation (yaw) geometry.

**Measure on the build:**
- L1 and L2 with callipers.
- The swing height, which the design notes give as 33.7 mm and set by the servo and horn stack.
- `boss_top` on the gripper servo (10.8 mm in the model). If `boss_top` differs, the spanner mechanism, and so L2, moves by the same amount.

## How the assembly was put together

1. **Chain:** Foot_v2_wide + SwingTrack_v2_twistlock → base SG90 → Swing_v4_counterweight_twistlock (same height as v2) → ArmSpring → Arm → ArmFront → FrontPlate → gripper SG90 → spanner Head v4, Slider v4, Jaw v2 and Pinion v4 (gripper v4, 16 Dec 2026; the link lengths and TCP are the same as with v3).
2. **Forks and shafts:** every link has a fork at its own (x=0, z=8). The fork pivots on the output shaft of the servo in the previous part. Each shaft is 5.5 mm from the midpoint of its two ear holes, which is the SG90 shaft offset.
3. **Servo seating:** the SG90 tab seat (15.9 mm above the case bottom) and the boss top (26.7 mm) fit every cradle. In the Arm cradle, the tab seat at y=4.7 puts the boss top at y=15.5, the inner face of the next fork.
4. **Gripper:** the FrontPlate sits on the ArmFront face (x 43.3–45.3). The gripper servo passes through its window, with its tabs on the plate's front face. The spanner v2 STLs are drawn in that plate frame, so they are placed with the same transform as in `arm_model.py`.

## Ready-to-copy rows for `link_measurements.md` table 2

| Quantity | Measurement 1 (mm) | Measurement 2 (mm) | Measurement 3 (mm) | Adopted value (mm) | Estimated uncertainty (mm) |
|---|---|---|---|---|---|
| L1: shoulder O to elbow E | Pending | Pending | Pending | Pending (CAD nominal 49.5) | Pending |
| L2: elbow E to fixed tool T | Pending | Pending | Pending | Pending (CAD nominal 84.6) | Pending |
| Shoulder height above work surface (for workspace check) | Pending | Pending | Pending | Pending (CAD: 46.6 + 49.5·sin φ) | Pending |

Fixed tool reference point: on the fixed (datum) jaw face, 39.3 mm in front of the FrontPlate. Mark it with a pen and photograph it.
