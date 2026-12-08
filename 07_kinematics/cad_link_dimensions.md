# Link dimensions from the CAD assembly

**Source:** `03_cad/assembly/MicroArm_assembly_straight.stl`, built by `03_cad/assembly/build_assembly.py` from the 11 supplied STLs in `00_baseline/3d_models/` plus simplified SG90 servo envelopes.
**Status:** CAD nominal values. Confirm them with callipers on the built arm; the measured values belong in the measurement record (`link_measurements.md`, table 2).

![Link lengths from the CAD assembly](link_lengths_cad.png)

## Values for the two-link model

Frame and symbols follow `link_measurements.md`: O = shoulder axis (Arm One, ch 2), E = elbow axis (Arm Two, ch 3), T = fixed tool point.

| Quantity | CAD value (mm) | CAD uncertainty (mm) | How it was obtained |
|---|---|---|---|
| L1: shoulder O to elbow E | **49.5** | ±0.1 (model) | `Arm.stl`: fork pivot (x=0) to its servo's output shaft (x=49.5), axis to axis |
| L2: elbow E to fixed tool T | **76.6** | ±0.5 | Assembly: E to T, see T definition below |
| Offset of T normal to the E line | 0.0 | ±0.5 | T lies on the line through E along the forearm |
| E to fingertip front (for clearance checks) | 81.1 | ±0.5 | Front face of the finger tip pad |
| Swing axis height above the table | 42.9 | ±1.5 | Base servo seated on the Foot floor; Swing on the servo top boss |
| Shoulder O height above the table | 42.9 + 49.5·sin(φ) | ±1.5 | φ = ArmSpring angle above horizontal (swing joint); 92.4 mm with ArmSpring vertical |

Printed parts typically differ from CAD by about ±0.5 mm, and servo horns add backlash, so the measured values may differ slightly.

**Tool point T:** the centre of the inner gripping face of the **fixed finger's tip pad** (finger STL x=4.5, y=11.8). The fixed finger was chosen because:
- it does not move when the gripper opens or closes, so L2 stays constant, as `link_measurements.md` requires;
- objects are pushed against it, so it is where a gripped object actually sits.

**Lateral position:** T's sideways position along the joint axes depends on which finger is fixed and how far the gripper is open. It lies along the shoulder/elbow axes, so it does not change L1, L2 or the planar model. It only matters for the base-rotation (yaw) geometry.

## How the assembly was worked out

1. **The chain.** It follows the Fusion 360 model "Micro Robot V2 v2" shown in the brief: Foot → Swing → ArmSpring → Arm → ArmFront → FrontPlate → gripper.
   - Every link has a fork at its own (x=0, z=8).
   - The fork pivots on the output shaft of the servo held by the previous part.
2. **Servo shafts.** Each shaft is 5.5 mm from the midpoint of its two ear holes (27.5 mm apart), which is the SG90 shaft offset.
   - Arm/ArmSpring: ear holes at x 30.25 and 57.75 → shaft at x=49.5, which also matches the coaxial boss at x=49.5.
   - Swing and Foot: ear holes at x −19.25 and 8.25 → shaft at x=0, above the base axis.
3. **Servo seating.** The SG90 ear seat (15.9 mm above the base) and top boss (26.7 mm) fit every cradle.
   - Arm cradle: the ear plate top is at y=4.7, which puts the boss top at y=15.5. That is the inner face of the next fork.
   - Gripper servo: the FrontPlate (2 mm) sits between the ArmFront face (x=43.3) and the servo ears. That puts the servo base at x=29.4, against the cradle floor (x=29.0).
4. **Finger position.** Each finger's C-frame has two 2.4 mm notches, 20.4 mm apart, that slide on the 2 mm × 20 mm FrontPlate edges.
   - This locates the finger along the forearm to about ±0.3 mm, independent of the servo model.
   - The fingertip front is then at x = 44.3 + 36.8 = 81.1 mm from E.
   - The tip pad centre is 4.5 mm behind that: **L2 = 76.6 mm**.
5. **Gear and racks.** These are placed to mesh, with each rack's hook locked in the keyhole slot in a finger's top wall.
   - They do not affect L1 or L2.
   - The lateral side of the gripper-servo shaft is not fixed by the STLs.

## Ready-to-copy rows for `link_measurements.md` table 2

Physical measurements still have to be taken. Until then, the CAD nominal values can be quoted as the expected values:

| Quantity | Measurement 1 (mm) | Measurement 2 (mm) | Measurement 3 (mm) | Adopted value (mm) | Estimated uncertainty (mm) |
|---|---|---|---|---|---|
| L1: shoulder O to elbow E | Pending | Pending | Pending | Pending (CAD nominal 49.5) | Pending |
| L2: elbow E to fixed tool T | Pending | Pending | Pending | Pending (CAD nominal 76.6) | Pending |
| Shoulder height above work surface (for workspace check) | Pending | Pending | Pending | Pending (CAD: 42.9 + 49.5·sin φ) | Pending |

Fixed tool reference point: centre of the inner face of the fixed finger's tip pad (mark it with a pen and photograph it).
