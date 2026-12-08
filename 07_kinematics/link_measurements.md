# Two-link planar model — measurement and frame record

**Project:** CT6056 Applied Robotics, 5-DOF micro arm  
**Owner:** P3 (geometry and kinematics), with P1 (physical arm) and P4 (calibration)  
**Status:** Draft — dimensions and physical frame mapping not yet confirmed.

## 1. Model and assumptions

Use the two-link approximation described in the supplied Arduino starter code. Arm One (channel 2) and Arm Two (channel 3) serve as the proposed planar joints. The base and swing joints are held at an agreed fixed pose. The gripper configuration and reference point must remain fixed during the XY test. Confirm that the shoulder and elbow axes are parallel and that this reduction is valid for the assembled arm.

- Origin O: centre of the shoulder axis (the Arm One joint).
- E: centre of the elbow axis (the Arm Two joint).
- T: a clearly marked fixed tool reference point on the distal link, agreed by P1/P3. Do not measure to a moving jaw tip. If the gripper reference is offset from the distal link direction, document the offset or choose a reference on the link; the elementary two-link equations require a consistent effective link vector.
- L1: distance from O to E, axis-centre to axis-centre.
- L2: distance from E to T, with the tool configuration fixed.
- X: horizontal forward direction in the selected plane; Y: upward from O.
- theta1: angle from +X to link 1; theta2: angle from link 1 to link 2. Counterclockwise is positive. Mathematical zero is a straight +X configuration and is not necessarily a safe physical pose.
- All distances in mm, external angles in degrees; Python trigonometry uses radians.
- The diagram (frames.png) is schematic, not measured geometry.

The starter code sets both links to 10.0 as assumptions; these are not verified physical dimensions and must not be used for real motion.

## 2. Physical measurement record (fill after measuring)

Follow the university lab's supervision and isolation procedure. Ensure the arm is stationary, power isolated and supported against falling before measuring; do not force any joint.

Record the actual measuring instrument, observation method, repeat measurements, date and uncertainty. Use accessible axis centres, not overall plastic part lengths. A straight-line centre-to-centre distance is required, not a horizontal or vertical projection.

| Quantity | Measurement 1 (mm) | Measurement 2 (mm) | Measurement 3 (mm) | Adopted value (mm) | Estimated uncertainty (mm) |
|---|---|---|---|---|---|
| L1: shoulder O to elbow E | Pending | Pending | Pending | Pending | Pending |
| L2: elbow E to fixed tool T | Pending | Pending | Pending | Pending | Pending |
| Shoulder height above work surface (for workspace check) | Pending | Pending | Pending | Pending | Pending |

Instrument and resolution: Pending  
Measurement method: Pending  
Date and measured by: Pending  
Fixed base/swing pose: Pending  
Fixed tool reference point and photo: Pending  
Evidence filename: Pending

If three measurements are taken under equivalent conditions, report their mean as the adopted value and document the uncertainty estimate (instrument resolution, repeat spread and axis-centre location uncertainty). Do not claim uncertainty smaller than the measurement method supports.

## 3. Joint mapping — must be agreed with P2 and P4

| Model joint | Channel | Mathematical angle | Calibrated physical min/max | Direction and zero mapping |
|---|---|---|---|---|
| Shoulder | 2 (Arm One) | theta1 | Pending | Pending |
| Elbow | 3 (Arm Two) | theta2 (relative angle) | Pending | Pending |

Use 04_hardware/calibration_table.csv as the source of measured servo limits. Confirm how its physical-angle, direction and offset fields map to the model frame; do not assume servo angle equals mathematical angle. Do not double-apply offsets. A valid mathematical solution is not automatically a safe servo command.

## 4. Forward and inverse calculations

With theta1 and theta2 expressed in radians for trigonometry:

x = L1*cos(theta1) + L2*cos(theta1 + theta2)  
y = L1*sin(theta1) + L2*sin(theta1 + theta2)

For inverse kinematics:

c2 = (x*x + y*y - L1*L1 - L2*L2) / (2*L1*L2)  
theta2 = +acos(c2) or -acos(c2)  
theta1 = atan2(y,x) - atan2(L2*sin(theta2), L1+L2*cos(theta2))

Geometric reach: abs(L1-L2) <= sqrt(x*x+y*y) <= L1+L2. Handle numerical tolerance and degenerate/singular cases; reject nonfinite inputs and unreachable targets without silently clamping real violations. For each candidate, check FK residual, the agreed joint limits and workspace rules. A separate path/collision review is required before physical use.

## 5. Workspace and verification

Record actual floor/base/obstacle boundaries in the O-centred plane, the required clearance and any excluded regions. The annulus describes geometric reach only, not the mechanically safe workspace. Perform numerical tests with explicitly synthetic geometry if measurements are unavailable, and mark physical evidence pending. Do not issue real motion commands using unmeasured dimensions or unverified calibration.

Sources: project work breakdown, 07_kinematics/README.md and supplied Arduino Code.cpp. AI-assisted draft; review and disclose in accordance with repository working rules.
