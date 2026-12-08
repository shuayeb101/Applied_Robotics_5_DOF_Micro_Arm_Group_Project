# Kinematics and safety — P3 technical report draft

**Evidence status:** preliminary numerical validation only. The final group report must replace pending details with genuine measurements and be reviewed, adapted, understood and attributed by the group. Source: CT6056 Group Case Study 5DOF Micro Arm 2026/27 v3.0, Part D Tasks 7–8 and Part F Task 12.

## Kinematic frame and geometry

The five-servo arm is represented by a relative two-link planar model for the principal shoulder and elbow joints (proposed channels 2 and 3). Its origin is the shoulder rotation centre; x is forward in the selected plane, y is upwards, and counterclockwise angles are positive. The shoulder angle θ1 is measured from +x, while θ2 is the angle of the distal link relative to the first. The base yaw and swing joints must be fixed at documented poses during planar validation. The wrist/front linkage and gripper are represented by a fixed, agreed distal tool point; motion of the gripper or changes to orientation may invalidate this geometry. The proposed frame is shown in 07_kinematics/frames.png.

The actual shoulder-to-elbow length L1, elbow-to-reference-point length L2, offsets and uncertainty are pending measurement using 07_kinematics/link_measurements.md. The preliminary tests deliberately use synthetic L1 = 100 mm and L2 = 80 mm. These values are not measured dimensions or approved movement parameters.

## Forward and inverse model

The link vectors are summed to give:

- x = L1 cos(θ1) + L2 cos(θ1 + θ2)
- y = L1 sin(θ1) + L2 sin(θ1 + θ2)

The cosine rule gives c2 = (x² + y² − L1² − L2²)/(2 L1 L2). The two elbow branches are θ2 = atan2(±sqrt(1 − c2²), c2). The shoulder angle is θ1 = atan2(y, x) − atan2(L2 sin(θ2), L1 + L2 cos(θ2)). The implemented solver uses ±acos(c2), mathematically equivalent for this branch convention. Angles are calculated internally in radians and reported in degrees.

A target is geometrically reachable only when |L1 − L2| ≤ sqrt(x² + y²) ≤ L1 + L2. Nonfinite input and targets outside the reachable annulus are rejected. A small rounding tolerance avoids spurious inverse-trigonometric domain errors but does not permit physically unreachable targets. Equal-length folding at the origin is underdetermined; near-straight or folded configurations require particular caution.

Each mathematical candidate is converted to calibrated degrees using the agreed sign and offset, checked against P4’s physical limits, and tested against endpoint bounds and defined static centre-line exclusion zones. The offline solver chooses the valid candidate nearest the supplied current calibrated pose; absent a current pose, it prefers the positive branch. For real integration, P2 must check a complete proposed trajectory for each candidate before permitting motion and select a path consistent with clearance, continuity and the task.

## Numerical verification

The acceptance limit was chosen as an FK reconstruction residual of 0.01 mm before the test suite was executed. This is a computational consistency threshold, not a claim of 0.01 mm physical precision. It is deliberately tighter than expected manual measurement resolution. The initial suite returned eight of eight expected results: five reachable targets, a near-boundary target, a geometrically unreachable target and a target with both branches outside the synthetic elbow limit. The maximum FK residual across finite candidates was 6.395 × 10⁻¹⁴ mm.

The supplementary independent implementation uses atan2 and complex-vector geometry rather than the primary solver's acos and component equations. It checked both mathematical branches at six targets, with maximum angular discrepancy 1.705 × 10⁻¹³ degrees and maximum independent FK residual 3.178 × 10⁻¹⁴ mm. It also verified that targets (181, 0) mm and (10, 0) mm lie outside the outer and inner synthetic reach boundaries, respectively. This is an independent implementation of the same ideal mathematical model, not experimental proof of physical accuracy.

A further offline trajectory check sampled a joint-linear movement from (0°, 45°) to (60°, 45°) in 1° maximum joint increments. All 61 planned samples passed in an unobstructed synthetic model. With a synthetic no-go rectangle at x = 102–112 mm and y = 120–132 mm, both endpoint configurations were acceptable but the path was rejected at sample index 28, q = (28°, 45°). This demonstrates why checking only endpoints is inadequate. The sampled centre-line method is illustrative, not continuous swept-volume validation. The actual arm geometry, clearance margins, cable routing, speed/profile and other links require team verification before any movement. Evidence: 07_kinematics/kin_tests.csv and 07_kinematics/brief_validation_results.csv.

## Safety design and controller integration

Proposed state logic for P2 review (not implemented or verified on the controller by P3):

```mermaid
stateDiagram-v2
    [*] --> IDLE: outputs inhibited
    IDLE --> VALIDATE: permitted request
    VALIDATE --> MOVING: limits and path accepted
    VALIDATE --> FAULT: invalid request
    MOVING --> IDLE: completed
    MOVING --> STOPPED: STOP
    MOVING --> FAULT: timeout or fault
    IDLE --> STOPPED: STOP
    FAULT --> IDLE: verified explicit reset
    STOPPED --> IDLE: verified explicit reset
```

The initial IDLE state must not allow general movement before a safe verified HOME. STOP and timeout take priority irrespective of the current state; pending motion is cleared, and reset cannot replay stale commands. The exact HOME, STOP, communication error and recovery transitions must be agreed with P2's firmware. The software STOP does not replace the independent power-removal route.

P3 prepared six mandatory fault demonstrations (out-of-range joint command, unreachable XY, forbidden zone, disconnect/timeout, moving STOP and safe reset), as well as startup and invalid-parser checks. The plan specifies evidence requirements and pre-test gates. The watchdog and STOP thresholds are provisional and must be agreed and measured; no physical trials or response times are currently claimed.

## Physical verification and limitations

P1/P3 still need measured geometry and a fixed reference point, and P4 must provide the calibrated sign, offset, joint ranges and HOME pose. With P2, select approved reachable target locations, record commanded and observed physical positions using a consistent ruler/grid reference, quantify uncertainty and repeat trials. Compare the measured error sqrt((x_measured − x_target)² + (y_measured − y_target)²) with an agreed physical tolerance.

Practical limitations include servo backlash and repeatability, horn misalignment, compliant printed links, measurement resolution, gravity and torque effects, changing tool geometry, and the lack of independently measured external position feedback. Numerical singularities reduce controllability near workspace boundaries. A static 2D centre-line model cannot represent full self-collision, link thickness, swept volume, base yaw, cables, obstacles or gripper volume. The sampled trajectory check is a useful additional verification layer but cannot certify safety. The arm must not be moved based on synthetic parameters; actual controller integration and supervised physical evidence remain pending. The final report must explicitly distinguish expected, simulated and observed results.

## AI assistance

ChatGPT assisted the Python code, independent calculation, documentation and numerical execution. The student and group must review, reproduce, adapt and disclose this work as required by the brief. No physical data have been invented.
