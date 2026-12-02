# Work breakdown — who does what

Based on the four primary roles in the CT6056 brief (v3.0, "Group organisation and individual accountability"). Each person **owns** one workstream and **supports** named tasks in the others, because the brief marks down isolated silos and moderates individual marks when contribution evidence is unbalanced.

Fill in names here and in `team_charter.md` and `README.md`.

| Person | Role | Owns (marks driven) | Folders owned |
| --- | --- | --- | --- |
| **P1** | Hardware, power and mechanical | Part B (20) | `03_cad/` (flaw log), `04_hardware/` |
| **P2** | Embedded firmware and communication | Part C firmware half (≈11), Part D safety implementation (≈9) | `05_firmware/` |
| **P3** | Kinematics, calibration and safety | Part D maths and validation (≈21) | `07_kinematics/`, `02_requirements/` |
| **P4** | Host GUI, motion and gripper | Part C GUI half (≈9), Part E (20) | `06_host_gui/`, `03_cad/stl/` (gripper) |
| **All** | Shared | Part F (10), Part A (enables everything) | `01_management/`, `08_tests/`, `09_report/`, `10_submission/` |

---

## P1 — Hardware, power and mechanical integration

**Gate G1 — inspect and assemble (power off)**
- [ ] Part inventory: check the 11 STLs in `00_baseline/3d_models/` against Appendix A/B; get the 3MF from WebLearn.
- [ ] Open parts in a slicer; record units, dimensions, warnings, orientation, supports → screenshots in `03_cad/`.
- [ ] Choose material and print strategy and justify it (layer direction at stressed joints).
- [ ] Dry-fit all parts and servos; log every flaw, filing, shim or reprint in `03_cad/flaw_log.csv`.
- [ ] Set each servo to neutral before fitting horns; label joint IDs and direction.
- [ ] Assemble foot → swing → arm links → front plate → gripper, checking free movement after each joint.
- [ ] Cable routing with strain relief; numbered photos in `04_hardware/photos/`.

**Gate G1/G2 — power and wiring**
- [ ] Wiring/schematic diagram and pin/channel table (start from `04_hardware/README.md`).
- [ ] Power budget for 5 × SG90 (stall current) vs. the power module; bulk capacitor; servo-power switch as the emergency disconnect.
- [ ] Power-off checks (polarity, continuity, shorts), then logic-only power and I2C scan, then one servo.
- [ ] `04_hardware/power_test.csv`: rail voltage/current as 1 → 5 servos move; note any brownout or Nano reset.

**Gate G2 — calibration (with P3)**
- [ ] Commission each channel alone: min/max counts, direction, offset, safe limits → `04_hardware/calibration_table.csv`.
- [ ] Backlash/repeatability: approach a reference pose from both directions.
- [ ] Define the HOME pose; repeat calibration after final cable routing and tightening.

**Supports:** protocol-to-servo mapping (P2), every integration test, risk review, physical measurements for P3, gripper printing and fitting for P4.
**Report sections:** Hardware implementation; hardware part of System architecture.

---

## P2 — Embedded firmware and communication

**Gate G3 — audit and protocol**
- [ ] Copy `Arduino Code.cpp` → `05_firmware/micro_arm/micro_arm.ino`, **commit it unchanged**, compile it without servo power and record warnings.
- [ ] Fill `05_firmware/code_audit_issue_log.md` against every audit area in Task 5 (bounds, init, parser, unused safety functions, blocking loops, acos/asin domain, etc.).
- [ ] Write `05_firmware/protocol.md` with P4: `S`, `XY`, `SPEED`, `HOME`, `STOP`, `STATUS`, `RESET_FAULT`; units, bounds, ACK/ERR/DONE format, sequence numbers, timeout.
- [ ] Firmware: PCA9685 init with a safe output state, calibrated per-joint mapping (from P1's table), non-blocking line parser that rejects (never clamps) bad input.

**Gate G5 — safety in firmware (with P3)**
- [ ] State machine: IDLE / VALIDATE / MOVING / STOPPED / FAULT (Figure 5 in the brief).
- [ ] Communication watchdog: hold or stop on timeout; no stale or duplicate commands after reconnect.
- [ ] STOP is high priority and clears the queue; RESET_FAULT never replays the failed command.
- [ ] Port P3's IK and limit checks into the firmware (or agree that the host does them and the firmware re-checks joint limits).

**Gate G6 — motion engine (with P4)**
- [ ] Non-blocking trajectory scheduler with synchronised multi-joint moves and checked intermediate points; STOP and timeout stay responsive during motion.

**Supports:** one-servo commissioning (P1), GUI tests (P4), IK integration (P3), the fault demonstrations.
**Report sections:** Firmware and host interface (firmware part).

---

## P3 — Kinematics, calibration and safety

**Gate G0 — requirements (lead)**
- [ ] Fill `02_requirements/requirements.csv` with measurable requirements (SYS, PWR, COM, KIN, SAFE, SPD, GRIP, TASK, plus accessibility, documentation, lifecycle).
- [ ] System boundary statement and block architecture diagram (power, signal, data and safety boundaries; units; angle conventions; coordinate frames).

**Gate G4 — model and simulation**
- [ ] Frame diagram: origin, axes, zero angles, relative/absolute convention.
- [ ] Measure L1 and L2 axis to axis with P1; record method and uncertainty.
- [ ] Python script in `07_kinematics/`: FK, IK with **both** elbow branches, FK residual per solution, joint-limit filter using P1's calibration, explicit branch-selection policy.
- [ ] Explain how base yaw, swing, wrist linkage and gripper are represented or constrained.
- [ ] Test 5 reachable, 2 unreachable and 1 near-boundary target → `07_kinematics/kin_tests.csv`; set the acceptance threshold **before** looking at results.

**Gate G5 — workspace safety and physical validation**
- [ ] Workspace definition: inner/outer reach, floor/base exclusion, no-go zones; diagram.
- [ ] Measure the physical endpoint against prediction; discuss backlash, link flex, horn alignment and singularities.
- [ ] Run and time the six mandatory fault demos with P2 (out-of-range joint, unreachable target, no-go zone, disconnect, STOP during motion, safe reset) → `08_tests/logs/`.

**Supports:** physical measurements (P1), firmware safety implementation (P2), speed/path tests (P4), report derivations.
**Report sections:** Introduction and requirements; Kinematics and safety.

---

## P4 — Host interface, motion and gripper

**Gate G3 — GUI**
- [ ] Copy `Micro Arm GUI.py` → `06_host_gui/micro_arm_gui.py`, **commit it unchanged**, then extend it.
- [ ] Port/baud selection; connect/disconnect/reconnect with feedback; graceful errors when the port is missing, busy or unplugged.
- [ ] Named sliders for the five joints using calibrated limits; send on release or rate-limit.
- [ ] HOME and STOP with text labels and keyboard shortcuts (not colour only); display ACK/ERR, state and latest position.
- [ ] Host-side input validation; timestamped log file.
- [ ] Run the communication tests with P2 → `08_tests/communication_tests.csv`.

**Gate G6 — speed**
- [ ] Define at least 3 speed settings in real units (deg/s or move duration).
- [ ] Compare abrupt moves vs. baseline step-and-delay vs. the improved profile over ≥3 trajectories: duration, update interval, overshoot/vibration, final error → `08_tests/speed_trials.csv`.
- [ ] Pick one weakness, improve it, repeat the same test (SPD-04).

**Gate G6 — gripper (P1 prints and fits)**
- [ ] Choose ≥2 safe test objects; write gripper requirements.
- [ ] Evaluate the original gear/rack gripper (backlash, friction, contact, alignment).
- [ ] Two concepts + decision matrix → dimensioned CAD change → modified STL in `03_cad/stl/`.
- [ ] 5 trials per object for original **and** improved → `08_tests/gripper_trials.csv`; trade-off evaluation (mass, print time, material, maintenance).

**Supports:** protocol design (P2), physical safety, integrated pick-and-place, presentation lead.
**Report sections:** Firmware and host interface (GUI part); Speed and gripper.

---

## Shared work (everyone)

| Task | Lead | Everyone does |
| --- | --- | --- |
| Team charter, Gantt around G0–G7, contribution matrix | P1 | Review and sign off |
| Risk register (`risk_register.csv`) | P3 | Each adds risks for their own area and owns the mitigation |
| Integration sessions (one per gate, at least weekly) | rotating | Attend; record it in the logbook |
| Integrated tests INT-01..10, pick-and-place ≥5 trials (`08_tests/integrated_tests.csv`) | P4 | All attend; each runs at least two tests |
| Requirements verification matrix | P3 | Each fills the rows for their own area |
| Responsible engineering section (H&S, IP/licensing, accessibility, EDI, sustainability, cost) | P1 | One paragraph each from their area |
| Abstract, conclusion, final edit, release tag `v1.0-rc1` and `10_submission/` | P2 | Review |
| Demo video (3–5 min) and presentation | P4 | Everyone presents their part and can explain the whole architecture |
| **Individual dated logbook** (`logbook_<name>.md`) | — | **Everyone, every working session** |

## Order of work (dependencies)

```
G0  all: charter, requirements, risks, Gantt
G1  P1 assembles ──────────┐   P2 audits code (no power)   P3 derives FK/IK on paper   P4 copies GUI, port selection
G2  P1 + P3 calibrate ─────┼─► calibration table feeds P2 (mapping), P3 (limits), P4 (slider limits)
G3  P2 firmware + P4 GUI + agreed protocol → communication tests
G4  P3 simulation validated (can run in parallel with G2/G3)
G5  P2 + P3 safety state machine, physical XY moves, fault demos
G6  P4 + P2 speed profiles;  P4 + P1 gripper redesign and trials
G7  all: integrated tests, report, tag, demo
```

The calibration table (G2) and the protocol (G3) are the two main hand-overs. Changes to either need sign-off from the affected owner (see `team_charter.md`).

## If the group has three people

- **P1** Hardware, power **and gripper CAD/printing/trials**
- **P2** Firmware, communication **and GUI**
- **P3** Kinematics, safety **and speed-profile testing**
