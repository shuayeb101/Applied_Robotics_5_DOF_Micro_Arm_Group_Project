# Work breakdown — what each person builds

Based on the four roles in the CT6056 brief (v3.0). Each person **owns** one area and **supports** the others; the brief moderates individual marks when contribution evidence is unbalanced, so everyone also keeps a dated logbook (`01_management/logbook_<name>.md`).

Every item below is a concrete thing to build or create, with where it goes. Tick them off as they are committed.

**Current status (2026-12-03):** arm printed and assembled; Nano wired to the PCA9685 over I2C; servos not yet plugged into the PCA9685.

| Person | Role | Main marks |
| --- | --- | --- |
| **P1** | Hardware, power and mechanical | Part B (20) |
| **P2** | Firmware and communication | Part C firmware + Part D safety code |
| **P3** | Kinematics, requirements and safety validation | Part D maths and tests |
| **P4** | GUI, speed and gripper | Part C GUI + Part E (20) |

---

## Fixed decisions (agree once, then don't change without sign-off)

| Item | Decision |
| --- | --- |
| Servo channels | PCA9685 ch 0 Base, 1 Swing, 2 Arm One, 3 Arm Two, 4 Gripper (same as the starter code) |
| Servo power | 5 V, ≥ 3 A adapter → switch → PCA9685 **V+** screw terminal. Nano on laptop USB. Shared GND |
| Baud rate | 115200 |
| Angle units | Degrees, physical joint angle after calibration |
| Calibration source | `04_hardware/calibration_table.csv` (P1) is the only source of servo limits |

---

## P1 — Hardware, power and mechanical

### 1. Power setup
- [ ] Get a **5 V DC adapter rated 3 A or more** (barrel-jack or USB-C-to-terminal). Do not use 6 V+ adapters on SG90s, and never 9 V/12 V on V+.
- [ ] Wire it: adapter + → **on/off switch** → PCA9685 **V+** terminal; adapter − → PCA9685 **GND** terminal.
- [ ] Add a 470–1000 µF electrolytic capacitor across V+/GND at the PCA9685 (mind polarity) if the board doesn't have one.
- [ ] Keep the Nano powered from the laptop USB; Nano 5V → PCA9685 VCC, GND → GND, A4 → SDA, A5 → SCL.
- [ ] Before plugging in: multimeter check of polarity and no short between V+ and GND.

### 2. Wiring documentation (`04_hardware/`)
- [ ] `wiring_diagram.png` — labelled block/wiring diagram of the above (draw.io or Fritzing is fine).
- [ ] Pin/channel table (already started in `04_hardware/README.md`): confirm and add wire colours.
- [ ] Power budget table in `04_hardware/README.md`: adapter rating vs. 5 × SG90 (≈ 0.15 A moving, ≈ 0.7 A stall each).

### 3. Plug the servos in
- [ ] Plug the five servos into channels 0–4 in the order above (brown = GND, red = V+, orange = signal).
- [ ] Label each servo lead with its channel number.
- [ ] **Do not run the starter code on the arm** — it has an index bug in `setup()` and its 0–180° mapping may drive joints into hard stops. Use a one-servo test sketch (below) until P2's firmware is ready.

### 4. Commissioning and calibration (with P3)
- [ ] `05_firmware/calibration_sketch/calibration_sketch.ino` — small sketch that only moves one chosen channel when told, and lets you step the pulse count up/down from the Serial Monitor (P2 can review it).
- [ ] I2C scan with servo power off: PCA9685 found at 0x40 → screenshot.
- [ ] One servo at a time: find the safe min/max pulse counts (stop before it buzzes or hits a stop), the neutral count, direction, and the matching physical angle → fill `04_hardware/calibration_table.csv`.
- [ ] Check the horn positions: if a joint's range is lopsided because a horn was fitted off-centre, refit it and note it in the flaw log.
- [ ] Backlash: approach one angle from both sides for each joint, measure the difference.
- [ ] Define the **HOME pose** (counts for all five joints) and check it's reachable without collision.
- [ ] Re-check the calibration after tidying the cables (the brief requires this).

### 5. Power test (`04_hardware/power_test.csv`)
- [ ] Measure the V+ rail with a multimeter: idle, 1 servo moving, 3 moving, all 5 moving, and one joint gently held (stall).
- [ ] Note any jitter, Nano reset, heat. If something goes wrong, that's your diagnosed fault: fix it and repeat the test.
- [ ] Demonstrate the switch cutting servo power while the arm moves (short video in `04_hardware/photos/`).

### 6. Build evidence (`03_cad/`, `04_hardware/photos/`)
- [ ] Part inventory table: the 11 STLs, quantity, print settings and material you used.
- [ ] Slicer screenshots of the parts (units, orientation, supports) and a short justification of the print strategy.
- [ ] `03_cad/flaw_log.csv`: every fit problem, filing, reprint or shim from the build (from memory and by inspecting the arm now).
- [ ] Numbered photos: any you took during the build, plus close-ups now of each joint, horn, cable route and the wiring. The brief asks for "each major stage"; if you don't have stage photos, say so honestly and photograph each joint instead.
- [ ] Cable routing: tie and strain-relieve the leads so the base and arm can move through their full range without pulling.

### 7. Hardware evaluation (for the report)
- [ ] Limitations: SG90 torque, plastic gear backlash, print tolerances, cable strain, power headroom.

### Support duties
- Measure L1, L2 axis to axis with P3.
- Print and fit P4's improved gripper parts.
- Attend all integration tests; run INT-10 (power/mechanical observation).
- Lead the charter, Gantt and contribution matrix; write the Hardware implementation and Responsible engineering (H&S, sustainability, cost) sections of the report.

---

## P2 — Firmware and communication

### 1. Baseline audit (`05_firmware/`)
- [ ] Copy `00_baseline/sample_code/Arduino Code.cpp` → `05_firmware/micro_arm/micro_arm.ino`; **commit it unchanged**.
- [ ] Compile it (Arduino IDE, Adafruit PWM Servo Driver library) with servo power off; save warnings/errors.
- [ ] `code_audit_issue_log.md`: one row per issue with the brief's audit areas. Known issues to start with: `servoPins[0 - 4]` index bug; generic 0–180 → 150–600 mapping; `constrain()` silently clamps instead of rejecting; blocking `while`/`delay()` moves (STOP can't interrupt); `acos` with no domain guard; only one IK branch; `isSafePosition()` never called; no timeout; no ACK/status; `toInt()` accepts garbage as 0.

### 2. Protocol (`05_firmware/protocol.md`, agreed with P4)
- [ ] Commands `S`, `XY`, `SPEED`, `HOME`, `STOP`, `STATUS`, `RESET_FAULT` with units, bounds, reply format (`ACK`, `ERR <code> <field>`, `DONE`), sequence numbers and the timeout value.

### 3. Firmware (`05_firmware/micro_arm/`)
- [ ] Safe start-up: no pulses until HOME is requested; then HOME slowly, one joint at a time.
- [ ] Calibrated mapping per joint from `calibration_table.csv` (pulse ↔ degrees, direction, offset, limits).
- [ ] Non-blocking line parser: rejects unknown commands, missing fields, non-numbers, out-of-range values — **no motion** on any error.
- [ ] State machine: IDLE → VALIDATE → MOVING → IDLE, plus STOPPED and FAULT (Figure 5 in the brief).
- [ ] Communication watchdog: no message for N ms during motion → hold and report fault.
- [ ] STOP clears the queue; RESET_FAULT doesn't replay the failed command.
- [ ] `STATUS` reply: state, joint positions, speed, last error.
- [ ] Integrate P3's IK and workspace checks for `XY` (both branches, limit filter, branch policy).
- [ ] Non-blocking trajectory engine (with P4): all joints start and finish together; intermediate points checked; STOP stays responsive.
- [ ] `05_firmware/README.md`: dependencies, how to build/upload, version.

### Support duties
- Review P1's calibration sketch; help with one-servo commissioning.
- Run the communication tests with P4 and the fault demos with P3.
- Write the Firmware part of the report; own the release tag `v1.0-rc1` and `10_submission/`.

---

## P3 — Kinematics, requirements and safety validation

### 1. Requirements and architecture (`02_requirements/`) — first week
- [ ] `requirements.csv`: measurable requirements with IDs (SYS, PWR, COM, KIN, SAFE, SPD, GRIP, TASK, accessibility, documentation). E.g. "SAFE-02: on loss of serial for > 500 ms during motion, arm holds within 100 ms".
- [ ] System boundary statement (controller, driver, servos, supply, host, task objects, workspace).
- [ ] `architecture.png`: block diagram with power, signal, data and safety boundaries.
- [ ] `01_management/risk_register.csv`: initial risks (lead; others add theirs).

### 2. Kinematic model (`07_kinematics/`)
- [ ] `frames.png`: frame diagram — origin, axes, zero angles, positive directions, which joints are in the planar model.
- [ ] Measure L1, L2 (axis to axis) with P1; record method and uncertainty.
- [ ] `kinematics.py`: FK; IK returning **both** elbow branches; FK residual check; joint-limit filter using `calibration_table.csv`; branch-selection policy; workspace and no-go-zone check.
- [ ] `kin_tests.csv`: 5 reachable, 2 unreachable, 1 near-boundary target; set the residual threshold before running.
- [ ] `workspace.png`: reachable area plot with no-go zones (floor, base, behind the arm).
- [ ] Short write-up of how base yaw, swing, wrist and gripper are handled.

### 3. Physical validation and safety tests (`08_tests/`)
- [ ] Send the same targets to the real arm; measure where the gripper actually goes (ruler/grid paper); fill the physical-error column.
- [ ] Run and time the 6 mandatory fault demos with P2: out-of-range joint, unreachable XY, no-go zone, disconnect during motion, STOP during motion, safe reset → logs in `08_tests/logs/`, videos.

### Support duties
- Help P1 with calibration measurements; help P2 port IK to the Arduino; help P4 with path checks during speed tests.
- Own the requirements verification matrix; write the Introduction/requirements and Kinematics and safety sections.

---

## P4 — GUI, speed and gripper

### 1. GUI (`06_host_gui/`)
- [ ] Copy `Micro Arm GUI.py` → `06_host_gui/micro_arm_gui.py`; **commit it unchanged**.
- [ ] Port + baud dropdowns, Connect/Disconnect buttons, clear connection status; handle missing/busy/unplugged port without crashing.
- [ ] Five named sliders (Base, Swing, Arm One, Arm Two, Gripper) using limits from `calibration_table.csv`; send on release.
- [ ] HOME and STOP buttons with text labels and keyboard shortcuts (e.g. Space = STOP, H = HOME).
- [ ] X/Y entry box for Cartesian moves; speed selector.
- [ ] Reply panel showing ACK/ERR/state/positions; timestamped log file saved for every session.
- [ ] `06_host_gui/README.md`: install and run instructions.
- [ ] Run the 7 communication tests with P2 → `08_tests/communication_tests.csv`.

### 2. Speed (`08_tests/speed_trials.csv`)
- [ ] Define 3 speed settings in real units (e.g. 30, 60, 120 deg/s).
- [ ] Time the same 3 moves with abrupt jump vs. starter-code stepping vs. new profile (phone slow-motion video works); record duration, overshoot, final error.
- [ ] Find one weakness, improve it (with P2), repeat the test (SPD-04).

### 3. Gripper (`03_cad/`, P1 prints)
- [ ] Pick 2 safe test objects (e.g. foam cube, plastic bottle cap); write gripper requirements (opening range, success rate, no slip).
- [ ] Evaluate the original gripper: 5 trials per object → `08_tests/gripper_trials.csv`; note backlash, friction, contact problems.
- [ ] Sketch 2 improvement concepts + decision matrix.
- [ ] Dimensioned CAD change → `03_cad/stl/<Part>_v2.stl` + source file + slicer screenshot.
- [ ] Repeat 5 trials per object with the improved gripper; trade-off write-up (mass, print time, material, maintenance).

### Support duties
- Agree the protocol with P2; lead the integrated pick-and-place tests (INT-09, at least 5 trials).
- Write the GUI and Speed/gripper sections; lead the demo video and presentation.

---

## Everyone

- [ ] Dated logbook every session (`01_management/logbook_<name>.md`).
- [ ] Attend each integration session; update `contribution_matrix.csv` with your files, tests and faults found.
- [ ] Add your risks to the risk register and your rows to the verification matrix.
- [ ] Run at least two of INT-01..10 (`08_tests/integrated_tests.csv`).
- [ ] Be able to explain the whole system (power → Nano → PCA9685 → servos; protocol; IK; safety states) for the questioning.

## Order of work

```
Now   P1: power + plug servos in + calibration sketch    P2: audit + protocol    P3: requirements + FK/IK in Python    P4: GUI skeleton
  ↓   P1 + P3: calibration table  ──► feeds P2 mapping, P3 limits, P4 slider ranges
  ↓   P2 firmware + P4 GUI → communication tests (G3)
  ↓   P3 IK into firmware → physical XY moves + fault demos (G5)
  ↓   P4 + P2 speed profiles;  P4 + P1 gripper redesign and trials (G6)
End   all: integrated tests, report, tag v1.0-rc1, demo (G7)
```

## If the group has three people

- **P1** Hardware, power **and gripper CAD/printing/trials**
- **P2** Firmware, communication **and GUI**
- **P3** Kinematics, safety **and speed-profile testing**
