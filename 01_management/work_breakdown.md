# Work breakdown — who does what

**Deadline for every section: Tuesday 8 December 2026 (week 11).** The test is in week 12, so there is no slack. If you're stuck, tell the group early.

Each person takes responsibility for their section. This file lists exactly what to build and where it goes in the repo. If you're unsure about anything, give the repo link to an AI and ask it about your section, and read the brief in `00_baseline/brief/`.

| Person | Section |
| --- | --- |
| **P1** | Hardware: arm, gripper, power supply, servo wiring |
| **P2** | Arduino code |
| **P3** | Requirements, kinematics maths and safety tests |
| **P4** | Python GUI, speed tests and joint calibration |

## Agreed setup (don't change without checking with the group)

| Item | Decision |
| --- | --- |
| Servo channels on the PCA9685 | 0 Base, 1 Swing, 2 Arm One, 3 Arm Two, 4 Gripper |
| Servo power | 5 V, ≥ 3 A adapter → on/off switch → PCA9685 **V+** terminal. Nano powered from laptop USB. Shared GND |
| Baud rate | 115200 |
| Angle units | Degrees |
| Servo limits | Only from `04_hardware/calibration_table.csv` (P4 fills it in) |

> ⚠️ **Don't run the starter Arduino code on the arm.** `setup()` reads outside the `servoPins` array (`servoPins[0 - 4]`), so the servos don't start in a known position, and its 0–180° mapping can drive joints into their end stops.

---

## P1 — Hardware

**Done**
- [x] Designed, printed and assembled the arm
- [x] Improved gripper design
- [x] Nano wired to the PCA9685 (I2C)

**To do**
- [ ] Build the power supply: 5 V ≥ 3 A adapter → switch → PCA9685 V+/GND; 470–1000 µF capacitor across V+/GND if the board has none
- [ ] Check polarity and shorts with a multimeter before switching on
- [ ] Test it: V+ rail voltage at idle and with 1, 3 and 5 servos moving; note any jitter or Nano reset → `04_hardware/power_test.csv`
- [ ] Connect the servos to channels 0–4 and label each lead
- [ ] Wiring diagram → `04_hardware/wiring_diagram.png`
- [ ] Build evidence: photos of each joint, the wiring and the cable routing → `04_hardware/photos/`; any fit problems or reprints → `03_cad/flaw_log.csv`; improved gripper STL → `current_build/stl/`
- [ ] Hand the arm to P4 for calibration

---

## P2 — Arduino code

- [ ] Copy `00_baseline/sample_code/Arduino Code.cpp` → `05_firmware/micro_arm/micro_arm.ino` and **commit it unchanged** first
- [ ] List the bugs you find in `05_firmware/code_audit_issue_log.md`. Known ones: `servoPins[0 - 4]` index bug; generic 0–180 mapping; `constrain()` silently clamps instead of rejecting; blocking `delay()` loop (STOP can't interrupt); no guard on `acos`; only one IK solution; `isSafePosition()` never called; no timeout; no replies
- [ ] Write the command list in `05_firmware/protocol.md` (agree it with P4): `S <joint> <deg>`, `XY <x> <y>`, `SPEED`, `HOME`, `STOP`, `STATUS`, `RESET_FAULT`, with `ACK` / `ERR` / `DONE` replies
- [ ] Fix the bugs and add the required features:
  - safe start (no movement until HOME)
  - joint limits from the calibration table
  - reject bad commands with no movement
  - STOP that works mid-move
  - timeout if the laptop disconnects
  - FAULT state + RESET_FAULT
  - STATUS reply
  - P3's IK for the `XY` command
- [ ] `05_firmware/README.md`: how to install the library and upload

---

## P3 — Requirements, kinematics and safety

- [ ] Requirements list with IDs and measurable targets → `02_requirements/requirements.csv`
- [ ] Simple block diagram (power, Nano, PCA9685, servos, laptop) → `02_requirements/architecture.png`
- [ ] Risk register → `01_management/risk_register.csv`
- [ ] Measure the two arm link lengths (joint centre to joint centre)
- [ ] Python script `07_kinematics/kinematics.py`: X/Y position → joint angles, both elbow solutions, check the answer with forward kinematics, reject targets outside the joint limits
- [ ] Test it on 5 reachable, 2 unreachable and 1 edge-of-reach target → `07_kinematics/kin_tests.csv`
- [ ] With P2, run the safety demos (out-of-range command, unreachable target, disconnect, STOP, reset) and save the logs → `08_tests/logs/`

---

## P4 — GUI, speed and calibration

**Calibration (do this first; everyone needs the numbers)**
- [ ] With the arm from P1, move one servo at a time in small steps. Record its safe min/max, middle position, direction and backlash. Stop before it buzzes or hits an end stop → `04_hardware/calibration_table.csv`
- [ ] Choose a safe HOME pose for all five joints and add it to the table

**GUI**
- [ ] Copy `00_baseline/sample_code/Micro Arm GUI.py` → `06_host_gui/micro_arm_gui.py` and **commit it unchanged** first
- [ ] Add:
  - port and baud selection with Connect/Disconnect
  - named sliders using the calibrated limits, sending on release
  - HOME and STOP buttons with keyboard shortcuts
  - X/Y input and speed selector
  - a panel showing the Arduino's replies
  - a log file
- [ ] Run the communication tests with P2 → `08_tests/communication_tests.csv`

**Speed**
- [ ] Define 3 speed settings in real units (e.g. 30, 60, 120 deg/s)
- [ ] Time the same moves at each speed; note overshoot or shaking → `08_tests/speed_trials.csv`

---

## Everyone

- [ ] Keep a quick dated log of what you did → `01_management/logbook_<name>.md`. The brief uses it to check individual contribution
- [ ] Add your files and tests to `01_management/contribution_matrix.csv`
- [ ] Be able to explain the whole system, not just your part, for the week 12 test
