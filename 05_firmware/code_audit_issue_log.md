# Code audit issue log — Arduino baseline

Compile the untouched baseline with servo power **off** first and record every warning/error here.

| ID | File / line | Issue | Risk | Fix | Commit | Status |
| --- | --- | --- | --- | --- | --- | --- |
| A-01 | `setup()` | `pwm.setPWM(servoPins[0 - 4], …)` evaluates to `servoPins[-4]`: out-of-bounds read; servos never initialised | Undefined start-up position | Invalid array indexing replaced with bounded initialisation and disarmed startup in the firmware draft. | | Untested |
| A-02 | `isSafePosition()` | Defined but never called | Workspace limits not enforced | Preliminary joint-limit, workspace and path checks implemented. Physical workspace and HOME position remain unverified. | | Partially addressed |
| A-03 | `inverseKinematics()` | `acos` input not clamped; only one elbow branch; no offsets; link lengths placeholder 10.0 | NaN or wrong pose | Both mathematical IK branches, numerical validation and reachability checks implemented. Link lengths and servo offsets require calibration. | | Partially addressed |
| A-04 | `moveServoSmooth()` | Out-of-range targets silently clamped by `constrain` | Hides invalid commands | Strict angle validation and error responses implemented to replace silent clamping. | | Untested |
| A-05 | `moveServoSmooth()` | Blocking `while` + `delay()` loop | STOP / timeout can't be handled mid-move | Non-blocking, synchronised motion interpolation implemented to replace blocking movement loops. | | Untested |
| A-06 | `loop()` | No STOP, HOME, STATUS, ACK or timeout; `toInt()` returns 0 on bad input | Malformed input can command 0° | Strict command parsing, safety commands, acknowledgement responses and communication timeout implemented. | | Untested |
| A-07 | Pulse mapping | Generic `map(0–180 → 150–600)`; 600 counts ≈ 2.9 ms is past the SG90's typical range | Servo driven into end stop | Strict command parsing, safety commands, acknowledgement responses and communication timeout implemented. | | Untested |
