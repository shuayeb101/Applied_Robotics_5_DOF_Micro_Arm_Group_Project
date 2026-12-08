# P3 — safety validation plan (draft)

**Project:** CT6056 Applied Robotics, 5-DOF micro arm  
**Owners:** P3 (validation and evidence), P2 (firmware), P1 (hardware), P4 (calibration and GUI)  
**Status:** Prepared for review; physical tests NOT RUN.

## Purpose and dependencies

Verify that invalid movement requests, communication faults and operator stop/reset commands do not cause unintended motion. The draft protocol is 115200 baud, newline-terminated commands, angles in degrees and XY in millimetres. Agree the final syntax, error codes, state transitions and acceptance timings with P2 before the tests. This plan is not authorization to energise or move the arm.

### Pre-test gate (all must be confirmed by the team and lab supervisor)

- [ ] P1 has checked the assembled arm, secure base, cabling, supply, accessible independent power cutoff and mechanical condition.
- [ ] P4 has completed the calibrated joint ranges, direction/offset mapping and safe HOME pose.
- [ ] P3 and P1 have confirmed actual L1/L2, coordinate frame, tool point and workspace/excluded areas.
- [ ] P2 has reviewed and tested revised firmware with servo actuation inhibited. Do not run the unmodified starter code.
- [ ] P2 and P4 agree protocol, watchdog timeout, STOP response limit and reset behaviour.
- [ ] Test area is clear, unloaded where suitable, people remain outside the motion envelope, and movement is approved by the lab supervisor. A second person monitors the independent power cutoff; consider loss of holding torque and falling links.
- [ ] Record firmware and GUI revisions, calibration/geometry revision and test equipment.
- [ ] Pause if any prerequisite is absent: perform offline/logic-only checks, and mark physical tests BLOCKED, not PASS.

First perform software/logic-only verification with servo actuation inhibited. Powered demonstrations require separate supervisor-approved conditions, a verified low-risk pose and path, and a verified means of stopping/isolation. Do not intentionally cause a collision, stall, hard-stop impact, overload or place a person within the movement envelope. The software STOP is not an independent emergency-stop system.

## Fault demonstrations

The values below are descriptions, not ready-to-send actuator commands. P2/P4 must confirm actual test inputs and the final protocol before use. In particular, the demo dimensions from kinematics.py must never be used as physical dimensions.

| Test | Fault / feature | Expected behaviour | Evidence |
|---|---|---|---|
| SAFE-T01 | Startup / HOME | No unintended commanded motion on startup; only an explicitly permitted HOME can initiate the homing sequence; valid state reported. | Startup trace and observed video |
| SAFE-T02 | Out-of-range joint target | An S request outside the verified calibrated range is rejected; no commanded motion; explicit field/reason error. Do not drive to a mechanical stop. | Input, reply, before/after state |
| SAFE-T03 | Geometrically unreachable XY | An XY target outside measured geometric reach is rejected; no commanded motion. | Target, measured lengths, error reply |
| SAFE-T04 | No-go zone | A geometrically reachable but prohibited target is rejected without commanding a trajectory. Verify in offline/logic-only mode first; never deliberately move into the prohibited area. | Workspace definition, target, rejection |
| SAFE-T05 | Communication loss | In controlled approved condition, the watchdog stops/holds commanded movement and enters defined fault state after communication loss; stale command cannot resume. | Timestamped last valid message/link-loss indication, state and movement evidence |
| SAFE-T06 | STOP | Explicit STOP is accepted at highest priority; commanded motion ceases/holds, pending motion is cleared; record response timing. | STOP receipt, state, visible motion evidence |
| SAFE-T07 | Safe reset / reconnect | Explicit permitted RESET_FAULT after fault cleared; state reported; old targets not replayed. No automatic motion. | Fault state, reset reply, observation |
| SAFE-T08 | Invalid command parser | Unknown, missing, malformed or nonnumeric command rejected; no unintended movement. | Raw command/reply pairs and state |

Traceability and results: safety_tests.csv. SAFE-T02 through SAFE-T07 cover the six fault scenarios in the earlier detailed work breakdown. Startup and parser are additional integration checks.

## Timing acceptance

The current protocol leaves timeout unspecified. The proposed requirements draft suggests a **500 ms watchdog, then response within a further 100 ms**, and **STOP response within 100 ms** of valid command receipt. These are engineering proposals for P2/P4 agreement, not validated hardware safety guarantees. Record the agreed values and timing method before judging PASS/FAIL.

Use comparable timestamps and note their resolution. Log software fault/STOP state transition separately from observed physical motion cessation; an ACK alone is not evidence of physical stopping. If using a video, record frame rate and uncertainty, and ensure the relevant event and movement can be correlated. Never substitute estimated timings for measured ones.

## Test outcomes and evidence

Record date/time, test ID, operator/observer, versions, confirmed parameters, exact stimulus, raw controller replies, measured timings, observed motion, pass/fail/blocked, any corrective action, and retest reference. Use the log template in logs/ and the repository's naming convention: <testID>_<YYYY-MM-DD>_<HHMM>.log. Keep original logs; do not overwrite failed evidence. If any unexpected movement, abnormal sound, overheating, cable interference or loss of control occurs, stop the session according to the lab procedure and investigate before resuming.

A numerical pass is not a physical PASS. Keep actual results blank until observed. Only update the shared requirements verification matrix and integrated test rows when evidence is available; coordinate with the other owners before changing their files.

## Source and limitations

Group work breakdown, draft 05_firmware/protocol.md, 08_tests/integrated_tests.csv, P3 requirements and risk register. General safe-use/inspection/isolation principles are informed by HSE guidance:
- https://www.hse.gov.uk/work-equipment-machinery/puwer-overview.htm
- https://www.hse.gov.uk/work-equipment-machinery/inspection.htm
- https://www.hse.gov.uk/work-equipment-machinery/maintenance.htm

The university lab's approved procedures and supervisor's instructions govern any actual powered tests. This is a student prototype validation plan, not a certification or legal compliance assessment.

AI-assisted draft for team review; disclose under repository working rules.
