# P3 individual contribution log — draft for student verification

**Project:** CT6056 Applied Robotics, 5-DOF micro arm  
**Member:** P3 — GitHub account quraishelmatador (insert actual name/student ID if required)  
**Date:** 8 December 2026  
**Scope:** Requirements, kinematics, safety validation and contribution evidence.

This log records the work produced in today's AI-assisted session. The student confirmed that the example Python command ran successfully on their own Windows computer. All other activities below are documented as draft artefacts or software tests executed in the AI-assisted workspace, not as independently completed physical lab work. Review, correct and add actual personal actions, dates/times and evidence before submission.

| Date | Activity and outcome | Evidence / files | Status |
|---|---|---|---|
| 2026-12-08 | Reviewed the agreed P3 work breakdown and existing project templates with ChatGPT; identified dependencies on P1/P2/P4. | 01_management/work_breakdown.md | Reviewed with AI assistance |
| 2026-12-08 | Prepared a requirements verification matrix covering 25 proposed requirements and acceptance criteria. Results remain untested. | 02_requirements/requirements.csv | AI-assisted draft |
| 2026-12-08 | Prepared functional architecture showing host, Nano, driver, servos and power paths. | 02_requirements/architecture.png | AI-assisted draft; physical confirmation pending |
| 2026-12-08 | Expanded risk register from 7 to 15 entries; identified owners, controls and provisional residual risks. | 01_management/risk_register.csv | AI-assisted draft; controls not verified |
| 2026-12-08 | Defined proposed planar frame, mathematical model and measurement record; identified measured geometry and calibration as dependencies. | 07_kinematics/frames.png; 07_kinematics/link_measurements.md | AI-assisted draft; actual measurements pending |
| 2026-12-08 | Developed offline Python FK/IK reference with two branches, FK verification, limit and workspace filtering and configurable link lengths. | 07_kinematics/kinematics.py | AI-assisted implementation |
| 2026-12-08 | Installed Python and resolved the initial Windows command-line launch issue; ran the demo command and confirmed it worked. | python kinematics.py 100 70 --demo | Student confirmed successful local execution; retain own screenshot if available |
| 2026-12-08 | Executed the eight numerical tests in the AI-assisted workspace using synthetic L1=100 mm and L2=80 mm; 8/8 matched expected outcomes. | 07_kinematics/run_kin_tests.py; 07_kinematics/kin_tests.csv; 07_kinematics/workspace.png | Numerical evidence only; student should reproduce and review |
| 2026-12-08 | Prepared safety validation plan, traceability table and evidence template for joint tests with P2. | 08_tests/safety_test_plan.md; 08_tests/safety_tests.csv; 08_tests/logs/safety_test_log_template.md | AI-assisted plan; no physical tests performed |
| 2026-12-08 | Prepared handover checklist and draft contribution matrix entry. | 01_management/logbook_quraishelmatador.md; contribution_matrix_p3.csv | Draft; student confirmation pending |

## Decisions and issues

- Two-link planar approximation follows the starter code concept, not a full 5-DOF model.
- The starter's link constants and generic joint bounds are unverified; actual measurements and P4 calibration are required. The solver never sends commands to hardware.
- Both elbow branches must be considered, and invalid targets rejected rather than silently clamped.
- Initial numerical FK tolerance is 0.01 mm (proposed, not physical positioning accuracy). Actual physical accuracy and STOP/watchdog timings need team agreement and measured evidence.
- GitHub integration read access was confirmed, but a branch creation attempt returned a 403. No commits were made by the assistant; the student must verify repository submission.

## Outstanding individual evidence and team dependencies

- [ ] Record actual L1/L2, frame and reference point with P1.
- [ ] Confirm calibrated joint limits and angle mapping with P4.
- [ ] Review and integrate solver logic with P2; do not use synthetic parameters for physical motion.
- [ ] Reproduce numerical tests using approved measured configuration; preserve simulation evidence separately.
- [ ] Attend approved physical validation; record real results, timings and logs with P2.
- [ ] Review/update requirements and residual risk ratings against measured evidence.
- [ ] Commit files to agreed branch and record commit SHA(s).
- [ ] Merge P3 entry into the group contribution matrix; obtain appropriate confirmation.

## AI usage disclosure

ChatGPT was used to inspect available repository files, draft documentation and diagrams, generate the offline Python solver and test runner, execute numerical checks in its workspace, and prepare the contribution log. The student remains responsible for checking, understanding and explaining the work, reproducing results, correcting assumptions and reporting genuine individual contributions. No physical evidence or measurements have been generated by AI.

Student review / corrections: [complete before submission]  
Commit references: [pending]  
Team confirmation: [pending]

### 8 December 2026 — Supplementary kinematics validation

- Executed the supplementary Python validation script on my local computer.
- Successfully passed all 10 numerical tests.
- Cross-checked both inverse kinematics branches using an independent calculation method.
- Verified unreachable target rejection and simulated movement path restrictions.
- Requested actual link dimensions from P1 and servo calibration data from P4.
- Physical validation remains pending.
- Evidence: brief_validation_pass.png and brief_validation_results.csv.
- AI assistance was used to develop the validation script.
