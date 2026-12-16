#!/usr/bin/env python3
"""Run the eight required CT6056 P3 tests using synthetic demo parameters.

Place beside kinematics.py and run: python run_kin_tests.py
The generated CSV uses the group's original 9-column template. All physical
results remain pending. This script does not connect to hardware.
AI-assisted; review and disclose under repository working rules.
"""
import argparse
import csv
import math
from datetime import datetime, timezone
from pathlib import Path
from kinematics import demo_configuration, inverse_kinematics, FK_TOL_MM

# Expected outcomes are defined before execution.
TESTS = (
    ("KIN-01", 100, 70, "MODEL_ACCEPTED", None),
    ("KIN-02", 120, 40, "MODEL_ACCEPTED", None),
    ("KIN-03", 75, 90, "MODEL_ACCEPTED", None),
    ("KIN-04", 40, 120, "MODEL_ACCEPTED", None),
    ("KIN-05", 140, 80, "MODEL_ACCEPTED", None),
    ("KIN-B1 (near boundary)", 179.9, 0, "MODEL_ACCEPTED", None),
    ("KIN-U1 (unreachable)", 181, 0, "REJECTED", "GEOMETRIC_UNREACHABLE"),
    ("KIN-U2 (limit-violating)", 20.1, 0, "REJECTED", "NO_VALID_BRANCH"),
)
HEADER = [
    "Target ID", "Target x (mm)", "Target y (mm)", "IK branch A (deg)",
    "IK branch B (deg)", "Chosen branch and reason", "FK residual (mm)",
    "Physical result/error (mm)", "Pass/fail",
]

def angle_pair(candidate):
    if candidate is None:
        return "N/A"
    tag = "accepted" if candidate.accepted else "rejected: " + "|".join(candidate.reasons)
    return f"({candidate.theta1_deg:.6f}; {candidate.theta2_deg:.6f}) [{tag}]"

def run_tests(output):
    geometry, limits, workspace = demo_configuration()
    assert FK_TOL_MM == 0.01, "Numerical tolerance changed; review test criteria"
    rows, passed = [], 0
    for ident, x, y, expected, rejection_reason in TESTS:
        result = inverse_kinematics(geometry, x, y, limits, workspace)
        candidates = {c.branch: c for c in result.candidates}
        a, b = candidates.get("A_POSITIVE"), candidates.get("B_NEGATIVE")
        residual_ok = all(math.isfinite(c.residual_mm) and c.residual_mm <= FK_TOL_MM
                          for c in result.candidates)
        if expected == "MODEL_ACCEPTED":
            ok = (result.status == expected and result.selected is not None
                  and a is not None and b is not None and residual_ok
                  and result.selected.accepted)
        else:
            ok = (result.status == expected and result.selected is None
                  and result.reason == rejection_reason and residual_ok)
            if rejection_reason == "GEOMETRIC_UNREACHABLE":
                ok = ok and not result.candidates
            else:
                ok = ok and a is not None and b is not None and all(
                    not c.accepted and "ELBOW_LIMIT" in c.reasons for c in (a, b)
                )
        if ident.startswith("KIN-B1"):
            ok = ok and result.selected is not None and abs(result.selected.theta2_deg) < 5
        passed += bool(ok)
        chosen = (result.selected.branch + "; " if result.selected else "None; ") + result.reason
        chosen = "DEMO ONLY; " + chosen
        # Worst residual of both mathematical branches; N/A if no geometry solution.
        residual = (f"{max(c.residual_mm for c in result.candidates):.6e}"
                    if result.candidates else "N/A")
        rows.append([ident, x, y, angle_pair(a), angle_pair(b), chosen, residual,
                     "PENDING - no hardware test performed",
                     "PASS (numerical only)" if ok else "FAIL (numerical)"])
        print(f"{ident:25} ({x:6}, {y:6})  {'PASS' if ok else 'FAIL'}  {result.status}")
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", newline="", encoding="utf-8") as handle:
        writer = csv.writer(handle)
        writer.writerow(HEADER)
        writer.writerows(rows)
    print(f"\n{passed}/{len(TESTS)} numerical tests passed. File: {output}")
    print("Synthetic geometry: L1=100 mm, L2=80 mm; no physical validation.")
    print(f"Run: {datetime.now(timezone.utc).isoformat()}")
    return passed == len(TESTS)

if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, default=Path("kin_tests.csv"))
    args = p.parse_args()
    raise SystemExit(0 if run_tests(args.output) else 1)
