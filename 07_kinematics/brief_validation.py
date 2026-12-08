#!/usr/bin/env python3
"""Supplementary offline tests for CT6056 Part D; AI-assisted draft.

Copy beside kinematics.py and run: python brief_validation.py
No serial, PWM or motor output. Synthetic dimensions and limits only.
"""
import cmath
import csv
import math
from pathlib import Path
from kinematics import demo_configuration, inverse_kinematics, points, Workspace, Rectangle

TOL_MM = 0.01  # fixed before tests, tighter than proposed physical tolerance
ANGLE_TOL_DEG = 1e-6
TARGETS = [(100, 70), (120, 40), (75, 90), (40, 120), (140, 80), (179.9, 0)]

def independently_solve(l1, l2, x, y):
    # Use the cosine rule to determine the signed elbow with atan2,
    # and complex polar geometry to determine the shoulder.
    z = complex(x, y)
    r = abs(z)
    if not abs(l1-l2) <= r <= l1+l2 or r == 0:
        return []
    c = (r*r-l1*l1-l2*l2)/(2*l1*l2)
    c = min(1.0, max(-1.0, c))
    s = math.sqrt(max(0.0, 1-c*c))
    results = []
    for sign in (1, -1):
        q2 = math.atan2(sign*s, c)
        q1 = cmath.phase(z / (l1+l2*cmath.exp(1j*q2)))
        reconstructed = cmath.exp(1j*q1) * (l1+l2*cmath.exp(1j*q2))
        results.append((math.degrees(q1), math.degrees(q2), abs(z-reconstructed)))
    return results

def angular_difference(a, b):
    return abs((a-b+180)%360-180)

def sample_path(g, limits, w, start, end, max_step_deg=1.0):
    """Joint-linear samples, including both endpoints; not swept-volume proof."""
    if not all(math.isfinite(v) for v in (*start, *end, max_step_deg)) or max_step_deg <= 0:
        raise ValueError("Finite angles and positive step required")
    if len(start)!=2 or len(end)!=2:
        raise ValueError("Two joint angles required")
    n=max(1, math.ceil(max(abs(a-b) for a,b in zip(start,end))/max_step_deg))
    if n > 10000:
        raise ValueError("Too many trajectory samples")
    for i in range(n+1):
        q=tuple(a+(b-a)*i/n for a,b in zip(start,end))
        o,e,t=points(g,*q)
        faults=[]
        if any(not lim.accepts(a) for lim,a in zip(limits,q)):
            faults.append("JOINT_LIMIT")
        if not w.endpoint_bounds.contains(*t):
            faults.append("ENDPOINT_WORKSPACE")
        if w.minimum_link_y is not None and min(o[1],e[1],t[1]) < w.minimum_link_y:
            faults.append("LINK_BELOW_CLEARANCE")
        if any(z.intersects_segment(o,e) or z.intersects_segment(e,t) for z in w.no_go):
            faults.append("NO_GO")
        if faults:
            return False, i, n+1, q, ";".join(faults)
    return True,n,n+1,end,"ALL_SAMPLES_ACCEPTED"

def main():
    g,limits,w=demo_configuration()
    rows=[]
    def record(id, expected, observed, ok):
        rows.append((id,expected,observed,"PASS" if ok else "FAIL","SIMULATION ONLY"))
    for i,(x,y) in enumerate(TARGETS,1):
        r=inverse_kinematics(g,x,y,limits,w)
        reference=independently_solve(g.l1,g.l2,x,y)
        if len(r.candidates)==len(reference)==2:
            err=max(angular_difference(c.theta1_deg,a) for c,(a,b,e) in zip(r.candidates,reference))
            err=max(err,max(angular_difference(c.theta2_deg,b) for c,(a,b,e) in zip(r.candidates,reference)))
            residual=max(e for a,b,e in reference)
            ok=err<=ANGLE_TOL_DEG and residual<=TOL_MM and r.selected is not None
            record(f"REF-{i:02}","Both branches agree; angle <= 1e-6 deg, FK <= 0.01 mm",
                   f"Max angle difference {err:.3e} deg; independent FK residual {residual:.3e} mm",ok)
        else:
            record(f"REF-{i:02}","Two branches","Missing branches",False)
    for name,x,y in [("OUTER",181,0),("INNER",10,0)]:
        r=inverse_kinematics(g,x,y,limits,w)
        ok=not independently_solve(g.l1,g.l2,x,y) and r.reason=="GEOMETRIC_UNREACHABLE"
        record(f"REACH-{name}","Unreachable in both implementations",r.reason,ok)
    start,end=(0,45),(60,45)
    clear=sample_path(g,limits,w,start,end)
    record("PATH-01","All 61 samples accepted",str(clear),clear[0] and clear[2]==61)
    blocked=Workspace(w.endpoint_bounds,(Rectangle(102,112,120,132),),w.minimum_link_y)
    start_ok=sample_path(g,limits,blocked,start,start)[0]
    end_ok=sample_path(g,limits,blocked,end,end)[0]
    result=sample_path(g,limits,blocked,start,end)
    record("PATH-02","Endpoints accepted, intermediate no-go intersection rejected",
           f"Endpoints {start_ok}/{end_ok}; sample result {result}",
           start_ok and end_ok and not result[0] and "NO_GO" in result[-1])
    output=Path(__file__).with_name("brief_validation_results.csv")
    with output.open("w",newline="",encoding="utf-8") as f:
        writer=csv.writer(f); writer.writerow(["Test ID","Expected","Observed","Outcome","Scope"]);writer.writerows(rows)
    for row in rows:print(row[0],row[3],row[2])
    passed=sum(row[3]=="PASS" for row in rows)
    print(f"{passed}/{len(rows)} supplementary checks passed (simulation only).")
    return 0 if passed==len(rows) else 1
if __name__=="__main__":raise SystemExit(main())
