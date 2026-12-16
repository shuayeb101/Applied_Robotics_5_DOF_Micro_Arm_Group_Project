"""Spanner gripper v4: open 5 mm wider (max gap 20.5 -> 25.4 mm), same 140 deg of servo.

Problem (Dec 2026)
------------------
The gripper does not open far enough for the group's objects. With Head v3
the gap is 1.0 .. 20.5 mm: gap = 1.0 + R x servo angle, with a pinion of pitch
radius R = 8 mm (m1, 16 teeth) over 140 deg. The old "preset by re-meshing"
trick (move the slider one tooth) no longer works either: Head v3's end wall
stops the slider 1 mm past full open, on purpose, so it can't slide out.

Change
------
* Bigger pinion: m1, 20 teeth (R = 10 mm, tip diameter 22 mm). The same 140 deg
  of servo now moves the jaw 24.4 mm instead of 19.5 mm: the gap is
  1.0 .. 25.4 mm. Closing is unchanged (1.0 mm), so small objects still grip.
* Slider and dovetail channel moved 2 mm in +x (the rack's pitch line sits
  R = 10 mm from the shaft instead of 8 mm). The slider rack is longer
  (34 mm, was 29 mm) so it stays meshed over the longer stroke.
* Head v4 is the Head v3 design rebuilt for the new stroke: same end wall
  (slider stops 1.0 mm past full open with the rack still meshed), same fin
  slot (Slider v4 has the v3 fin), same 2.8 mm screw holes and plinth.
  The head is 5 mm longer at each end (y -7.25 .. 55.2 in the FrontPlate frame).
* Pinion v4 has the supplied gear's spline socket, like pinion v3.
* The jaw is the unchanged Jaw v2 part: it sits 2 mm further in +x because the
  slider does.

Trade-off: grip force at stall drops by 20 % (force = servo torque / R), from
about 22 N to about 18 N. The brief's objects weigh <= 5 g, so this is still a
large margin. The jaw also moves 25 % faster per degree (0.175 mm/deg).

How it is built: the v3 generators are reused unchanged. They are run in a
frame shifted 2 mm in -x (shaft, screw holes, servo window and plate edge all
moved -2 mm), so the mechanism is built 2 mm further from the shaft, and the
result is moved back +2 mm. The mounting features land exactly where v3 has them.

Run:  python3 make_gripper_v4.py  -> ../stl/GripperSpanner{Head,Slider,Pinion}_v4.stl
                                     + gripper_v4_checks.txt
AI-assisted (Claude Code). CAD only: print and dry-fit before relying on it.
"""
import math
import os
import sys

import numpy as np
import trimesh
from shapely.geometry import Polygon

import spanner_gripper as sg
import make_head_v3 as h3
import make_slider_v3 as s3
import make_pinion_v3 as p3

HERE = os.path.dirname(os.path.abspath(__file__))
STL = os.path.join(HERE, "..", "stl")
TEETH = 20
DX = 2.0                     # mechanism shift in +x (R 10 - R 8)
JAW_DX = DX                  # where the unchanged Jaw v2 sits relative to its v2 position


def params():
    p = dict(sg.P)
    p["teeth"] = TEETH
    p["shaft_x"] -= DX
    p["x_left"] -= DX
    p["hole_xy"] = [(x - DX, y) for x, y in p["hole_xy"]]
    w = p["window"]
    p["window"] = (w[0] - DX, w[1], w[2] - DX, w[3])
    return p


def T(m):
    return m.translate((DX, 0, 0))


def head_v4(p, d):
    return T(h3.make_head_v3(p, d))


def slider_v4(p, d, face):
    return T(s3.make_slider_v3(p, d, face).translate((0, 0, sg.zoff_v2(p))))


def jaw_v4(p, d, face):
    return T(sg.make_jaw(p, d, face).translate((0, 0, sg.zoff_v2(p))))


def pinion_v4(p, d, face=None):
    m = s3.pinion_at(p, d, face) if face is not None else sg.make_pinion(p, d)
    return T(m.translate((0, 0, sg.zoff_v2(p))))


def pinion_v4_print(p, d):
    """Pinion v4 with the supplied gear's spline socket (as pinion v3)."""
    pin = sg.to_trimesh(pinion_v4(p, d))
    lo, hi = pin.bounds
    cx, cy, z0 = sg.P["shaft_x"], sg.P["shaft_y"], lo[2]
    sock = p3.gear_socket()
    fill = trimesh.creation.cylinder(radius=p["spline_d"] / 2 + 0.05, height=p3.SPLINE_DEPTH, sections=64)
    fill.apply_translation((cx, cy, z0 + p3.SPLINE_DEPTH / 2))
    star = trimesh.creation.extrude_polygon(Polygon(sock).buffer(0), p3.SPLINE_DEPTH + 1.0)
    star.apply_translation((cx, cy, z0 - 1.0))
    out = trimesh.boolean.union([pin, fill], engine="manifold")
    out = trimesh.boolean.difference([out, star], engine="manifold")
    return out


def checks(p, d, head, log):
    lo, hi = p["fixed_face_y"] + p["gap_min"], p["fixed_face_y"] + d["g_max"]
    faces = np.linspace(lo, hi, 11)
    ov = lambda a, b: (a ^ b).volume()
    worst = {}
    for f in faces:
        sl, jw, pn = slider_v4(p, d, f), jaw_v4(p, d, f), pinion_v4(p, d, f)
        for k, (a, b) in dict(slider_head=(sl, head), jaw_head=(jw, head), slider_pinion=(sl, pn),
                              pinion_head=(pn, head), jaw_pinion=(jw, pn)).items():
            worst[k] = max(worst.get(k, 0.0), ov(a, b))
    log(f"interference, closed .. full open (11 steps), mm^3: "
        + ", ".join(f"{k} {v:.4f}" for k, v in worst.items()))
    front = hi + d["slider_fwd"]
    stop = d["y_hi"] - front
    log(f"full open: slider front y {front:.2f}, end wall y {d['y_hi']:.2f} -> stops {stop:.2f} mm "
        f"({math.degrees(stop / d['R']):.1f} deg of servo) past full open")
    push = ov(slider_v4(p, d, hi).translate((0, stop + 0.2, 0)), head)
    log(f"slider pushed 0.2 mm past the stop: overlap {push:.3f} mm^3 (>0 = stopped by the end wall)")
    back = hi - d["slider_back"] + stop
    log(f"at the stop the rack's back end is {p['shaft_y'] - back:.2f} mm past the mesh point "
        f"(tooth pitch {math.pi * p['module']:.2f} mm)")
    ins = max(ov(slider_v4(p, d, lo).translate((0, -s, 0)), head) for s in np.arange(0, 50.1, 1.5))
    log(f"slider slid in from the -y end (50 mm path, alone in the head): {ins:.4f} mm^3")
    held = min(ov(slider_v4(p, d, f).translate((0, 0, 0.3)), head) for f in faces)
    log(f"slider lifted 0.3 mm: min overlap with head {held:.3f} mm^3 (>0 = held by dovetail/slot roof)")
    side = min(ov(slider_v4(p, d, f).translate((-1.5, 0, 0)), head) for f in faces)
    log(f"slider moved 1.5 mm toward the pinion: min overlap {side:.3f} mm^3 (>0 = fin blocks it)")


def main():
    p = params()
    d = sg.derived(p)
    lines = []
    log = lambda s: (print(s), lines.append(s))
    log(f"pinion m{p['module']:.0f} z{p['teeth']}: pitch R {d['R']:.2f} mm, tip R {d['ra']:.2f} mm")
    log(f"opening {p['gap_min']:.1f} .. {d['g_max']:.2f} mm over {p['travel_deg']:.0f} deg "
        f"({d['R'] * math.pi / 180:.3f} mm/deg); v3: 1.0 .. 20.55 mm (0.140 mm/deg)")
    log(f"grip force at SG90 stall (1.8 kgf.cm): {18000 / d['R'] * 9.81e-3:.1f} N (v3: {18000 / 8 * 9.81e-3:.1f} N)")
    head = head_v4(p, d)
    face0 = p["fixed_face_y"] + p["gap_min"]
    out = {
        "GripperSpannerHead_v4": sg.to_trimesh(head),
        "GripperSpannerSlider_v4": sg.to_trimesh(slider_v4(p, d, face0)),
        "GripperSpannerPinion_v4": pinion_v4_print(p, d),
    }
    for name, tm in out.items():
        tm.export(os.path.join(STL, name + ".stl"))
        b = tm.bounds
        log(f"wrote {name}.stl: {tm.volume / 1000:.3f} cm^3, watertight {tm.is_watertight}, "
            f"x {b[0][0]:.2f}..{b[1][0]:.2f} y {b[0][1]:.2f}..{b[1][1]:.2f} z {b[0][2]:.2f}..{b[1][2]:.2f}")
    log(f"Jaw: print the unchanged GripperSpannerJaw_v2.stl; in the assembly it sits {JAW_DX} mm further in +x")
    checks(p, d, head, log)
    with open(os.path.join(HERE, "gripper_v4_checks.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    sys.exit(main())
