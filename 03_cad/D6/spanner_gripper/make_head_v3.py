"""GripperSpannerHead_v3: close the +y end of the slide channel so the slider can't run out.

Problem (build, 9 Dec 2026)
---------------------------
The moving finger falls off: the slider slides out of the head. In v2 the
dovetail channel is open at BOTH ends. Nothing stops the slider at the open
(+y) end except the pinion. At full open the slider's front is only 1.0 mm
from the end of the channel and the rack's back end only ~4.5 mm (1.4 teeth)
past the mesh point. If the servo turns past the designed open angle (pinion
set on the wrong spline tooth, or firmware limits not calibrated), the rack
runs off the pinion and the slider is free to slide out.

Change (everything else is the v2 head, unchanged)
---------------------------------------------------
* A 2 mm END WALL across the channel at the +y end (the head grows 2 mm in +y,
  base plate and plinth too). Its inner face is where the v2 channel ended, so
  the slider hits it 1.0 mm (~7 deg of servo) past full open. At that point the
  rack is still meshed (3.5 mm past the mesh point, more than one tooth).
* The slider now goes in from the -y end (under the fixed jaw, through the
  same channel), BEFORE the head is screwed on (spanner_build step 7/8).
* Slider, jaw and pinion v3 are unchanged.

Run:  python3 make_head_v3.py   -> ../stl/GripperSpannerHead_v3.stl + checks
AI-assisted (Claude Code). CAD only: print and dry-fit before relying on it.
"""
import os
import numpy as np
import spanner_gripper as sg

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "stl", "GripperSpannerHead_v3.stl")
END_T = 2.0          # end wall thickness


def make_head_v3(p, d, end_t=END_T):
    head = sg.make_head(p, d)                                     # v2 head, before the lift
    y1 = d['y_hi']
    head += sg.box(p['x_left'], y1 - 0.01, 0, p['wall_out'], y1 + end_t, p['base_t'])    # base plate
    head += sg.box(-4.6, y1 - 0.01, 0, p['wall_out'], y1 + end_t, p['slider_top'] + 0.5)  # end wall
    z = sg.zoff_v2(p)
    head = sg.mount_v2({'head': head}, p, d)['head']              # plinth, window, counterbores (v2)
    head += sg.box(p['x_left'], y1 - 0.01, p['tab_top'], p['wall_out'], y1 + end_t, z + 0.01)  # plinth under the wall
    return head


def checks(p, d, head):
    z = sg.zoff_v2(p)
    v2 = sg.mount_v2({'head': sg.make_head(p, d)}, p, d)['head']
    ref = sg.to_trimesh(v2).volume
    tm = sg.to_trimesh(head)
    print(f"  v2 head rebuilt: {ref/1000:.3f} cm^3 (STL "
          f"{__import__('trimesh').load(os.path.join(HERE, '..', '..', '..', 'old_data', 'other_designs', 'superseded_parts', 'GripperSpannerHead_v2.stl')).volume/1000:.3f})")
    print(f"  v3 head: {tm.volume/1000:.3f} cm^3 (+{(tm.volume-ref)*1.24e-3:.2f} g solid), watertight {tm.is_watertight}, "
          f"y {tm.bounds[0][1]:.1f}..{tm.bounds[1][1]:.1f}")
    face_lo = p['fixed_face_y'] + p['gap_min']
    face_hi = p['fixed_face_y'] + d['g_max']
    sl = lambda face, dy=0.0: sg.make_slider(p, d, face).translate((0, dy, z))
    ov = lambda a: (a ^ head).volume()
    print(f"  slider vs head, closed .. full open (6 steps): "
          f"{max(ov(sl(f)) for f in np.linspace(face_lo, face_hi, 6)):.4f} mm^3")
    front = face_hi + d['slider_fwd']
    print(f"  full open: slider front y {front:.2f}, end wall at y {d['y_hi']:.2f} -> stops after "
          f"{d['y_hi']-front:.2f} mm ({(d['y_hi']-front)/d['R']*180/np.pi:.1f} deg of servo)")
    print(f"  slider pushed 0.2 mm past that: overlap {ov(sl(face_hi, d['y_hi']-front+0.2)):.3f} mm^3 (>0 = stopped)")
    back = face_hi - d['slider_back'] + (d['y_hi'] - front)
    print(f"  at the stop the rack's back end is {p['shaft_y']-back:.2f} mm past the mesh point "
          f"(tooth pitch {np.pi*p['module']:.2f})")
    ins = max(ov(sl(face_lo, -s)) for s in np.arange(0, 45.1, 1.5))
    print(f"  slider slid in from the -y end (45 mm path, alone in the head): {ins:.4f} mm^3")


if __name__ == "__main__":
    p = dict(sg.P)
    d = sg.derived(p)
    head = make_head_v3(p, d)
    sg.to_trimesh(head).export(OUT)
    print(f"wrote {os.path.relpath(OUT, HERE)}")
    checks(p, d, head)
