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
* A SLOT cut UP into the head's slanted (dovetail) part for slider v3's fin
  (group's idea). The fin hooks behind the slot's inner lip, so the slider
  can't slide sideways off the dovetail or rock out of it. The dovetail wall
  is raised to z 10 (outside the jaw's path) to give the slot a 2.5 mm roof.
  The slot stops at the end wall.
* The slider now goes in from the -y end (under the fixed jaw, through the
  same channel), BEFORE the head is screwed on (spanner_build step 7/8).
* The 2 head screw holes are opened from 2.3 to 2.8 mm (build: the printed v2
  holes were too small for the screws and had to be drilled).
* Use with GripperSpannerSlider_v3 (fin); jaw v2 and pinion v3 unchanged.

Run:  python3 make_head_v3.py   -> old_data/.../spanner_gripper_v3/GripperSpannerHead_v3.stl (archived) + checks
AI-assisted (Claude Code). CAD only: print and dry-fit before relying on it.
"""
import os
import numpy as np
import spanner_gripper as sg

HERE = os.path.dirname(os.path.abspath(__file__))
# Superseded by Head v4 (make_gripper_v4.py, which reuses this file). Running this
# file rebuilds the archived v3 head in old_data.
OUT = os.path.join(HERE, "..", "..", "old_data", "other_designs", "superseded_parts", "spanner_gripper_v3", "GripperSpannerHead_v3.stl")
END_T = 2.0          # end wall thickness
# Tongue (fin) up into the dovetail (group's idea, 9 Dec 2026): a fin stands UP from the
# slider's slanted face into a slot cut up into the head's slanted (diagonal) part. The
# slider can then neither slide sideways off the dovetail nor rock out of it; the
# dovetail and the slot's roof stop it lifting.
FIN_X = (5.6, 6.8)   # fin, across x (pre-lift frame: slider bottom at z 2)
FIN_TOP = 7.2        # fin top
SLOT_CLEAR = 0.25    # slot = fin + this all round
WALL_TOP = 10.0      # dovetail wall raised from 8.6 (x >= WALL_X only, clear of the jaw at x <= 4.2)
WALL_X = 4.6
SCREW_D = 2.8        # head screw holes: v2 modelled 2.3 mm, which printed too small (had to be drilled)


def slant_z(p, x):
    """z of the slider's slanted (dovetail) face at x."""
    b, t = p['base_t'], p['slider_top']
    return b + (p['slider_right_bot'] - x) * (t - b) / (p['slider_right_bot'] - p['slider_right_top'])


def fin_xz(p, grow=0.0):
    """(x, z) outline of the fin (grow = 0) or the head's slot (grow = SLOT_CLEAR)."""
    x0, x1 = FIN_X[0] - grow, FIN_X[1] + grow
    zb = lambda x: max(slant_z(p, x) - (0.3 if grow else 0.6), p['base_t'] + 0.05)
    return [(x0, zb(x0)), (x1, zb(x1)), (x1, FIN_TOP + grow), (x0, FIN_TOP + grow)]


def make_head_v3(p, d, end_t=END_T):
    head = sg.make_head(p, d)                                     # v2 head, before the lift
    y1 = d['y_hi']
    head += sg.box(p['x_left'], y1 - 0.01, 0, p['wall_out'], y1 + end_t, p['base_t'])    # base plate
    head += sg.box(-4.6, y1 - 0.01, 0, p['wall_out'], y1 + end_t, p['slider_top'] + 0.5)  # end wall
    head += sg.box(WALL_X, d['y_lo'], p['slider_top'], p['wall_out'], y1 + end_t, WALL_TOP)  # thicker roof over the slot
    head -= sg.ext_xz(fin_xz(p, SLOT_CLEAR), d['y_lo'] - 1, y1)          # slot, stops at the end wall
    z = sg.zoff_v2(p)
    head = sg.mount_v2({'head': head}, p, d)['head']              # plinth, window, counterbores (v2)
    head += sg.box(p['x_left'], y1 - 0.01, p['tab_top'], p['wall_out'], y1 + end_t, z + 0.01)  # plinth under the wall
    for hx, hy in p['hole_xy']:                                   # bigger screw holes (build: v2 too small)
        head -= sg.cyl(hx, hy, -1, 80, SCREW_D / 2, 32)
    return head


def checks(p, d, head):
    z = sg.zoff_v2(p)
    v2 = sg.mount_v2({'head': sg.make_head(p, d)}, p, d)['head']
    ref = sg.to_trimesh(v2).volume
    tm = sg.to_trimesh(head)
    print(f"  v2 head rebuilt: {ref/1000:.3f} cm^3 (STL "
          f"{__import__('trimesh').load(os.path.join(HERE, '..', '..', 'old_data', 'other_designs', 'superseded_parts', 'GripperSpannerHead_v2.stl')).volume/1000:.3f})")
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
