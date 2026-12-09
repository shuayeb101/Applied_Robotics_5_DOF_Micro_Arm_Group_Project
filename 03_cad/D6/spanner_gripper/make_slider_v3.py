"""GripperSpannerSlider_v3: hold the slider down on the pinion side too.

Problem
-------
The slider is held in the head only by the 30 deg dovetail on its +x side.
On the -x side (the rack teeth, next to the pinion) nothing is above or under
it, so the slider can rock up on that side, lift the rack out of mesh and come
out of the channel upward or sideways. Head v3's end wall stops it along the
channel, not in these directions.

Change (everything else is the v2 slider, unchanged)
----------------------------------------------------
* A FLANGE along the bottom of the -x side: 0.6 mm thick, reaching out to
  x = -3.4 (0.2 mm inside the channel edge), under the rack teeth.
* The pinion's bottom face sits 0.2 mm above that flange. The pinion is held
  on the spline by its horn screw, so the slider can't lift more than 0.2 mm
  on the pinion side. The dovetail holds the +x side as before.
* Sideways: +x is the dovetail wall, -x is the pinion's teeth (always meshed),
  so with both sides held down it can't come out sideways either.
* A TONGUE along the slanted (dovetail) face, 1.2 mm deep with a flat top,
  running in Head v3's groove (group's idea): the dovetail side can't rock or
  lift out even if the head's thin dovetail lip bends.
* Fits Head v3 only (the tongue needs its groove), the v2 jaw and pinion v3 unchanged. It still goes in
  from the -y end of the channel before the pinion is pressed on.

Run:  python3 make_slider_v3.py   -> ../stl/GripperSpannerSlider_v3.stl + checks
AI-assisted (Claude Code). CAD only: print and dry-fit before relying on it.
"""
import math
import os

import numpy as np
import trimesh

import spanner_gripper as sg
import make_head_v3 as h3

HERE = os.path.dirname(os.path.abspath(__file__))
STL = os.path.join(HERE, "..", "stl")
OUT = os.path.join(STL, "GripperSpannerSlider_v3.stl")
FLANGE_T = 0.6        # pinion bottom is 0.8 mm above the head floor -> 0.2 mm gap
FLANGE_X = -3.4       # channel edge is x = -3.6


def make_slider_v3(p, d, face):
    s = sg.make_slider(p, d, face)
    y0, y1 = face - d['slider_back'], face + d['slider_fwd']
    s += sg.box(FLANGE_X, y0, p['base_t'], -0.74, y1, p['base_t'] + FLANGE_T)
    s += sg.ext_xz(h3.tongue_xz(p), y0, y1)                            # tongue in the head's groove
    return s


def pinion_at(p, d, face):
    """Pinion v2 geometry (same teeth as the printed v3) turned to mesh with the slider."""
    pin = sg.make_pinion(p, d)
    ang = math.degrees((face - p['fixed_face_y'] - p['gap_min']) / d['R'])
    return pin.translate((-p['shaft_x'], -p['shaft_y'], 0)).rotate((0, 0, ang)).translate((p['shaft_x'], p['shaft_y'], 0))


def checks(p, d):
    z = sg.zoff_v2(p)
    head = sg.mount_v2({'head': sg.make_head(p, d)}, p, d)['head']                   # Head v2, for comparison
    import make_head_v3 as h3
    h3m = h3.make_head_v3(p, d)
    lo, hi = p['fixed_face_y'] + p['gap_min'], p['fixed_face_y'] + d['g_max']
    faces = np.linspace(lo, hi, 9)
    ov = lambda a, b: (a ^ b).volume()
    sl = lambda f, dx=0.0, dz=0.0: make_slider_v3(p, d, f).translate((dx, 0, z + dz))
    pn = lambda f: pinion_at(p, d, f).translate((0, 0, z))
    print(f"  slider v3 vs head v3, closed..open: {max(ov(sl(f), h3m) for f in faces):.4f} mm^3")
    print(f"  slider v3 vs pinion,  closed..open: {max(ov(sl(f), pn(f)) for f in faces):.4f} mm^3")
    up = min(ov(sl(f, dz=0.3), pn(f)) + ov(sl(f, dz=0.3), h3m) for f in faces)
    print(f"  whole slider lifted 0.3 mm, closed..open: min overlap {up:.3f} mm^3 (>0 = held down)")
    # the -x (rack) side on its own: if the dovetail side rocks or flexes, what stops the rack side lifting?
    strip = sg.box(-5.0, -10, 0, -0.74, 80, 40)
    for name, mk in (("v2", sg.make_slider), ("v3", make_slider_v3)):
        hit = [ov((mk(p, d, f) ^ strip).translate((0, 0, z + 0.4)), pn(f)) +
               ov((mk(p, d, f) ^ strip).translate((0, 0, z + 0.4)), h3m) for f in faces]
        print(f"  rack side of slider {name} lifted 0.4 mm: min overlap {min(hit):.3f} mm^3 "
              f"({'held by the pinion' if min(hit) > 0 else 'nothing holds it down'})")
    # tongue: if the dovetail's thin upper lip bends open (cut away above the groove), does anything still hold?
    lip = sg.box(3.0, -10, z + h3.TONGUE_Z[1] + h3.GROOVE_CLEAR + 0.3, 11, 80, z + 20)
    h3cut, h2cut = h3m - lip, head - lip
    t3 = min(ov(sl(f, dz=0.5), h3cut) for f in faces)
    t2 = min(ov(sg.make_slider(p, d, f).translate((0, 0, z + 0.5)), h2cut) for f in faces)
    print(f"  dovetail lip bent open, slider lifted 0.5 mm: v2 overlap {t2:.3f}, v3 {t3:.3f} mm^3 "
          f"(v3 > 0 = the tongue still holds it)")
    side = min(ov(sl(f, dx=-0.6), pn(f)) for f in faces)
    sidep = min(ov(sl(f, dx=+0.6), h3m) for f in faces)
    print(f"  pushed 0.6 mm sideways: -x into pinion min {side:.3f}, +x into dovetail wall min {sidep:.3f} mm^3 (>0 = held)")
    ins = max(ov(make_slider_v3(p, d, lo).translate((0, -s, z)), h3m) for s in np.arange(0, 45.1, 1.5))
    print(f"  slid in from the -y end (alone in Head v3): {ins:.4f} mm^3")
    tm = sg.to_trimesh(make_slider_v3(p, d, lo).translate((0, 0, z)))
    v2 = trimesh.load(os.path.join(HERE, "..", "..", "..", "old_data", "other_designs", "superseded_parts", "GripperSpannerSlider_v2.stl"))
    print(f"  slider v3 {tm.volume/1000:.3f} cm^3 (+{(tm.volume - v2.volume)*1.24e-3:.2f} g), watertight {tm.is_watertight}")


if __name__ == "__main__":
    p = dict(sg.P)
    d = sg.derived(p)
    face0 = p['fixed_face_y'] + p['gap_min']
    sg.to_trimesh(make_slider_v3(p, d, face0).translate((0, 0, sg.zoff_v2(p)))).export(OUT)
    print(f"wrote {os.path.relpath(OUT, HERE)}")
    checks(p, d)
