"""GripperSpannerSlider_v3: lock the slider into the dovetail so it can't come out
upward or sideways.

Problem
-------
The slider is held in the head only by the 30 deg dovetail on its +x side.
On the -x side (the rack teeth, next to the pinion) nothing holds it, so if the
dovetail's thin lip bends, the slider can shift sideways off the dovetail, lift
the rack out of mesh and come out. Head v3's end wall stops it along the
channel, not in these directions.

Change (group's idea; everything else is the v2 slider, unchanged)
--------------------------------------------------------------------
* A FIN standing UP from the slider's slanted (dovetail) face, 1.2 mm thick,
  at x 5.6..6.8, up to z 7.2 (pre-lift frame). It runs in Head v3's slot,
  which goes up into the head's slanted part, with 0.25 mm clearance.
* Sideways: the fin hooks behind the slot's inner lip, so the slider can't
  move off the dovetail toward the pinion. Upward: the dovetail and the slot
  roof stop it. Along the channel: Head v3's end wall.
* Nothing goes under the pinion (an earlier flange did; there is little or no
  room there on the real gripper, so it was removed).
* Fits Head v3 only (the fin needs the slot). Jaw v2 and pinion v3 unchanged.
  It goes in from the -y end of the channel before the pinion is pressed on.

Run:  python3 make_slider_v3.py   -> old_data/.../spanner_gripper_v3/GripperSpannerSlider_v3.stl (archived) + checks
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
# Superseded by Slider v4 (make_gripper_v4.py, which reuses this file). Running this
# file rebuilds the archived v3 slider in old_data.
OUT = os.path.join(HERE, "..", "..", "old_data", "other_designs", "superseded_parts", "spanner_gripper_v3", "GripperSpannerSlider_v3.stl")
V2 = os.path.join(HERE, "..", "..", "old_data", "other_designs", "superseded_parts", "GripperSpannerSlider_v2.stl")


def make_slider_v3(p, d, face):
    s = sg.make_slider(p, d, face)
    y0, y1 = face - d['slider_back'], face + d['slider_fwd']
    s += sg.ext_xz(h3.fin_xz(p), y0, y1)                       # fin up into the head's slot
    return s


def pinion_at(p, d, face):
    """Pinion v2 geometry (same teeth as the printed v3) turned to mesh with the slider."""
    pin = sg.make_pinion(p, d)
    ang = math.degrees((face - p['fixed_face_y'] - p['gap_min']) / d['R'])
    return pin.translate((-p['shaft_x'], -p['shaft_y'], 0)).rotate((0, 0, ang)).translate((p['shaft_x'], p['shaft_y'], 0))


def checks(p, d):
    z = sg.zoff_v2(p)
    h2m = sg.mount_v2({'head': sg.make_head(p, d)}, p, d)['head']       # Head v2, for comparison
    h3m = h3.make_head_v3(p, d)
    lo, hi = p['fixed_face_y'] + p['gap_min'], p['fixed_face_y'] + d['g_max']
    faces = np.linspace(lo, hi, 9)
    ov = lambda a, b: (a ^ b).volume()
    sl = lambda f, dx=0.0, dz=0.0: make_slider_v3(p, d, f).translate((dx, 0, z + dz))
    s2 = lambda f, dx=0.0, dz=0.0: sg.make_slider(p, d, f).translate((dx, 0, z + dz))
    jw = lambda f: sg.make_jaw(p, d, f).translate((0, 0, z))
    pn = lambda f: pinion_at(p, d, f).translate((0, 0, z))
    print(f"  slider v3 vs head v3, closed..open: {max(ov(sl(f), h3m) for f in faces):.4f} mm^3")
    print(f"  jaw v2 vs head v3 (raised dovetail wall), closed..open: {max(ov(jw(f), h3m) for f in faces):.4f} mm^3")
    print(f"  slider v3 vs pinion, closed..open: {max(ov(sl(f), pn(f)) for f in faces):.4f} mm^3")
    print(f"  slider v3 lifted 0.3 mm: min overlap with head v3 {min(ov(sl(f, dz=0.3), h3m) for f in faces):.3f} mm^3 (>0 = held)")
    # sideways escape: shift toward the pinion (pinion left out, as if the rack had jumped) then lift
    for dx in (0.6, 1.5):
        e2 = min(ov(s2(f, -dx, 1.0), h2m) for f in faces)
        e3 = min(ov(sl(f, -dx, 0.0), h3m) for f in faces)
        print(f"  slider moved {dx} mm toward the pinion: v2 then lifted 1 mm overlap {e2:.3f} "
              f"(0 = free to come out), v3 overlap {e3:.3f} mm^3 (>0 = fin blocks it)")
    ins = max(ov(make_slider_v3(p, d, lo).translate((0, -s, z)), h3m) for s in np.arange(0, 45.1, 1.5))
    print(f"  slid in from the -y end (alone in Head v3): {ins:.4f} mm^3")
    tm = sg.to_trimesh(make_slider_v3(p, d, lo).translate((0, 0, z)))
    v2 = trimesh.load(V2)
    print(f"  slider v3 {tm.volume/1000:.3f} cm^3 (+{(tm.volume - v2.volume)*1.24e-3:.2f} g), watertight {tm.is_watertight}")


if __name__ == "__main__":
    p = dict(sg.P)
    d = sg.derived(p)
    face0 = p['fixed_face_y'] + p['gap_min']
    sg.to_trimesh(make_slider_v3(p, d, face0).translate((0, 0, sg.zoff_v2(p)))).export(OUT)
    print(f"wrote {os.path.relpath(OUT, HERE)}")
    checks(p, d)
