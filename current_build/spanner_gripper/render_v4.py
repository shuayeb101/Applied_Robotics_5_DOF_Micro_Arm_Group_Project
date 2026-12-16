"""Gripper v3 vs v4 at full open, from the STLs: plan section through the rack and
side section through the jaws. Run: python3 render_v4.py -> renders/gripper_v4_vs_v3.png
AI-assisted (Claude Code)."""
import os
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh
import spanner_gripper as sg
import make_gripper_v4 as g4

HERE = os.path.dirname(os.path.abspath(__file__))
STL = os.path.join(HERE, "..", "stl")
OLD = os.path.join(HERE, "..", "..", "old_data", "other_designs", "superseded_parts", "spanner_gripper_v3")
COL = dict(plate="#b9bec7", head="#3f6fb5", slider="#e0892b", jaw="#c0392b", pinion="#4aa36c")


def rot_about(m, deg, c):
    T = trimesh.transformations.rotation_matrix(np.radians(deg), (0, 0, 1), (c[0], c[1], 0))
    m = m.copy(); m.apply_transform(T); return m


def scene(ver):
    if ver == 4:
        p = g4.params(); d = sg.derived(p); jdx = g4.JAW_DX
        head = trimesh.load(f"{STL}/GripperSpannerHead_v4.stl"); sl = trimesh.load(f"{STL}/GripperSpannerSlider_v4.stl")
        pin = trimesh.load(f"{STL}/GripperSpannerPinion_v4.stl")
    else:
        p = dict(sg.P); d = sg.derived(p); jdx = 0.0
        head = trimesh.load(f"{OLD}/GripperSpannerHead_v3.stl"); sl = trimesh.load(f"{OLD}/GripperSpannerSlider_v3.stl")
        pin = trimesh.load(f"{OLD}/GripperSpannerPinion_v3.stl")
    jaw = trimesh.load(f"{STL}/GripperSpannerJaw_v2.stl"); jaw.apply_translation((jdx, 0, 0))
    s = d["travel"]                                    # full open
    sl.apply_translation((0, s, 0)); jaw.apply_translation((0, s, 0))
    pin = rot_about(pin, np.degrees(s / d["R"]), (sg.P["shaft_x"], sg.P["shaft_y"]))
    plate = trimesh.load(f"{STL}/FrontPlate.stl"); plate.apply_translation((0, 0, -2))
    return p, d, dict(plate=plate, head=head, pinion=pin, slider=sl, jaw=jaw)


def section(ax, parts, origin, normal, axes, keys):
    for k in keys:
        s = parts[k].section(plane_origin=origin, plane_normal=normal)
        if s is None:
            continue
        for poly in s.discrete:
            ax.fill(poly[:, axes[0]], poly[:, axes[1]], color=COL[k], alpha=.75, ec="k", lw=.5)


fig, axs = plt.subplots(2, 2, figsize=(14, 10))
for col, ver in enumerate((3, 4)):
    p, d, parts = scene(ver)
    zc = sg.zoff_v2(sg.P) + 5.0
    a = axs[0, col]
    section(a, parts, (0, 0, zc), (0, 0, 1), (0, 1), ("head", "pinion", "slider"))
    a.set_title(f"v{ver}: plan section z = {zc:.1f} mm (rack + pinion), FULL OPEN", fontsize=10)
    a.set_xlim(-24, 15); a.set_ylim(-10, 58); a.set_aspect("equal"); a.grid(alpha=.3)
    b = axs[1, col]
    section(b, parts, (sg.P["shaft_x"], 0, 0), (1, 0, 0), (1, 2), ("plate", "head", "pinion", "jaw"))
    gap = p["gap_min"] + d["travel"]
    yf = p["fixed_face_y"]
    zt = sg.zoff_v2(sg.P) + p["jaw_tip_z"]
    b.annotate("", (yf, zt + 3), (yf + gap, zt + 3), arrowprops=dict(arrowstyle="<->", lw=1.5))
    b.text(yf + gap / 2, zt + 4.5, f"max gap {gap:.1f} mm", ha="center", fontsize=11, weight="bold")
    b.set_title(f"v{ver}: side section through the shaft (pinion m1 z{p['teeth']}, R {d['R']:.0f} mm)", fontsize=10)
    b.set_xlim(-10, 58); b.set_ylim(-3, 56); b.set_aspect("equal"); b.grid(alpha=.3)
    b.set_xlabel("y along the plate (mm)")
fig.suptitle("Spanner gripper: Head/Slider/Pinion v3 (left) vs v4 (right). Same 140° servo travel, same Jaw v2", fontsize=13)
plt.tight_layout()
os.makedirs(os.path.join(HERE, "renders"), exist_ok=True)
out = os.path.join(HERE, "renders", "gripper_v4_vs_v3.png")
plt.savefig(out, dpi=110)
print(out)
