"""Section along the slide channel: Head v2 (open end) vs Head v3 (end wall), slider at full open.
Run: python3 render_head_v3.py -> renders/head_v3_end_wall.png. AI-assisted (Claude Code)."""
import os, numpy as np, trimesh, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MP
import spanner_gripper as sg, make_head_v3 as h3
HERE = os.path.dirname(os.path.abspath(__file__))
p = dict(sg.P); d = sg.derived(p); z = sg.zoff_v2(p)
v2 = sg.to_trimesh(sg.mount_v2({'head': sg.make_head(p, d)}, p, d)['head'])
v3 = trimesh.load(os.path.join(HERE, "..", "stl", "GripperSpannerHead_v3.stl"))
face_hi = p['fixed_face_y'] + d['g_max']
sl = sg.to_trimesh(sg.make_slider(p, d, face_hi).translate((0, 0, z)))
jaw = sg.to_trimesh(sg.make_jaw(p, d, face_hi).translate((0, 0, z)))
X = 2.0     # section plane x = 2 (through the slider and channel)
def sec(m):
    s = m.section(plane_origin=[X, 0, 0], plane_normal=[1, 0, 0])
    if s is None: return []
    M = np.array([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0], [0, 0, 0, 1.0]])
    pp, _ = s.to_2D(to_2D=M)
    return pp.polygons_full
fig, axs = plt.subplots(2, 1, figsize=(11, 7.5))
for ax, head, title in ((axs[0], v2, "Head v2: channel open at the +y end. Past full open the rack runs off the pinion and the slider slides out"),
                        (axs[1], v3, "Head v3: 2 mm end wall. The slider stops 1.0 mm (7 deg of servo) past full open, rack still meshed")):
    for m, fc, ec in ((head, "#c9ced6", "#555"), (sl, "#f0a500", "#8a5b00"), (jaw, "#e8c26a", "#8a5b00")):
        for g in sec(m):
            ax.add_patch(MP(np.array(g.exterior.coords), fc=fc, ec=ec, lw=0.7))
            for h in g.interiors:
                ax.add_patch(MP(np.array(h.coords), fc="white", ec=ec, lw=0.5))
    ax.axvline(p['shaft_y'], color="#2b6cb0", ls="--", lw=1)
    ax.text(p['shaft_y'] + 0.4, 46, "pinion mesh point", color="#2b6cb0", fontsize=8)
    ax.set_xlim(-5, 54); ax.set_ylim(0, 50); ax.set_aspect("equal")
    ax.set_title(title, fontsize=10); ax.set_xlabel("y along the channel (mm)"); ax.set_ylabel("z (mm)")
axs[1].annotate("end wall", xy=(49.3, 15), xytext=(40, 30), arrowprops=dict(arrowstyle="->"), fontsize=9)
axs[0].annotate("open end", xy=(48.3, 15), xytext=(40, 30), arrowprops=dict(arrowstyle="->"), fontsize=9)
fig.text(0.5, 0.005, "Section at x = 2 mm through the channel, slider + jaw at full open (20.5 mm gap). Grey = head, orange = slider and jaw.",
         ha="center", fontsize=9)
fig.tight_layout(rect=(0, 0.02, 1, 1))
fig.savefig(os.path.join(HERE, "renders", "head_v3_end_wall.png"), dpi=120)
