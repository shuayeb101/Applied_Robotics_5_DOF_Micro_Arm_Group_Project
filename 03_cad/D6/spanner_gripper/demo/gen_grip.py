"""Gripper demo video (Head v3 + Slider v3), step 1: parts, per-frame matrices, section insets.
Run from this folder: python3 gen_grip.py && npm install && mkdir -p shots; python3 -m http.server 8766 & then node cap.js;
then ffmpeg (see ../../twist_lock/demo/gen.py) -> ../renders/gripper_head_v3_demo.mp4. AI-assisted (Claude Code)."""
import json, sys, math
from pathlib import Path
import numpy as np, trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MP, Rectangle

D6 = Path(sys.argv[1]).resolve() if len(sys.argv) > 1 else Path(__file__).resolve().parents[2]
sys.path.insert(0, str(D6 / "spanner_gripper")); sys.path.insert(0, str(D6 / "sim_model"))
import spanner_gripper as sg, make_head_v3 as h3, arm_model as am
OUT = Path(__file__).resolve().parent
(OUT / "parts").mkdir(exist_ok=True); (OUT / "inset").mkdir(exist_ok=True)
p = dict(sg.P); d = sg.derived(p); Z = sg.zoff_v2(p)
T = lambda m: sg.to_trimesh(m)
head3 = trimesh.load(D6 / "stl" / "GripperSpannerHead_v3.stl")
head2 = T(sg.mount_v2({'head': sg.make_head(p, d)}, p, d)['head'])
face0 = p['fixed_face_y'] + p['gap_min']
slider3 = trimesh.load(D6 / "stl" / "GripperSpannerSlider_v3.stl")      # v3: hold-down flange
slider = T(sg.make_slider(p, d, face0).translate((0, 0, Z)))              # v2 body (orange)
flange = trimesh.boolean.difference([slider3, slider], engine="manifold") # new in v3 (red)
wall = trimesh.boolean.difference([head3, head2], engine="manifold")      # new in v3 (red)
head3b = trimesh.boolean.difference([head3, wall], engine="manifold")     # v3 head with the groove (grey)
jaw = T(sg.make_jaw(p, d, face0).translate((0, 0, Z)))
pin = T(sg.make_pinion(p, d).translate((0, 0, Z)))
servo = am.sg90_mesh(); servo.apply_transform(am.frame_from_axes((-10, 22.85, 0.0), (0, 1, 0), (0, 0, 1)))
fp = trimesh.load(Path(am.NEW) / "FrontPlate.stl"); fp.apply_transform(am.FP_STL_TO_FPS)
des = [x for x in am.DESIGNS if x.key == "D6"][0]; des.build() if not des.parts else None
af = {q.name: q for q in des.parts}["ArmFront"].mesh.copy(); af.apply_transform(np.linalg.inv(am.FPS_TO_AF))
CUBE = 15.0; CYL_D = 12.0
cube = trimesh.creation.box((CUBE, CUBE, CUBE))
cyl = trimesh.creation.cylinder(radius=CYL_D / 2, height=22, sections=64)
cyl.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, (0, 1, 0)))   # axis along x
parts = dict(ArmFront=(af, "#e8e2d4"), FrontPlate=(fp, "#d9d4c4"), servo=(servo, "#2b6cb0"),
             head_v3=(head3b, "#9aa4ad"), wall=(wall, "#e0202a"), head_v2=(head2, "#b9a0a0"),
             slider=(slider, "#f0a500"), flange=(flange, "#e0202a"),
             jaw=(jaw, "#e8b040"), pinion=(pin, "#3a8f5a"), cube=(cube, "#c0392b"), cyl=(cyl, "#8e44ad"))
meta = []
for n, (m, c) in parts.items():
    m.export(OUT / "parts" / f"{n}.stl"); meta.append(dict(name=n, colour=c, group="obj" if n in ("cube", "cyl") else "g"))

R = d['R']; TRAV = d['travel']; WALL = d['y_hi'] - (face0 + TRAV + d['slider_fwd'])   # 1.0
SX, SY = p['shaft_x'], p['shaft_y']
YF = p['fixed_face_y']; XC = sum(p['jaw_x']) / 2; ZC = 34.0 + Z - 6
FPS = 24
def M(t):
    return np.round(np.asarray(t).T.reshape(-1), 4).tolist()

def rotz_about(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0, SX - c * SX + s * SY], [s, c, 0, SY - s * SX - c * SY], [0, 0, 1, 0], [0, 0, 0, 1]])

CAM_SIDE = (-150.0, 22.0, 190.0, (-6, 22, 28))
CAM_TOP = (125.0, 32.0, 185.0, (-4, 34, 16))
CAM_END = (-140.0, 25.0, 230.0, (-4, 24, 22))
CAM_WALL = (60.0, 28.0, 150.0, (0, 40, 14))
CAM_UNDER = (-125.0, -38.0, 115.0, (-30, 14, 34))
CAM_TONGUE = (60.0, 10.0, 110.0, (-28, 14, 36))
CAM_UNDER2 = (-150.0, -15.0, 170.0, (-6, 20, 22))
# (dur, travel mm (gap-1), head, rack slip (mm beyond travel), objects, cam, caption)
seq = [
    (1.4, 0, "v3", 0, "", CAM_SIDE, "Spanner gripper, new parts: RED = what changed"),
    (1.8, 0, "v3", 0, "", CAM_WALL, "Head v3: new END WALL (red) closes the end of the slide channel"),
    (1.2, 0, "v3", 0, "", CAM_WALL, "Head v3: new END WALL (red) closes the end of the slider channel"),
    (1.8, 0, "v3", 0, "", CAM_TONGUE, "Slider v3 lifted out: new TONGUE (red) on its slanted side, runs in a groove in the head", dict(lift=25)),
    (1.2, 0, "v3", 0, "", CAM_TONGUE, "Slider v3 lifted out: new TONGUE (red) on its slanted side, runs in a groove in the head", dict(lift=25)),
    (1.8, 0, "v3", 0, "", CAM_UNDER, "From below: the new FLANGE (red) along its rack side", dict(lift=25)),
    (1.6, 0, "v3", 0, "", CAM_UNDER2, "In place: tongue in the groove, flange under the pinion. It can't lift out", dict(lift=0)),
    (1.4, 0, "v3", 0, "", CAM_SIDE, "Spanner gripper: fixed jaw + sliding jaw on a rack"),
    (2.0, TRAV, "v3", 0, "", CAM_SIDE, "Servo turns the pinion 140°: the sliding jaw opens to 20.5 mm"),
    (0.8, TRAV, "v3", 0, "cube", CAM_SIDE, "A 15 mm cube between the jaws"),
    (1.6, CUBE - 1, "v3", 0, "cube", CAM_SIDE, "Close: the cube is gripped between the flat jaw faces"),
    (1.0, CUBE - 1, "v3", 0, "cube", CAM_SIDE, "Gripped (V-groove and serrations on both faces)"),
    (1.4, TRAV, "v3", 0, "cube", CAM_SIDE, "Open and release"),
    (0.6, TRAV, "v3", 0, "cyl", CAM_SIDE, "A 12 mm cylinder"),
    (1.4, CYL_D - 1, "v3", 0, "cyl", CAM_SIDE, "Close: the V-grooves centre the cylinder"),
    (1.0, CYL_D - 1, "v3", 0, "cyl", CAM_SIDE, "Gripped"),
    (1.4, TRAV, "v3", 0, "", CAM_TOP, "Open fully again"),
    (0.8, TRAV, "v2", 0, "", CAM_TOP, "OLD Head v2 (open channel end): what went wrong on the build"),
    (1.4, TRAV + 3.0, "v2", 0, "", CAM_TOP, "Head v2: servo turns too far, the rack runs off the pinion"),
    (1.6, TRAV + 3.0, "v2", 30.0, "", CAM_TOP, "Head v2: nothing holds the slider, it slides out and the finger falls off"),
    (0.01, TRAV, "v3", 0, "", CAM_TOP, "NEW Head v3: same over-travel"),
    (0.8, TRAV, "v3", 0, "", CAM_TOP, "NEW Head v3: same over-travel"),
    (1.4, TRAV + WALL, "v3", 0, "", CAM_TOP, "Head v3: the end wall stops the slider 1 mm past full open, rack still meshed"),
    (1.2, TRAV + WALL, "v3", 0, "", CAM_TOP, "Calibrate the firmware open limit ~5° short of the wall"),
    (1.6, TRAV / 2, "v3", 0, "", CAM_END, "Section: tongue locked in the head's groove, flange under the pinion"),
    (2.4, TRAV / 2, "v3", 0, "", CAM_END, "Upward: the groove holds the tongue, the pinion holds the flange"),
    (2.0, TRAV / 2, "v3", 0, "", CAM_END, "Sideways: dovetail wall on one side, pinion teeth on the other"),
    (1.6, 0, "v3", 0, "", CAM_SIDE, "Reprint the head (v3) and the slider (v3). Jaw v2 and pinion v3 are unchanged"),
    (1.0, 0, "v3", 0, "", CAM_SIDE, "Reprint the head (v3) and the slider (v3). Jaw v2 and pinion v3 are unchanged"),
]
ease = lambda t: 0.5 - 0.5 * math.cos(math.pi * min(max(t, 0), 1))
st = dict(tr=0.0, slip=0.0, cam=CAM_SIDE, lift=0.0)
frames = []
for row in seq:
    dur, tr_, head, slip, obj, cam, cap = row[:7]
    lift = row[7].get("lift", 0.0) if len(row) > 7 else 0.0
    s0 = dict(st); n = max(1, int(round(dur * FPS)))
    for i in range(n):
        t = ease((i + 1) / n)
        c = tuple(s0["cam"][k] + (cam[k] - s0["cam"][k]) * t for k in range(3)) + \
            (tuple(a + (b - a) * t for a, b in zip(s0["cam"][3], cam[3])),)
        frames.append(dict(tr=s0["tr"] + (tr_ - s0["tr"]) * t, slip=s0["slip"] + (slip - s0["slip"]) * t,
                           head=head, obj=obj, cam=c, cap=cap, cross=(cam is CAM_END or cam is CAM_UNDER2),
                           lift=s0["lift"] + (lift - s0["lift"]) * t))
    st.update(tr=tr_, slip=slip, cam=cam, lift=lift)
print(len(frames), "frames")
out = []
RACK_LIMIT = TRAV + (SY - (face0 + TRAV - d['slider_back'])) - 1.0   # rack leaves the pinion
for f in frames:
    tr_, slip = f["tr"], f["slip"]
    pin_tr = min(tr_, RACK_LIMIT) if f["head"] == "v2" else tr_
    m = {n: M(np.eye(4)) for n in parts}
    m["slider"] = m["jaw"] = m["flange"] = M(am.tr(-1.2 * f["lift"], tr_ + slip, f["lift"]))
    m["pinion"] = M(rotz_about(pin_tr / R))
    vis = {n: True for n in parts}
    vis["head_v2"] = f["head"] == "v2"; vis["head_v3"] = vis["wall"] = vis["flange"] = f["head"] == "v3"
    vis["cube"] = f["obj"] == "cube"; vis["cyl"] = f["obj"] == "cyl"
    gap = 1 + tr_
    if f["obj"] == "cube":
        m["cube"] = M(am.tr(XC, YF + CUBE / 2, 37.0))
    if f["obj"] == "cyl":
        m["cyl"] = M(am.tr(XC, YF + CYL_D / 2, 38.0))
    out.append(dict(M=m, vis=vis, cam=f["cam"], cap=f["cap"]))
json.dump(dict(parts=meta, frames=out, legend=[["#e0202a", "NEW in v3: end wall, tongue, flange"], ["#9aa4ad", "head"], ["#b9a0a0", "old Head v2 (open end)"],
                                               ["#f0a500", "slider + sliding jaw"], ["#3a8f5a", "pinion"], ["#2b6cb0", "gripper SG90"]]),
          open(OUT / "frames.json", "w"))

# section insets along the channel (x = 2)
X = 2.0
def sec(mesh):
    s = mesh.section(plane_origin=[X, 0, 0], plane_normal=[1, 0, 0])
    if s is None: return []
    Mx = np.array([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0], [0, 0, 0, 1.0]])
    pp, _ = s.to_2D(to_2D=Mx); return pp.polygons_full
S = {"v2": sec(head2), "v3": sec(head3b)}; SW = sec(wall); SS = sec(slider) + sec(jaw)
def xsec(mesh, y):
    s_ = mesh.section(plane_origin=[0, y, 0], plane_normal=[0, 1, 0])
    if s_ is None: return []
    Mx = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])
    pp, _ = s_.to_2D(to_2D=Mx); return pp.polygons_full
for i, (f, o) in enumerate(zip(frames, out)):
    if f.get("cross"):
        fig, ax = plt.subplots(figsize=(4.6, 3.0), dpi=100)
        y = SY
        pinr = pin.copy(); pinr.apply_transform(rotz_about(f["tr"] / R))
        sl_ = slider.copy(); sl_.apply_translation((0, f["tr"], 0))
        fl_ = flange.copy(); fl_.apply_translation((0, f["tr"], 0))
        for m_, fc, ec in ((head3, "#c9ced6", "#555"), (sl_, "#f0a500", "#8a5b00"), (fl_, "#e0202a", "#7a0d12"), (pinr, "#3a8f5a", "#1d5c36")):
            for g in xsec(m_, y):
                ax.add_patch(MP(np.array(g.exterior.coords), fc=fc, ec=ec, lw=0.6))
        ax.set_xlim(-12, 10); ax.set_ylim(8, 19); ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([])
        ax.set_title("Section across the channel at the pinion", fontsize=9)
        ax.annotate("flange under\nthe pinion", xy=(-2.2, 10.6), xytext=(-11.5, 8.6), fontsize=8, arrowprops=dict(arrowstyle="->"))
        ax.annotate("tongue in\nthe groove", xy=(5.6, 13.9), xytext=(4.0, 17.4), fontsize=8, arrowprops=dict(arrowstyle="->"))
        fig.tight_layout(); fig.savefig(OUT / "inset" / f"{i:04d}.png"); plt.close(fig)
        continue
    fig, ax = plt.subplots(figsize=(4.6, 3.0), dpi=100)
    for g in S[f["head"]]:
        ax.add_patch(MP(np.array(g.exterior.coords), fc="#c9ced6" if f["head"] == "v3" else "#dcc8c8", ec="#555", lw=0.6))
    if f["head"] == "v3":
        for g in SW:
            ax.add_patch(MP(np.array(g.exterior.coords), fc="#e0202a", ec="#7a0d12", lw=0.6))
    dy = f["tr"] + f["slip"]
    for g in SS:
        ax.add_patch(MP(np.array(g.exterior.coords) + [dy, f["lift"]], fc="#f0a500", ec="#8a5b00", lw=0.6))
    if f["obj"]:
        w = CUBE if f["obj"] == "cube" else CYL_D
        ax.add_patch(Rectangle((YF, (37.0 if f["obj"] == "cube" else 38.0) - w / 2), w, w, fc="none", ec="#c0392b" if f["obj"] == "cube" else "#8e44ad", lw=1.2, ls="--"))
    ax.axvline(SY, color="#3a8f5a", ls="--", lw=0.9)
    ax.set_xlim(-4, 82); ax.set_ylim(0, 50); ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([])
    ax.set_title(f"Section along the channel (Head {f['head']})", fontsize=9)
    gap = 1 + f["tr"]
    msg = f"gap {min(gap, 1 + d['travel']):.1f} mm" if f["tr"] <= TRAV + 1e-6 else \
          ("STOPPED by the end wall" if f["head"] == "v3" else ("rack off the pinion: slider loose" if f["slip"] > 0.1 or f["tr"] > RACK_LIMIT else "over-travel"))
    ax.text(0.5, 0.05, msg, transform=ax.transAxes, ha="center", fontsize=10, weight="bold",
            color="#b23a00" if f["head"] == "v2" and f["tr"] > TRAV + 0.5 else ("#1b7a3a" if "STOPPED" in msg else "#333"))
    fig.tight_layout(); fig.savefig(OUT / "inset" / f"{i:04d}.png"); plt.close(fig)
print("insets done")
