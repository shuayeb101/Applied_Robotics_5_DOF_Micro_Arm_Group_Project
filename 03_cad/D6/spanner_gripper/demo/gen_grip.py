"""Gripper demo video (Head v3), step 1: parts, per-frame matrices, section insets.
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
slider = T(sg.make_slider(p, d, face0).translate((0, 0, Z)))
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
             head_v3=(head3, "#9aa4ad"), head_v2=(head2, "#b9a0a0"), slider=(slider, "#f0a500"),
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
# (dur, travel mm (gap-1), head, rack slip (mm beyond travel), objects, cam, caption)
seq = [
    (1.2, 0, "v3", 0, "", CAM_SIDE, "Spanner gripper with Head v3: fixed jaw + sliding jaw on a rack"),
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
    (1.6, 0, "v3", 0, "", CAM_SIDE, "Closed. Only the head is reprinted: slider, jaw and pinion v3 are unchanged"),
    (0.8, 0, "v3", 0, "", CAM_SIDE, "Closed. Only the head is reprinted: slider, jaw and pinion v3 are unchanged"),
]
ease = lambda t: 0.5 - 0.5 * math.cos(math.pi * min(max(t, 0), 1))
st = dict(tr=0.0, slip=0.0, cam=CAM_SIDE)
frames = []
for dur, tr_, head, slip, obj, cam, cap in seq:
    s0 = dict(st); n = max(1, int(round(dur * FPS)))
    for i in range(n):
        t = ease((i + 1) / n)
        c = tuple(s0["cam"][k] + (cam[k] - s0["cam"][k]) * t for k in range(3)) + \
            (tuple(a + (b - a) * t for a, b in zip(s0["cam"][3], cam[3])),)
        frames.append(dict(tr=s0["tr"] + (tr_ - s0["tr"]) * t, slip=s0["slip"] + (slip - s0["slip"]) * t,
                           head=head, obj=obj, cam=c, cap=cap))
    st.update(tr=tr_, slip=slip, cam=cam)
print(len(frames), "frames")
out = []
RACK_LIMIT = TRAV + (SY - (face0 + TRAV - d['slider_back'])) - 1.0   # rack leaves the pinion
for f in frames:
    tr_, slip = f["tr"], f["slip"]
    pin_tr = min(tr_, RACK_LIMIT) if f["head"] == "v2" else tr_
    m = {n: M(np.eye(4)) for n in parts}
    m["slider"] = m["jaw"] = M(am.tr(0, tr_ + slip, 0))
    m["pinion"] = M(rotz_about(pin_tr / R))
    vis = {n: True for n in parts}
    vis["head_v2"] = f["head"] == "v2"; vis["head_v3"] = f["head"] == "v3"
    vis["cube"] = f["obj"] == "cube"; vis["cyl"] = f["obj"] == "cyl"
    gap = 1 + tr_
    if f["obj"] == "cube":
        m["cube"] = M(am.tr(XC, YF + CUBE / 2, 37.0))
    if f["obj"] == "cyl":
        m["cyl"] = M(am.tr(XC, YF + CYL_D / 2, 38.0))
    out.append(dict(M=m, vis=vis, cam=f["cam"], cap=f["cap"]))
json.dump(dict(parts=meta, frames=out, legend=[["#9aa4ad", "Head v3 (closed end)"], ["#b9a0a0", "Head v2 (old, open end)"],
                                               ["#f0a500", "slider + sliding jaw"], ["#3a8f5a", "pinion"], ["#2b6cb0", "gripper SG90"]]),
          open(OUT / "frames.json", "w"))

# section insets along the channel (x = 2)
X = 2.0
def sec(mesh):
    s = mesh.section(plane_origin=[X, 0, 0], plane_normal=[1, 0, 0])
    if s is None: return []
    Mx = np.array([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0], [0, 0, 0, 1.0]])
    pp, _ = s.to_2D(to_2D=Mx); return pp.polygons_full
S = {"v2": sec(head2), "v3": sec(head3)}; SS = sec(slider) + sec(jaw)
for i, (f, o) in enumerate(zip(frames, out)):
    fig, ax = plt.subplots(figsize=(4.6, 3.0), dpi=100)
    for g in S[f["head"]]:
        ax.add_patch(MP(np.array(g.exterior.coords), fc="#c9ced6" if f["head"] == "v3" else "#dcc8c8", ec="#555", lw=0.6))
    dy = f["tr"] + f["slip"]
    for g in SS:
        ax.add_patch(MP(np.array(g.exterior.coords) + [dy, 0], fc="#f0a500", ec="#8a5b00", lw=0.6))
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
