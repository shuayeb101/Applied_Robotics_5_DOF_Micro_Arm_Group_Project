"""Gripper demo video (Head v3 + Slider v3), step 1: parts, per-frame matrices, insets.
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
import spanner_gripper as sg, arm_model as am
OUT = Path(__file__).resolve().parent
(OUT / "parts").mkdir(exist_ok=True); (OUT / "inset").mkdir(exist_ok=True)
p = dict(sg.P); d = sg.derived(p); Z = sg.zoff_v2(p)
T = lambda m: sg.to_trimesh(m)
RED = "#e0202a"
head3 = trimesh.load(D6 / "stl" / "GripperSpannerHead_v3.stl")
head2 = T(sg.mount_v2({'head': sg.make_head(p, d)}, p, d)['head'])
face0 = p['fixed_face_y'] + p['gap_min']
slider3 = trimesh.load(D6 / "stl" / "GripperSpannerSlider_v3.stl")
slider = T(sg.make_slider(p, d, face0).translate((0, 0, Z)))              # v2 body (orange)
fin = trimesh.boolean.difference([slider3, slider], engine="manifold")    # new in v3 (red)
wall = trimesh.boolean.difference([head3, head2], engine="manifold")      # new in v3: end wall + raised wall (red)
head3b = trimesh.boolean.difference([head3, wall], engine="manifold")     # rest of the v3 head, slot cut (grey)
jaw = T(sg.make_jaw(p, d, face0).translate((0, 0, Z)))
pin = T(sg.make_pinion(p, d).translate((0, 0, Z)))
servo = am.sg90_mesh(); servo.apply_transform(am.frame_from_axes((-10, 22.85, 0.0), (0, 1, 0), (0, 0, 1)))
fp = trimesh.load(Path(am.NEW) / "FrontPlate.stl"); fp.apply_transform(am.FP_STL_TO_FPS)
des = [x for x in am.DESIGNS if x.key == "D6"][0]; des.build() if not des.parts else None
af = {q.name: q for q in des.parts}["ArmFront"].mesh.copy(); af.apply_transform(np.linalg.inv(am.FPS_TO_AF))
CUBE = 15.0; CYL_D = 12.0
cube = trimesh.creation.box((CUBE, CUBE, CUBE))
cyl = trimesh.creation.cylinder(radius=CYL_D / 2, height=22, sections=64)
cyl.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, (0, 1, 0)))
parts = dict(ArmFront=(af, "#e8e2d4"), FrontPlate=(fp, "#d9d4c4"), servo=(servo, "#2b6cb0"),
             head_v3=(head3b, "#9aa4ad"), wall=(wall, RED), head_v2=(head2, "#b9a0a0"),
             slider=(slider, "#f0a500"), fin=(fin, RED), jaw=(jaw, "#e8b040"), pinion=(pin, "#3a8f5a"),
             cube=(cube, "#c0392b"), cyl=(cyl, "#8e44ad"))
meta = []
for n, (m, c) in parts.items():
    m.export(OUT / "parts" / f"{n}.stl"); meta.append(dict(name=n, colour=c, group="g"))

R = d['R']; TRAV = d['travel']; WALL = d['y_hi'] - (face0 + TRAV + d['slider_fwd'])   # 1.0
SX, SY = p['shaft_x'], p['shaft_y']
YF = p['fixed_face_y']; XC = sum(p['jaw_x']) / 2
FPS = 24
M = lambda t: np.round(np.asarray(t).T.reshape(-1), 4).tolist()


def rotz_about(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0, SX - c * SX + s * SY], [s, c, 0, SY - s * SX - c * SY], [0, 0, 1, 0], [0, 0, 0, 1]])


CAM_SIDE = (-150.0, 22.0, 190.0, (-6, 22, 28))
CAM_ASSY = (-135.0, 30.0, 250.0, (-6, 12, 22))
CAM_TOP = (125.0, 32.0, 185.0, (-4, 34, 16))
CAM_WALL = (60.0, 28.0, 150.0, (0, 40, 14))
CAM_FIN = (55.0, 12.0, 120.0, (-24, 14, 36))
CAM_END = (-140.0, 25.0, 230.0, (-4, 24, 22))
BASE = ["ArmFront", "FrontPlate", "servo"]
ALL = BASE + ["head_v3", "wall", "slider", "fin", "jaw", "pinion"]
STEPS = ["1  Gripper SG90 in the FrontPlate window (as supplied)",
         "2  Head v3 over the servo onto its tabs, 2 screws",
         "3  Slider v3 in from the fixed-jaw end, red fin in the head's slot",
         "4  Servo to CLOSED, pinion onto the spline, horn screw",
         "5  Jaw onto the slider tenon, M2 x 8 screw",
         "6  Calibrate the gripper limits in firmware"]
# each row: dur, caption, dict(targets). Targets (eased): tr, slip, head_z, slider_y, pin_z, jaw_z, lift, cam
# and settings (not eased): show (parts), head ("v2"/"v3"), obj, inset ("steps"/"along"/"cross"), step
H = 60.0
seq = [
    (1.4, STEPS[0], dict(head_z=H, slider_y=-55, pin_z=40, jaw_z=40, cam=CAM_ASSY, show=BASE, inset="steps", step=0)),
    (1.8, STEPS[1], dict(head_z=0, show=BASE + ["head_v3", "wall"], inset="steps", step=1)),
    (2.4, STEPS[2], dict(slider_y=0, show=BASE + ["head_v3", "wall", "slider", "fin"], inset="steps", step=2)),
    (1.8, STEPS[3], dict(pin_z=0, show=ALL[:-2] + ["pinion"], inset="steps", step=3)),
    (1.8, STEPS[4], dict(jaw_z=0, show=ALL, inset="steps", step=4)),
    (1.2, "Assembled. RED = new in v3", dict(cam=CAM_SIDE, show=ALL, inset="steps", step=5)),
    (1.8, "Head v3: new END WALL (red) closes the end of the slider channel", dict(cam=CAM_WALL, inset="along")),
    (1.0, "Head v3: new END WALL (red) closes the end of the slider channel", dict()),
    (1.8, "Slider v3 lifted out: new FIN (red) stands up from its slanted side", dict(lift=25, cam=CAM_FIN)),
    (1.4, "The fin runs in a slot cut up into the head's slanted wall (red, raised)", dict()),
    (1.6, "In place: fin locked in the slot. It can't come out upward or sideways", dict(lift=0, cam=CAM_END, inset="cross")),
    (1.8, "Section: the fin hooks behind the slot's lip, the slot roof is above it", dict()),
    (1.2, "Working: fixed jaw + sliding jaw on a rack", dict(cam=CAM_SIDE, inset="along")),
    (2.0, "Servo turns the pinion 140°: the sliding jaw opens to 20.5 mm", dict(tr=TRAV)),
    (0.8, "A 15 mm cube between the jaws", dict(obj="cube")),
    (1.6, "Close: the cube is gripped between the flat jaw faces", dict(tr=CUBE - 1)),
    (0.8, "Gripped", dict()),
    (1.4, "Open and release", dict(tr=TRAV)),
    (0.6, "A 12 mm cylinder", dict(obj="cyl")),
    (1.4, "Close: the V-grooves centre the cylinder", dict(tr=CYL_D - 1)),
    (0.8, "Gripped", dict()),
    (1.4, "Open fully again", dict(tr=TRAV, obj="", cam=CAM_TOP)),
    (0.8, "OLD Head v2 (open channel end): what went wrong on the build", dict(head="v2")),
    (1.4, "Head v2: servo turns too far, the rack runs off the pinion", dict(tr=TRAV + 3.0)),
    (1.6, "Head v2: nothing holds the slider, it slides out and the finger falls off", dict(slip=30.0)),
    (0.01, "NEW Head v3: same over-travel", dict(tr=TRAV, slip=0.0, head="v3")),
    (0.8, "NEW Head v3: same over-travel", dict()),
    (1.4, "Head v3: the end wall stops the slider 1 mm past full open, rack still meshed", dict(tr=TRAV + WALL)),
    (1.2, "Calibrate the firmware open limit ~5° short of the wall", dict()),
    (1.6, "Reprint the head (v3) and the slider (v3). Jaw v2 and pinion v3 are unchanged", dict(tr=0, cam=CAM_SIDE)),
    (1.0, "Reprint the head (v3) and the slider (v3). Jaw v2 and pinion v3 are unchanged", dict()),
]
EASED = ("tr", "slip", "head_z", "slider_y", "pin_z", "jaw_z", "lift")
st = dict(tr=0.0, slip=0.0, head_z=H, slider_y=-55.0, pin_z=40.0, jaw_z=40.0, lift=0.0, cam=CAM_ASSY,
          show=ALL, head="v3", obj="", inset="steps", step=0)
ease = lambda t: 0.5 - 0.5 * math.cos(math.pi * min(max(t, 0), 1))
frames = []
for dur, cap, tg in seq:
    s0 = dict(st)
    for k in ("show", "head", "obj", "inset", "step"):
        if k in tg:
            st[k] = tg[k]
    n = max(1, int(round(dur * FPS)))
    for i in range(n):
        t = ease((i + 1) / n)
        f = {k: s0[k] + (tg.get(k, s0[k]) - s0[k]) * t for k in EASED}
        cam = tg.get("cam", s0["cam"])
        f["cam"] = tuple(s0["cam"][k] + (cam[k] - s0["cam"][k]) * t for k in range(3)) + \
            (tuple(a + (b - a) * t for a, b in zip(s0["cam"][3], cam[3])),)
        f.update(cap=cap, show=st["show"], head=st["head"], obj=st["obj"], inset=st["inset"], step=st["step"])
        frames.append(f)
    for k in EASED:
        st[k] = tg.get(k, s0[k])
    st["cam"] = tg.get("cam", s0["cam"])
print(len(frames), "frames")

RACK_LIMIT = TRAV + (SY - (face0 + TRAV - d['slider_back'])) - 1.0      # rack leaves the pinion
out = []
for f in frames:
    tr_, slip = f["tr"], f["slip"]
    pin_tr = min(tr_, RACK_LIMIT) if f["head"] == "v2" else tr_
    m = {n: M(np.eye(4)) for n in parts}
    S_ = am.tr(-1.2 * f["lift"], tr_ + slip + f["slider_y"], f["lift"])
    m["slider"] = m["fin"] = M(S_)
    m["jaw"] = M(S_ @ am.tr(0, 0, f["jaw_z"]))
    m["pinion"] = M(am.tr(0, 0, f["pin_z"]) @ rotz_about(pin_tr / R))
    m["head_v3"] = m["wall"] = m["head_v2"] = M(am.tr(0, 0, f["head_z"]))
    vis = {n: n in f["show"] for n in parts}
    if f["head"] == "v2":
        vis["head_v3"] = vis["wall"] = vis["fin"] = False; vis["head_v2"] = True
    vis["cube"] = f["obj"] == "cube"; vis["cyl"] = f["obj"] == "cyl"
    m["cube"] = M(am.tr(XC, YF + CUBE / 2, 37.0)); m["cyl"] = M(am.tr(XC, YF + CYL_D / 2, 38.0))
    out.append(dict(M=m, vis=vis, cam=f["cam"], cap=f["cap"]))
json.dump(dict(parts=meta, frames=out, legend=[[RED, "NEW in v3: end wall, raised slot wall, fin"], ["#9aa4ad", "head"],
                                               ["#b9a0a0", "old Head v2 (open end)"], ["#f0a500", "slider + sliding jaw"],
                                               ["#3a8f5a", "pinion"], ["#2b6cb0", "gripper SG90"]]),
          open(OUT / "frames.json", "w"))

# ------------------------------------------------------------- insets
def sec(mesh, plane):
    if plane == "along":
        s_ = mesh.section(plane_origin=[2.0, 0, 0], plane_normal=[1, 0, 0])
        Mx = np.array([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0], [0, 0, 0, 1.0]])
    else:
        s_ = mesh.section(plane_origin=[0, SY, 0], plane_normal=[0, 1, 0])
        Mx = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0], [0, 0, 0, 1.0]])
    if s_ is None:
        return []
    pp, _ = s_.to_2D(to_2D=Mx)
    return pp.polygons_full


def draw(ax, polys, fc, ec, off=(0, 0)):
    for g in polys:
        ax.add_patch(MP(np.array(g.exterior.coords) + off, fc=fc, ec=ec, lw=0.6))
        for h in g.interiors:
            ax.add_patch(MP(np.array(h.coords) + off, fc="white", ec=ec, lw=0.4))


A = {"v2": sec(head2, "along"), "v3": sec(head3b, "along"), "wall": sec(wall, "along"), "sl": sec(slider, "along") + sec(jaw, "along")}
X3 = {"head": sec(head3b, "cross"), "wall": sec(wall, "cross")}
for i, f in enumerate(frames):
    fig, ax = plt.subplots(figsize=(4.6, 3.0), dpi=100)
    if f["inset"] == "steps":
        ax.axis("off"); ax.set_title("Assembly order", fontsize=10, weight="bold")
        for k, s in enumerate(STEPS):
            ax.text(0.02, 0.88 - k * 0.16, s, transform=ax.transAxes, fontsize=8.2,
                    color="#111" if k == f["step"] else "#888", weight="bold" if k == f["step"] else "normal")
    elif f["inset"] == "cross":
        draw(ax, X3["head"], "#c9ced6", "#555"); draw(ax, X3["wall"], RED, "#7a0d12")
        dy = f["tr"]
        sl_ = slider.copy(); sl_.apply_translation((-1.2 * f["lift"], dy, f["lift"]))
        fn_ = fin.copy(); fn_.apply_translation((-1.2 * f["lift"], dy, f["lift"]))
        pr = pin.copy(); pr.apply_transform(rotz_about(f["tr"] / R))
        draw(ax, sec(sl_, "cross"), "#f0a500", "#8a5b00"); draw(ax, sec(fn_, "cross"), RED, "#7a0d12")
        draw(ax, sec(pr, "cross"), "#3a8f5a", "#1d5c36")
        ax.set_xlim(-12, 11); ax.set_ylim(8, 20); ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([])
        ax.set_title("Section across the channel", fontsize=9)
        ax.annotate("fin in the slot", xy=(6.2, 14.6), xytext=(-3.0, 18.6), fontsize=8, arrowprops=dict(arrowstyle="->"))
        ax.text(-11.5, 8.6, "pinion", fontsize=8, color="#1d5c36")
    else:
        draw(ax, A[f["head"]], "#c9ced6" if f["head"] == "v3" else "#dcc8c8", "#555")
        if f["head"] == "v3":
            draw(ax, A["wall"], RED, "#7a0d12")
        dy = f["tr"] + f["slip"]
        draw(ax, A["sl"], "#f0a500", "#8a5b00", (dy, f["lift"]))
        if f["obj"]:
            w = CUBE if f["obj"] == "cube" else CYL_D
            zc = 37.0 if f["obj"] == "cube" else 38.0
            ax.add_patch(Rectangle((YF, zc - w / 2), w, w, fc="none", ec="#c0392b" if f["obj"] == "cube" else "#8e44ad", lw=1.2, ls="--"))
        ax.axvline(SY, color="#3a8f5a", ls="--", lw=0.9)
        ax.set_xlim(-4, 82); ax.set_ylim(0, 50); ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([])
        ax.set_title(f"Section along the channel (Head {f['head']})", fontsize=9)
        gap = 1 + f["tr"]
        msg = f"gap {min(gap, 1 + TRAV):.1f} mm" if f["tr"] <= TRAV + 1e-6 else \
              ("STOPPED by the end wall" if f["head"] == "v3" else ("rack off the pinion: slider loose" if f["slip"] > 0.1 or f["tr"] > RACK_LIMIT else "over-travel"))
        ax.text(0.5, 0.05, msg, transform=ax.transAxes, ha="center", fontsize=10, weight="bold",
                color="#b23a00" if f["head"] == "v2" and f["tr"] > TRAV + 0.5 else ("#1b7a3a" if "STOPPED" in msg else "#333"))
    fig.tight_layout(); fig.savefig(OUT / "inset" / f"{i:04d}.png"); plt.close(fig)
print("insets done")
