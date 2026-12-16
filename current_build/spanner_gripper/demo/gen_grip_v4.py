"""Gripper v4 demo video, step 1: parts, per-frame matrices and insets.

Shows the D6 arm, then the spanner gripper v4 (Head v4 + Slider v4 + Pinion v4 +
Jaw v2) being assembled onto the gripper servo and working: full opening 25.4 mm
(v3: 20.5 mm), gripping a 22 mm cube that v3 could not take, smaller objects,
and the end wall stopping over-travel.

Run from this folder:
  python3 gen_grip_v4.py && npm install && mkdir -p shots
  python3 -m http.server 8766 &   then   node cap.js
  ffmpeg -framerate 24 -i shots/%04d.png -framerate 24 -i inset/%04d.png -filter_complex \
    "[1]scale=440:-1,pad=iw+4:ih+4:2:2:color=0x999999[i];[0][i]overlay=W-w-16:H-h-16" \
    -c:v libx264 -pix_fmt yuv420p -crf 20 ../renders/gripper_v4_demo.mp4
CAD animation from the real STLs, not a recording of the real arm. AI-assisted (Claude Code).
"""
import json
import math
import sys
from pathlib import Path

import matplotlib
import numpy as np
import trimesh

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Polygon as MP, Rectangle  # noqa: E402

CB = Path(__file__).resolve().parents[2]                      # current_build/
for sub in ("spanner_gripper", "sim_model", "assembly"):
    sys.path.insert(0, str(CB / sub))
import spanner_gripper as sg  # noqa: E402
import make_gripper_v4 as g4  # noqa: E402
import arm_model as am  # noqa: E402
import build_assembly as ba  # noqa: E402

OUT = Path(__file__).resolve().parent
(OUT / "parts").mkdir(exist_ok=True)
(OUT / "inset").mkdir(exist_ok=True)
p = g4.params()
d = sg.derived(p)
STL = CB / "stl"
RED = "#e0202a"

# ------------------------------------------------------------- parts (FrontPlate frame "FPS", jaw closed)
head = trimesh.load(STL / "GripperSpannerHead_v4.stl")
slider = trimesh.load(STL / "GripperSpannerSlider_v4.stl")
pin = trimesh.load(STL / "GripperSpannerPinion_v4.stl")
jaw = trimesh.load(STL / "GripperSpannerJaw_v2.stl")
jaw.apply_translation((g4.JAW_DX, 0, 0))
servo = am.sg90_mesh()
servo.apply_transform(am.frame_from_axes((-10, 22.85, 0.0), (0, 1, 0), (0, 0, 1)))
fp = trimesh.load(STL / "FrontPlate.stl")
fp.apply_transform(am.FP_STL_TO_FPS)
des = [x for x in am.DESIGNS if x.key == "D6"][0]
if not des.parts:
    des.build()
af = {q.name: q for q in des.parts}["ArmFront"].mesh.copy()
af.apply_transform(np.linalg.inv(am.FPS_TO_AF))

# rest of the D6 arm (straight pose, from build_assembly.py) for the opening shot
GRIP = {"FrontPlate", "ArmFront", "Servo_Gripper", "GripperSpannerHead_v4", "GripperSpannerSlider_v4",
        "GripperSpannerJaw_v2", "GripperSpannerPinion_v4"}
F = np.array([ba.X_FRONT, 0, ba.LINK_Z])
arm_tris = np.concatenate([t for n, t in ba.build().items() if n not in GRIP])
arm_fps = (arm_tris.reshape(-1, 3) - ba.T_FPS - F) @ ba.R_FPS
arm = trimesh.Trimesh(arm_fps, np.arange(len(arm_fps)).reshape(-1, 3), process=True)

CUBE_L, CUBE_S, CYL_D = 22.0, 15.0, 8.0
cube_l = trimesh.creation.box((CUBE_L, CUBE_L, CUBE_L))
cube_s = trimesh.creation.box((CUBE_S, CUBE_S, CUBE_S))
cyl = trimesh.creation.cylinder(radius=CYL_D / 2, height=22, sections=64)
cyl.apply_transform(trimesh.transformations.rotation_matrix(math.pi / 2, (0, 1, 0)))
parts = dict(arm=(arm, "#c9c3b4"), ArmFront=(af, "#e8e2d4"), FrontPlate=(fp, "#d9d4c4"), servo=(servo, "#2b6cb0"),
             head=(head, "#9aa4ad"), slider=(slider, "#f0a500"), jaw=(jaw, "#e8b040"), pinion=(pin, RED),
             cube_l=(cube_l, "#8e44ad"), cube_s=(cube_s, "#c0392b"), cyl=(cyl, "#2e86c1"))
meta = []
for n, (m, c) in parts.items():
    m.export(OUT / "parts" / f"{n}.stl")
    meta.append(dict(name=n, colour=c, group="g"))

# ------------------------------------------------------------- timeline
R = d["R"]
TRAV = d["travel"]
face0 = p["fixed_face_y"] + p["gap_min"]
WALL = d["y_hi"] - (face0 + TRAV + d["slider_fwd"])           # 1.0 mm
V3_MAX = 20.55
SX, SY = sg.P["shaft_x"], sg.P["shaft_y"]
YF = p["fixed_face_y"]
XC = sum(p["jaw_x"]) / 2 + g4.DX
FPS = 24
M = lambda t: np.round(np.asarray(t).T.reshape(-1), 4).tolist()


def rotz_about(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0, SX - c * SX + s * SY], [s, c, 0, SY - s * SX - c * SY], [0, 0, 1, 0], [0, 0, 0, 1]])


W2F = lambda w: (np.asarray(w, float) - ba.T_FPS - F) @ ba.R_FPS      # world -> FrontPlate frame
WC = np.array([70.0, 0.0, 45.0])                                     # world: middle of the arm


def intro_cam(u):
    """Explicit camera for the opening shot: slow orbit round the whole arm (world z up)."""
    a = math.radians(-115 + 40 * u)
    pos = WC + np.array([380 * math.cos(a), 380 * math.sin(a), 170.0])
    return [W2F(pos).round(2).tolist(), W2F(WC).round(2).tolist(), (np.array([0, 0, 1.0]) @ ba.R_FPS).tolist()]


CAM_ARM = (-135.0, 30.0, 270.0, (-6, 18, 20))
CAM_ASSY = (-135.0, 30.0, 270.0, (-6, 18, 20))
CAM_SIDE = (-150.0, 22.0, 200.0, (-6, 24, 28))
CAM_TOP = (125.0, 34.0, 200.0, (-4, 30, 16))
CAM_PIN = (-170.0, 22.0, 150.0, (-10, 24, 14))
BASE = ["ArmFront", "FrontPlate", "servo"]
ALL = BASE + ["head", "slider", "pinion", "jaw"]
STEPS = ["1  Gripper SG90 in the FrontPlate window",
         "2  Head v4 over the servo onto its tabs, 2 x M2 x 10",
         "3  Slider v4 in from the fixed-jaw (-y) end",
         "4  Servo to CLOSED, Pinion v4 onto the spline",
         "5  Jaw v2 onto the slider tenon, M2 x 8",
         "6  Calibrate the gripper limits in firmware"]
H = 60.0
seq = [
    (3.0, "D6 arm: wide base + twist lock, counterweight swing, spanner gripper", dict(cam=CAM_ARM, show=["arm"] + ALL, inset="arm")),
    (1.6, "Spanner gripper v4 on the arm's front plate", dict(cam=CAM_ASSY, show=ALL)),
    (0.6, "Spanner gripper v4 on the arm's front plate", dict(head_z=H, slider_y=-60, pin_z=40, jaw_z=40, show=BASE, inset="steps", step=0)),
    (1.4, STEPS[0], dict()),
    (1.8, STEPS[1], dict(head_z=0, show=BASE + ["head"], step=1)),
    (2.4, STEPS[2], dict(slider_y=0, show=BASE + ["head", "slider"], step=2)),
    (1.8, STEPS[3], dict(pin_z=0, show=BASE + ["head", "slider", "pinion"], step=3)),
    (1.8, STEPS[4], dict(jaw_z=0, show=ALL, step=4)),
    (1.2, "Assembled", dict(cam=CAM_SIDE, step=5)),
    (1.8, "New in v4: a bigger pinion (red): 20 teeth, was 16", dict(cam=CAM_PIN, inset="pinion")),
    (1.4, "Each degree of servo now moves the jaw 25 % further", dict()),
    (1.4, "Working: fixed jaw + sliding jaw on a rack", dict(cam=CAM_SIDE, inset="along")),
    (2.4, "Servo turns the pinion 140°: the jaw opens to 25.4 mm (v3: 20.5 mm)", dict(tr=TRAV)),
    (1.0, "A 22 mm cube: too big for v3", dict(obj="cube_l")),
    (1.6, "Close: gripped", dict(tr=CUBE_L - 1.0)),
    (0.9, "Close: gripped", dict()),
    (1.4, "Open and release", dict(tr=TRAV)),
    (0.6, "A 15 mm cube", dict(obj="cube_s")),
    (1.4, "Small objects still grip: the jaw still closes to 1 mm", dict(tr=CUBE_S - 1.0)),
    (0.8, "Small objects still grip: the jaw still closes to 1 mm", dict()),
    (1.2, "An 8 mm rod: the V-grooves centre it", dict(tr=TRAV * 0.5, obj="cyl")),
    (1.4, "An 8 mm rod: the V-grooves centre it", dict(tr=CYL_D - 1.0)),
    (0.8, "An 8 mm rod: the V-grooves centre it", dict()),
    (1.4, "Open fully again", dict(tr=TRAV, obj="", cam=CAM_TOP)),
    (1.6, "Over-travel: the end wall stops the slider 1 mm past full open, rack still meshed", dict(tr=TRAV + WALL)),
    (1.2, "Set the firmware open limit ~5° short of the wall", dict(tr=TRAV)),
    (1.8, "Reprint Head v4, Slider v4 and Pinion v4. Jaw v2 is unchanged", dict(tr=0, cam=CAM_SIDE)),
    (1.2, "Reprint Head v4, Slider v4 and Pinion v4. Jaw v2 is unchanged", dict()),
]
EASED = ("tr", "head_z", "slider_y", "pin_z", "jaw_z")
st = dict(tr=0.0, head_z=0.0, slider_y=0.0, pin_z=0.0, jaw_z=0.0, cam=CAM_ARM,
          show=["arm"] + ALL, obj="", inset="arm", step=0)
ease = lambda t: 0.5 - 0.5 * math.cos(math.pi * min(max(t, 0), 1))
frames = []
for dur, cap, tg in seq:
    s0 = dict(st)
    for k in ("show", "obj", "inset", "step"):
        if k in tg:
            st[k] = tg[k]
    n = max(1, int(round(dur * FPS)))
    jump = dur < 0.7 and any(k in tg for k in ("head_z", "slider_y"))   # parts lifted off between shots
    for i in range(n):
        t = 1.0 if jump else ease((i + 1) / n)
        f = {k: s0[k] + (tg.get(k, s0[k]) - s0[k]) * t for k in EASED}
        cam = tg.get("cam", s0["cam"])
        ct = ease((i + 1) / n)
        f["cam"] = tuple(s0["cam"][k] + (cam[k] - s0["cam"][k]) * ct for k in range(3)) + \
            (tuple(a + (b - a) * ct for a, b in zip(s0["cam"][3], cam[3])),)
        f.update(cap=cap, show=st["show"], obj=st["obj"], inset=st["inset"], step=st["step"])
        frames.append(f)
    for k in EASED:
        st[k] = tg.get(k, s0[k])
    st["cam"] = tg.get("cam", s0["cam"])
print(len(frames), "frames")

INTRO_N = int(round(seq[0][0] * FPS))
out = []
for f in frames:
    tr_ = f["tr"]
    m = {n: M(np.eye(4)) for n in parts}
    S_ = am.tr(0, tr_ + f["slider_y"], 0)
    m["slider"] = M(S_)
    m["jaw"] = M(S_ @ am.tr(0, 0, f["jaw_z"]))
    m["pinion"] = M(am.tr(0, 0, f["pin_z"]) @ rotz_about(tr_ / R))
    m["head"] = M(am.tr(0, 0, f["head_z"]))
    vis = {n: n in f["show"] for n in parts}
    for o in ("cube_l", "cube_s", "cyl"):
        vis[o] = f["obj"] == o
    m["cube_l"] = M(am.tr(XC, YF + CUBE_L / 2, 33.0))
    m["cube_s"] = M(am.tr(XC, YF + CUBE_S / 2, 37.0))
    m["cyl"] = M(am.tr(XC, YF + CYL_D / 2, 40.0))
    fr = dict(M=m, vis=vis, cam=f["cam"], cap=f["cap"])
    if f["inset"] == "arm" and len(out) < INTRO_N:
        fr["camxyz"] = intro_cam(len(out) / INTRO_N)
    out.append(fr)
json.dump(dict(parts=meta, frames=out,
               legend=[[RED, "NEW in v4: 20-tooth pinion"], ["#9aa4ad", "Head v4 (5 mm longer each end)"],
                       ["#f0a500", "Slider v4 (34 mm rack)"], ["#e8b040", "Jaw v2 (unchanged)"],
                       ["#2b6cb0", "gripper SG90"]]),
          open(OUT / "frames.json", "w"))


# ------------------------------------------------------------- insets
def sec(mesh, plane, x0=4.0):
    if plane == "along":
        s_ = mesh.section(plane_origin=[x0, 0, 0], plane_normal=[1, 0, 0])
        Mx = np.array([[0, 1, 0, 0], [0, 0, 1, 0], [1, 0, 0, 0], [0, 0, 0, 1.0]])
    else:
        s_ = mesh.section(plane_origin=[0, 0, sg.zoff_v2(sg.P) + 5.0], plane_normal=[0, 0, 1])
        Mx = np.eye(4)
    if s_ is None:
        return []
    pp, _ = s_.to_2D(to_2D=Mx)
    return pp.polygons_full


def draw(ax, polys, fc, ec, off=(0, 0)):
    for g in polys:
        ax.add_patch(MP(np.array(g.exterior.coords) + off, fc=fc, ec=ec, lw=0.6))
        for h in g.interiors:
            ax.add_patch(MP(np.array(h.coords) + off, fc="white", ec=ec, lw=0.4))


A = {"head": sec(head, "along"), "sl": sec(slider, "along") + sec(jaw, "along")}
OLDP = CB.parent / "old_data" / "other_designs" / "superseded_parts" / "spanner_gripper_v3" / "GripperSpannerPinion_v3.stl"
pin3 = trimesh.load(OLDP)
P_SEC = {"v3": sec(pin3, "plan"), "v4": sec(pin, "plan")}
for i, f in enumerate(frames):
    fig, ax = plt.subplots(figsize=(4.6, 3.0), dpi=100)
    if f["inset"] == "arm":
        ax.axis("off")
        ax.set_title("D6: the design the group is building", fontsize=10, weight="bold")
        for k, s in enumerate(["Foot_v2_wide + SwingTrack_v2 (twist lock)", "Swing_v4 counterweight (7 x 2p)",
                               "ArmSpring, Arm, ArmFront, FrontPlate (supplied)",
                               "Spanner gripper v4: Head v4, Slider v4,", "   Pinion v4, Jaw v2"]):
            ax.text(0.02, 0.84 - k * 0.17, s, transform=ax.transAxes, fontsize=8.6, color="#222")
    elif f["inset"] == "steps":
        ax.axis("off")
        ax.set_title("Assembly order", fontsize=10, weight="bold")
        for k, s in enumerate(STEPS):
            ax.text(0.02, 0.88 - k * 0.16, s, transform=ax.transAxes, fontsize=8.2,
                    color="#111" if k == f["step"] else "#888", weight="bold" if k == f["step"] else "normal")
    elif f["inset"] == "pinion":
        for k, (col, dx) in (("v3", ("#9a9a9a", -26)), ("v4", (RED, 0))):
            draw(ax, P_SEC[k], col, "#333", (dx, 0))
        ax.text(SX - 26, SY - 13.5, "v3: 16 teeth\nR 8 mm, 0.14 mm/°", ha="center", fontsize=8)
        ax.text(SX, SY - 15.5, "v4: 20 teeth\nR 10 mm, 0.175 mm/°", ha="center", fontsize=8, color=RED, weight="bold")
        ax.set_xlim(SX - 40, SX + 14); ax.set_ylim(SY - 19, SY + 13); ax.set_aspect("equal")
        ax.set_xticks([]); ax.set_yticks([]); ax.set_title("Pinion, same scale", fontsize=9)
    else:
        draw(ax, A["head"], "#c9ced6", "#555")
        draw(ax, A["sl"], "#f0a500", "#8a5b00", (f["tr"], 0))
        if f["obj"]:
            w = dict(cube_l=CUBE_L, cube_s=CUBE_S, cyl=CYL_D)[f["obj"]]
            zc = dict(cube_l=33.0, cube_s=37.0, cyl=40.0)[f["obj"]]
            ax.add_patch(Rectangle((YF, zc - w / 2), w, w, fc="none", ec=dict(cube_l="#8e44ad", cube_s="#c0392b", cyl="#2e86c1")[f["obj"]], lw=1.2, ls="--"))
        ax.axvline(YF + V3_MAX, color="#777", ls=":", lw=1)
        ax.text(YF + V3_MAX + 0.5, 50.5, "v3 max", fontsize=7, color="#777")
        ax.axvline(SY, color=RED, ls="--", lw=0.8)
        ax.set_xlim(-10, 70); ax.set_ylim(0, 54); ax.set_aspect("equal"); ax.set_xticks([]); ax.set_yticks([])
        ax.set_title("Section along the channel (Head v4)", fontsize=9)
        gap = 1 + f["tr"]
        msg = f"gap {gap:.1f} mm" if f["tr"] <= TRAV + 1e-6 else "STOPPED by the end wall"
        ax.text(0.5, 0.05, msg, transform=ax.transAxes, ha="center", fontsize=10, weight="bold",
                color="#1b7a3a" if "STOPPED" in msg else "#333")
    fig.tight_layout()
    fig.savefig(OUT / "inset" / f"{i:04d}.png")
    plt.close(fig)
print("insets done")
