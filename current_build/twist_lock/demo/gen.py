"""Twist-lock demo video, step 1: part STLs, per-frame matrices (frames.json) and section insets.

Run from this folder:
  python3 gen.py && npm install && mkdir -p shots
  python3 -m http.server 8765 &   then   node cap.js
  ffmpeg -framerate 24 -i shots/%04d.png -framerate 24 -i inset/%04d.png -filter_complex "[1]scale=440:-1,pad=iw+4:ih+4:2:2:color=0x999999[i];[0][i]overlay=W-w-16:H-h-16" -c:v libx264 -pix_fmt yuv420p ../twist_lock_demo.mp4
AI-assisted (Claude Code). CAD animation only."""
import json, sys, math
from pathlib import Path
import numpy as np, trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon as MPoly

D6 = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(D6 / "twist_lock")); sys.path.insert(0, str(D6 / "sim_model"))
import make_twist_lock as tl, arm_model as am

OUT = Path(__file__).parent
(OUT / "parts").mkdir(exist_ok=True); (OUT / "inset").mkdir(exist_ok=True)
d, P = tl.t1.parts_world()
track = trimesh.load(tl.OUT_TRACK); swing = trimesh.load(tl.OUT_SWING)

COL = {"foot": "#aab3bb", "servo": "#2b6cb0", "track": "#d9468f", "swing": "#f0a500",
       "arm": "#e8e2d4", "grip": "#7a8b99", "coins": "#b87333"}
parts = {}   # name -> (mesh, link, colour, group)
parts["Foot_v2_wide"] = (P["Foot_v2_wide"].mesh, "foot", COL["foot"], "base")
parts["servo_base"] = (P["servo_base"].mesh, "foot", COL["servo"], "base")
parts["SwingTrack_v2"] = (track, "track", COL["track"], "track")
parts["Swing_v4"] = (swing, "swing", COL["swing"], "swing")
for n, p in P.items():
    if n in parts or n.startswith("Swing_v3") or p.link == "foot":
        continue
    if p.link == "swing" and not n.startswith("servo"):
        parts[n] = (p.mesh, "swing", COL["coins"] if "coin" in n else COL["swing"], "swing")
    else:
        c = COL["servo"] if n.startswith("servo") else (COL["grip"] if "Gripper" in n else COL["arm"])
        parts[n] = (p.mesh, p.link, c, "arm")
meta = []
for n, (m, link, c, g) in parts.items():
    m.export(OUT / "parts" / f"{n}.stl")
    meta.append(dict(name=n, colour=c, group=g))

# ---------------------------------------------------------------- timeline
FPS = 24
HOME = (0.0, 90.0, -70.0, -80.0)
ease = lambda t: 0.5 - 0.5 * math.cos(math.pi * min(max(t, 0), 1))
keys = []   # (frames, dict of targets, caption)


def lerp(a, b, t):
    return tuple(x + (y - x) * t for x, y in zip(a, b))


CAM_ISO = (-55.0, 30.0, 260.0, (0, 0, 22))
CAM_NEAR = (-60.0, 38.0, 175.0, (0, 0, 27))
CAM_WIDE = (-100.0, 14.0, 430.0, (-10, 0, 62))
seq = [
    # dur s, track_lift, swing_lift, yaw, q(sh,el,wr), arm_alpha, cam, caption
    (0.8, 40, 300, -90, HOME[1:], 0, CAM_ISO, "1  Base servo is screwed into Foot_v2_wide"),
    (2.2, 0, 300, -90, HOME[1:], 0, CAM_ISO, "1  SwingTrack_v2 drops straight down over the base servo"),
    (1.6, 0, 300, -90, HOME[1:], 0, CAM_NEAR, "2  Its lip has 4 notches. Run the base servo to its -90° end"),
    (1/24, 0, 45, -90, HOME[1:], 0, CAM_NEAR, "3  Swing_v4 + horn drop on: the 4 hooks pass through the 4 notches"),
    (3.2, 0, 0, -90, HOME[1:], 0, CAM_NEAR, "3  Swing_v4 + horn drop on: the 4 hooks pass through the 4 notches"),
    (1.2, 0, 0, -90, HOME[1:], 0, CAM_NEAR, "4  Drive the horn screw through the Ø5 hole in the bay floor"),
    (3.0, 0, 0, 0, HOME[1:], 0, CAM_NEAR, "5  Servo turns away from that end: hooks slide under the lip, LOCKED"),
    (1.0, 0, 0, 0, HOME[1:], 0, CAM_NEAR, "5  Swing can now only turn. It cannot lift off"),
    (2.0, 0, 0, 0, HOME[1:], 1, CAM_WIDE, "6  Fit the shoulder servo and the arm as before"),
    (2.0, 0, 0, 0, (20.0, -20.0, -10.0), 1, CAM_WIDE, "Working: arm out forward, back hooks hold"),
    (2.5, 0, 0, 90, (20.0, -20.0, -10.0), 1, CAM_WIDE, "Working: base turns to +90°, still locked"),
    (3.0, 0, 0, -70, (20.0, -20.0, -10.0), 1, CAM_WIDE, "Working: base turns to -70° (firmware stop), still locked"),
    (2.5, 0, 0, -20, (170.0, 0.0, 0.0), 1, CAM_WIDE, "Working: arm folded all the way over the back, front hooks hold"),
    (2.0, 0, 0, 0, HOME[1:], 1, CAM_WIDE, "Twist lock holds the Swing down at every working angle"),
    (1.0, 0, 0, 0, HOME[1:], 1, CAM_WIDE, "Twist lock holds the Swing down at every working angle"),
]
state = dict(track_lift=40.0, swing_lift=300.0, yaw=-90.0, q=HOME[1:], alpha=0.0, cam=CAM_ISO)
frames = []
for dur, tlift, slift, yaw, q, alpha, cam, cap in seq:
    s0 = dict(state)
    n = int(round(dur * FPS))
    for i in range(n):
        t = ease((i + 1) / n)
        st = dict(track_lift=s0["track_lift"] + (tlift - s0["track_lift"]) * t,
                  swing_lift=s0["swing_lift"] + (slift - s0["swing_lift"]) * t,
                  yaw=s0["yaw"] + (yaw - s0["yaw"]) * t,
                  q=lerp(s0["q"], q, t), alpha=s0["alpha"] + (alpha - s0["alpha"]) * t,
                  cam=(s0["cam"][0] + (cam[0] - s0["cam"][0]) * t, s0["cam"][1] + (cam[1] - s0["cam"][1]) * t,
                       s0["cam"][2] + (cam[2] - s0["cam"][2]) * t, lerp(s0["cam"][3], cam[3], t)),
                  cap=cap)
        frames.append(st)
    state.update(track_lift=tlift, swing_lift=slift, yaw=yaw, q=q, alpha=alpha, cam=cam)
print(len(frames), "frames")

# ---------------------------------------------------------------- matrices
out = []
for f in frames:
    T = am.link_transforms((f["yaw"],) + tuple(f["q"]))
    lift = am.tr(0, 0, f["swing_lift"])
    M = {}
    for n, (m, link, c, g) in parts.items():
        if link == "foot":
            X = np.eye(4)
        elif link == "track":
            X = am.tr(0, 0, f["track_lift"])
        else:
            X = lift @ T[link]
        M[n] = np.round(X.T.reshape(-1), 4).tolist()          # column-major for three.js
    eng = tl.engaged(f["yaw"])
    locked = f["swing_lift"] < 0.5 and min(eng.values()) > 1
    out.append(dict(M=M, cam=f["cam"], cap=f["cap"], arm=f["alpha"],
                    status=("LOCKED" if locked else ("OPEN: hooks over the notches" if f["swing_lift"] < 0.5 else "")),
                    eng=eng))
json.dump(dict(parts=meta, frames=out, fps=FPS), open(OUT / "frames.json", "w"))

# ---------------------------------------------------------------- section insets
HOOK = 40.0     # section through the +40 deg front hook (turns with the Swing)


def section(mesh, theta):
    th = math.radians(theta)
    n = np.array([-math.sin(th), math.cos(th), 0.0])
    s = mesh.section(plane_origin=[0, 0, 0], plane_normal=n)
    if s is None:
        return []
    M = np.array([[math.cos(th), math.sin(th), 0, 0], [0, 0, 1, 0], [n[0], n[1], n[2], 0], [0, 0, 0, 1]])
    p2, _ = s.to_2D(to_2D=M)
    return [g for g in p2.polygons_full if g.bounds[2] > 0]


sw_sec = section(swing, HOOK)          # swing frame, z from SWING_Z
tr_cache = {}
servo_sec = None
for i, f in enumerate(out):
    yaw, sl = frames[i]["yaw"], frames[i]["swing_lift"]
    key = round(yaw, 1)
    if key not in tr_cache:
        tr_cache[key] = section(track, HOOK + yaw)
    fig, ax = plt.subplots(figsize=(4.4, 3.4), dpi=100)
    for g in tr_cache[key]:
        ax.add_patch(MPoly(np.array(g.exterior.coords), fc=COL["track"], ec="#7a1d4d", lw=0.8))
    if frames[i]["track_lift"] < 0.5:
        for g in sw_sec:
            xy = np.array(g.exterior.coords) + [0, am.SWING_Z + sl]
            ax.add_patch(MPoly(xy, fc=COL["swing"], ec="#8a5b00", lw=0.8))
    ax.set_xlim(11, 25); ax.set_ylim(25.5, 35.5); ax.set_aspect("equal")
    ax.set_xticks([]); ax.set_yticks([])
    for s in ax.spines.values():
        s.set_color("#999")
    ax.set_title("Section through a front hook", fontsize=10)
    st = f["status"]
    if st:
        ax.text(0.5, 0.04, st, transform=ax.transAxes, ha="center", fontsize=11, weight="bold",
                color="#1b7a3a" if st == "LOCKED" else "#b23a00")
    ax.text(11.4, 32.6, "Swing", fontsize=8, color="#8a5b00")
    ax.text(11.4, 28.0, "track", fontsize=8, color="#7a1d4d")
    fig.tight_layout()
    fig.savefig(OUT / "inset" / f"{i:04d}.png")
    plt.close(fig)
print("insets done")
