"""Labelled overview picture of the D6 arm: ../D6_overview.png.

Numbers match the parts list in current_build/README.md (print files 1-12); S = SG90 servo.
Run from this folder:
  python3 gen_overview.py            (exports parts/ and scene.json)
  ln -s ../../gripper/demo/node_modules node_modules   (or: npm i three@0.170.0)
  python3 -m http.server 8767 &  then  node shot.js
AI-assisted (Claude Code)."""
import json
import os
import sys

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
import build_assembly as ba  # noqa: E402

# name in build_assembly -> (label, colour, where the label text goes: (x, y) in px on the 1900x1000 picture)
PARTS = {
    "Foot_v2_wide": ("1  Foot_v2_wide (wide base)", "#8f86c9", (420, 780)),
    "SwingTrack_v2_twistlock": ("12  SwingTrack_v2_twistlock (glued to the foot)", "#5aa0a0", (420, 450)),
    "Swing_v4_counterweight_twistlock": ("2  Swing_v4 (counterweight + twist lock)", "#d46a8c", (420, 330)),
    "Swing_v2_counterweight_lid": ("3  Counterweight lid (7 x 2p coins inside)", "#e3a1b6", (420, 240)),
    "ArmSpring": ("4  ArmSpring (link 1, supplied)", "#6d93c7", (760, 130)),
    "Arm": ("5  Arm (link 2, supplied)", "#d9b45a", (1010, 175)),
    "ArmFront": ("6  ArmFront (supplied)", "#d98a62", (1250, 220)),
    "FrontPlate": ("7  FrontPlate (supplied)", "#7d5fb0", (1480, 330)),
    "GripperSpannerHead_v4": ("8  Gripper Head v4 (fixed jaw)", "#4f7fb5", (1480, 470)),
    "GripperSpannerSlider_v4": ("9  Gripper Slider v4 (rack)", "#f0a500", (1480, 740)),
    "GripperSpannerJaw_v2": ("10  Gripper Jaw v2 (moving jaw)", "#e8b040", (1480, 640)),
    "GripperSpannerPinion_v4": ("11  Gripper Pinion v4 (20 teeth)", "#e0202a", (1480, 400)),
}
SERVO = "#6b6f75"

os.makedirs(os.path.join(HERE, "parts"), exist_ok=True)
parts = ba.build()
scene = []
for name, tris in parts.items():
    m = trimesh.Trimesh(tris.reshape(-1, 3), np.arange(len(tris) * 3).reshape(-1, 3), process=True)
    m.export(os.path.join(HERE, "parts", name + ".stl"))
    if name in PARTS:
        label, col, off = PARTS[name]
    else:                                                   # servos
        label, col, off = ("", SERVO, (0, 0))
    v = m.vertices
    top = v[v[:, 2] >= np.percentile(v[:, 2], 85)]          # anchor: middle of the part's top
    anchor = top.mean(axis=0)
    if name == "Foot_v2_wide":                              # a point on the open part of the disc
        anchor = np.array([-60.0, -40.0, 1.6])
    elif name == "SwingTrack_v2_twistlock":                 # its top is hidden under the swing: use the front face
        front = v[v[:, 1] <= np.percentile(v[:, 1], 8)]
        anchor = front.mean(axis=0)
    scene.append(dict(name=name, colour=col, label=label, off=off, anchor=anchor.round(2).tolist()))
json.dump(dict(parts=scene, servo_label="Grey: SG90 servo (5 in all)", servo_anchor=
               np.asarray(parts["Servo_Arm1"]).reshape(-1, 3).mean(0).round(2).tolist()),
          open(os.path.join(HERE, "scene.json"), "w"))
print(len(scene), "parts")
