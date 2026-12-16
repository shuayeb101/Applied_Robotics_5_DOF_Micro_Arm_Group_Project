"""Build the print package for the confirmed main design (D6):
spanner gripper v4 + swing counterweight with twist lock + wide base.

Every part that has to be printed is copied once, laid in its print orientation
(flat face on the bed, z = 0, centred), written as binary STL, and listed with
its settings on a print sheet. Everything goes into one zip.

python3 make_print_package.py   -> D6_print_files.zip (+ the folder it is made from)
AI-assisted (Claude Code).
"""
import math
import os
import shutil
import zipfile

import numpy as np
import trimesh

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
BASE = os.path.join(REPO, "current_build", "stl")
NEW = os.path.join(REPO, "current_build", "stl")
NAME = "D6_print_files"
OUT = os.path.join(HERE, NAME)

# (number, file, source dir, rotation (axis, deg) to print orientation, settings, notes)
STD = "PLA, 0.2 mm layers, 3 perimeters, 20 % infill"
PARTS = [
    ("01", "Foot_v2_wide", NEW, None, STD + ", brim",
     "Needs a bed of at least 180 x 180 mm. Plate down, no supports. Brim recommended (thin 180 mm disc can lift at the edge). Check it lies flat after printing."),
    ("02", "Swing_v4_counterweight_twistlock", NEW, None, STD + ", supports from build plate only",
     "Coin pocket on the bed; supports needed under the swing disc, the boom and the 4 twist-lock hooks under the disc rim (the pocket hangs 14.5 mm below the disc). The horn recess (+ shape, 1.8 mm deep) is on the disc underside: add a support blocker over it, or pick every bit of support out of it, so the horn sits fully home. Clean the top face of each hook tooth (it runs under the track lip with 0.3 mm clearance)."),
    ("03", "Swing_v2_counterweight_lid", NEW, None, STD, "Flat, no supports."),
    ("04", "ArmSpring", BASE, None, STD, "Supplied part, unchanged (link 1). Let the slicer auto-repair: the supplied file has a few non-manifold edges."),
    ("05", "Arm", BASE, None, STD, "Supplied part, unchanged (link 2). Let the slicer auto-repair (non-manifold edges in the supplied file)."),
    ("06", "ArmFront", BASE, None, STD, "Supplied part, unchanged. Let the slicer auto-repair (non-manifold edges in the supplied file)."),
    ("07", "FrontPlate", BASE, None, STD, "Supplied part, unchanged. Flat, no supports."),
    ("08", "GripperSpannerHead_v4", NEW, None, STD,
     "Plinth face down (as exported). No supports: the hollow plinth pockets bridge <= 10 mm. v4 (Dec 2026): same as v3 but 5 mm longer at each end for the bigger pinion's longer stroke (gap 1.0-25.4 mm). As in v3, the +y end of the slide channel is closed by a 2 mm wall, so the slider goes in from the fixed-jaw (-y) end. A slot goes up into the slanted dovetail wall for the slider's fin (bridged roof, no supports): clear any stringing out of it. The 2 screw holes are 2.8 mm (v2's 2.3 mm printed too small) for M2 x 10 bolts."),
    ("09", "GripperSpannerSlider_v4", NEW, None, "PLA, 0.12-0.15 mm layers, 100 % infill",
     "Bottom face down (as exported), rack teeth vertical. Fine layers for the teeth. v4: 34 mm long (v3: 29 mm) for the longer stroke; fits Head v4 only. The fin on the slanted side prints upward from the slant, no supports."),
    ("10", "GripperSpannerJaw_v2", NEW, ("x", 90), STD,
     "Already rotated so the jaw face is on the bed. No supports."),
    ("11", "GripperSpannerPinion_v4", NEW, None, "PLA, 0.12 mm layers, 100 % infill",
     "Flat. Print this first and test it on an SG90 spline. v4: 20 teeth, 22 mm across the tips (v3: 16 teeth). Like v3 it uses the supplied GripperGear's 12-point spline socket (4.2 mm root / 5.6 mm tips); the v2 round 4.7 mm bore did not fit."),
    ("12", "SwingTrack_v2_twistlock", NEW, ("x", 180), STD + ", 4 perimeters",
     "Flipped: lip top (the face the Swing rides on) flat on the bed, legs up, no supports. Keep that face and the lip underside clean; the hooks run under the lip with 0.3 mm clearance."),
]


def orient(m, rot):
    if rot:
        ax = {"x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}[rot[0]]
        m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(rot[1]), ax))
    c = m.bounds.mean(0)
    m.apply_translation((-c[0], -c[1], -m.bounds[0, 2]))
    return m


def main():
    if os.path.isdir(OUT):
        shutil.rmtree(OUT)
    os.makedirs(OUT)
    rows = []
    total = 0.0
    for num, name, src, rot, settings, note in PARTS:
        m = trimesh.load(os.path.join(src, name + ".stl"), force="mesh")
        m = orient(m, rot)
        fn = f"{num}_{name}.stl"
        m.export(os.path.join(OUT, fn))
        ext = m.extents
        vol = abs(m.volume) / 1000
        total += vol
        rows.append((fn, ext, vol, settings, note))
        assert ext[0] <= 180.01 and ext[1] <= 180.01, f"{name} does not fit a 180 mm bed"
    lines = [
        "CT6056 5-DOF micro arm - print files for the confirmed design (D6)",
        "Spanner gripper v4 + swing counterweight with twist lock + wide base",
        "=" * 70,
        "",
        f"{len(rows)} parts, print 1 of each. All files are in mm and already in print",
        "orientation (flat face on the bed). Default: " + STD + ".",
        "Largest part: 01_Foot_v2_wide, 180 x 180 mm footprint (needs a >= 180 mm bed).",
        f"Total part volume {total:.0f} cm3 (solid); roughly 90-110 g of PLA as printed.",
        "",
        "Part list",
        "-" * 70,
    ]
    for fn, ext, vol, settings, note in rows:
        lines += [f"{fn}",
                  f"   size {ext[0]:.1f} x {ext[1]:.1f} x {ext[2]:.1f} mm, volume {vol:.1f} cm3",
                  f"   settings: {settings}",
                  f"   notes: {note}", ""]
    lines += [
        "Not printed (hardware the group supplies)",
        "-" * 70,
        "5 x SG90 micro servos with their horns and screws; 7 x UK 2p coins (counterweight);",
        "1 x M3 x 10 self-tapping screw (counterweight lid); 1 x M2 x 8 self-tapping screw (jaw); 2 x M2 x 10 bolts (gripper head to ArmFront posts).",
        "",
        "Not needed from the supplied set: Foot, Swing, GripperGear, GripperRackTop,",
        "GripperRackBottom, GripperLeft, GripperRight (replaced in this design).",
        "",
        "Design files, checks and assembly instructions: current_build/build_guide/README.md",
        "in the group repository. Designed with AI assistance (Claude Code).",
    ]
    with open(os.path.join(OUT, "PRINT_SHEET.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")
    zp = os.path.join(HERE, NAME + ".zip")
    with zipfile.ZipFile(zp, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as z:
        for fn in sorted(os.listdir(OUT)):
            z.write(os.path.join(OUT, fn), os.path.join(NAME, fn))
    shutil.rmtree(OUT)
    print("\n".join(lines))
    print(f"\n-> {zp} ({os.path.getsize(zp) / 1e6:.2f} MB)")


if __name__ == "__main__":
    main()
