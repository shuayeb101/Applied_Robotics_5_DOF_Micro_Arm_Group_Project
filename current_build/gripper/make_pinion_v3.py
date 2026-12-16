"""GripperSpannerPinion_v3: the v2 pinion with the supplied gear's spline socket.

Problem: the printed v2 pinion (plain round 4.7 mm bore) does not fit the SG90
spline. The supplied GripperGear.stl does fit, so v3 copies its socket exactly:
a 12-point star, about 4.2 mm across the flats (root) and 5.6 mm across the
points (tips), taken straight from a cross-section of GripperGear.stl.

Everything else (teeth, horn-screw hole, screw-head counterbore, position in the
assembly) is the same as v2. The socket keeps the v2 depth (3.6 mm).

python3 make_pinion_v3.py   -> old_data/.../spanner_gripper_v3/GripperSpannerPinion_v3.stl (archived)
AI-assisted (Claude Code).
"""
import os

import numpy as np
import trimesh
from shapely.geometry import Polygon

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
GEAR = os.path.join(REPO, "old_data", "original_design", "3d_models", "GripperGear.stl")
V2 = os.path.join(REPO, "old_data", "other_designs", "superseded_parts", "GripperSpannerPinion_v2.stl")
# Superseded by Pinion v4 (make_gripper_v4.py reuses gear_socket() from here).
OUT = os.path.join(REPO, "old_data", "other_designs", "superseded_parts", "spanner_gripper_v3", "GripperSpannerPinion_v3.stl")

SPLINE_DEPTH = 3.6   # same as v2 (spanner_gripper.py: spline_depth)
V2_BORE_R = 2.35     # v2 bore radius (4.7 mm), filled before the star is cut


def gear_socket():
    """The spline socket outline of the supplied gear, centred on (0, 0)."""
    g = trimesh.load(GEAR, force="mesh")
    sec = g.section(plane_origin=(0, 0, 2.0), plane_normal=(0, 0, 1))
    loops = [l[:, :2] for l in sec.discrete if np.ptp(l[:, :2], axis=0).max() < 7]
    assert len(loops) == 1, "expected one socket loop in GripperGear.stl at z = 2 mm"
    pts = loops[0]
    return pts - pts.mean(axis=0)


def main():
    pin = trimesh.load(V2, force="mesh")
    lo, hi = pin.bounds
    cx, cy = (lo[:2] + hi[:2]) / 2          # shaft axis
    z0 = lo[2]                              # spline end of the pinion

    socket = gear_socket()
    r = np.linalg.norm(socket, axis=1)

    fill = trimesh.creation.cylinder(radius=V2_BORE_R + 0.05, height=SPLINE_DEPTH, sections=64)
    fill.apply_translation((cx, cy, z0 + SPLINE_DEPTH / 2))
    star = trimesh.creation.extrude_polygon(Polygon(socket).buffer(0), SPLINE_DEPTH + 1.0)
    star.apply_translation((cx, cy, z0 - 1.0))

    v3 = trimesh.boolean.union([pin, fill], engine="manifold")
    v3 = trimesh.boolean.difference([v3, star], engine="manifold")
    assert v3.is_watertight
    v3.export(OUT)
    print(f"socket: 12-point star, {2 * r.min():.2f} mm root / {2 * r.max():.2f} mm tips, "
          f"{SPLINE_DEPTH} mm deep")
    print(f"-> {OUT}  ({len(v3.faces)} faces, {v3.volume / 1000:.2f} cm3)")


if __name__ == "__main__":
    main()
