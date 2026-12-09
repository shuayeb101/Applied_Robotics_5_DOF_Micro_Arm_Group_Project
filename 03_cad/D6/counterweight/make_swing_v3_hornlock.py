"""Swing_v3_counterweight_hornlock: stop the counterweight Swing coming off the base servo.

Problem (measured from Swing_v2_counterweight.stl)
--------------------------------------------------
The Swing sits on the base servo's horn with nothing holding it down:
  * Under the disc there is only a Ø6 mm pocket for the horn hub / screw head.
  * That pocket is BLIND: the shoulder-servo bay floor closes it (solid z 4.9..6.6),
    so the horn screw is hidden under the Swing and the Swing cannot be screwed
    to the horn or to the spline.
  * The disc underside is flat: no recess, so the horn does not key into it.
The counterweight (~57 g at 52 mm) adds a constant tipping moment on that loose
joint (about 2600 g.mm when the arm doesn't balance it), and the base turns
50 % more inertia, so the Swing lifts or twists off the horn.

Change (everything else is the v2 part, unchanged)
---------------------------------------------------
1. The disc (r <= 20 mm only) is thickened 1.8 mm DOWNWARD and a "+" horn recess
   1.8 mm deep is cut into the new material. The horn plate's top stays at the
   old disc underside (z = 0), so the Swing height, the shoulder axis and every
   D6 dimension are unchanged. The recess takes the double-arm horn in either
   axis, the cross horn or the single-arm horn.
2. Two horn screws go from below through the horn's arm holes into the disc
   (drill the pilots using the horn as a template). The horn now keys the
   Swing (torque) and holds it down (pull-off).
3. A Ø5 mm screwdriver hole through the bay floor on the axis, so the SG90 horn
   screw is driven into the spline AFTER the Swing + horn are on (before the
   shoulder servo goes in, as in the D6 assembly order).
4. The hub pocket is opened from Ø6.0 to Ø7.6 (flaw log: the 6.0 mm seat was
   too small for the horn).

Run from anywhere:  python3 make_swing_v3_hornlock.py
AI-assisted (Claude Code). CAD only: print it and dry-fit on the real horn.
"""
from pathlib import Path

import numpy as np
import trimesh
from shapely.geometry import Point, Polygon
from shapely.ops import unary_union

D6 = Path(__file__).resolve().parents[1]
# v2 (counterweight, no horn lock) is superseded and kept in old_data as the source
SRC = D6.parents[1] / "old_data" / "other_designs" / "superseded_parts" / "Swing_v2_counterweight.stl"
OUT = D6 / "stl" / "Swing_v3_counterweight_hornlock.stl"

DISC_R = 20.0          # Swing disc radius
EXTRA = 1.8            # disc thickened downward by this much (= recess depth)
FIT = 0.3              # clearance round the horn outline
HORN_HUB_D = 7.6       # SG90 horn hub (also the new hub pocket)
HORN_ROOT_W = 6.4      # horn arm width at the hub
HORN_TIP_W = 4.4       # horn arm width at the tip
HORN_TIP_R = 16.0      # centre of the arm's round tip from the axis (double-arm horn)
HUB_POCKET_TOP = 4.9   # underside of the bay floor (measured)
FLOOR_TOP = 6.6        # top of the bay floor (measured)
ACCESS_D = 5.0         # screwdriver hole through the floor (SG90 horn screw head ~4 mm)


def extrude(poly, z0, z1):
    m = trimesh.creation.extrude_polygon(poly, z1 - z0)
    m.apply_translation([0, 0, z0])
    return m


def cyl(d, z0, z1):
    m = trimesh.creation.cylinder(radius=d / 2, height=z1 - z0, sections=64)
    m.apply_translation([0, 0, (z0 + z1) / 2])
    return m


def horn_recess():
    def arm(angle):
        a = np.radians(angle)
        u, n = np.array([np.cos(a), np.sin(a)]), np.array([-np.sin(a), np.cos(a)])
        tip = HORN_TIP_R * u
        return unary_union([
            Polygon([tuple(n * HORN_ROOT_W / 2), tuple(tip + n * HORN_TIP_W / 2),
                     tuple(tip - n * HORN_TIP_W / 2), tuple(-n * HORN_ROOT_W / 2)]),
            Point(*tip).buffer(HORN_TIP_W / 2, 32)])
    return unary_union([Point(0, 0).buffer(HORN_HUB_D / 2, 64)] +
                       [arm(a) for a in (0, 90, 180, 270)]).buffer(FIT / 2)


def make():
    swing = trimesh.load(SRC, force="mesh")
    # footprint of the disc at its underside (keeps the cable hole and other holes)
    sec = swing.section(plane_origin=[0, 0, 0.3], plane_normal=[0, 0, 1])
    paths, _ = sec.to_2D(to_2D=np.eye(4))
    footprint = unary_union(list(paths.polygons_full))
    pad = footprint.intersection(Point(0, 0).buffer(DISC_R, 128))
    body = trimesh.boolean.union([swing, extrude(pad, -EXTRA, 0.01)], engine="manifold")
    cuts = [extrude(horn_recess(), -EXTRA - 1, 0.0),
            cyl(HORN_HUB_D + FIT, -EXTRA - 1, HUB_POCKET_TOP),
            cyl(ACCESS_D, HUB_POCKET_TOP - 0.1, FLOOR_TOP + 1)]
    out = trimesh.boolean.difference([body] + cuts, engine="manifold")
    return swing, out


def check(old, new):
    """The v2 material above the disc underside must be untouched (except the hub
    pocket / access hole), and nothing may be added outside the disc."""
    added = trimesh.boolean.difference([new, old], engine="manifold")
    removed = trimesh.boolean.difference([old, new], engine="manifold")
    print(f"  added   {added.volume:8.1f} mm^3, z {added.bounds[0][2]:.2f}..{added.bounds[1][2]:.2f}, "
          f"max r {np.hypot(*added.vertices[:, :2].T).max():.2f} mm")
    print(f"  removed {removed.volume:8.1f} mm^3, max r {np.hypot(*removed.vertices[:, :2].T).max():.2f} mm "
          f"(hub pocket Ø{HORN_HUB_D + FIT:.1f} + access Ø{ACCESS_D:.1f})")
    print(f"  watertight {new.is_watertight}, bounds z {new.bounds[0][2]:.2f}..{new.bounds[1][2]:.2f}")


if __name__ == "__main__":
    old, new = make()
    new.export(OUT)
    print(f"wrote {OUT.relative_to(D6.parents[1])}")
    check(old, new)
