"""SwingTrack_v1: carry the Swing on the base instead of on the base servo.

Problem
-------
In D6 the whole arm (arm, Swing, counterweight and coins, about 150 g) hangs on
the base SG90: its weight and its tipping moment (several kg.mm when the arm
reaches out, see counterweight/README.md) go through the horn into the servo's
small output shaft and its plastic bushing. The shaft bends, the Swing rocks
and the horn works loose.

Change
------
A ring track fixed to Foot_v2_wide, directly under the rim of the Swing disc:

  * Ring r 14..19 mm, top TRACK_GAP below the Swing_v3 disc underside. When the
    arm leans, the disc lands on the ring on that side, so the moment goes into
    the base, not into the servo shaft. With light contact (PTFE tape, see
    README) the ring also takes the weight. The servo then only turns the Swing.
  * The ring stays inside the disc's footprint (r <= 19): the arm's wire bundle
    drops off the Swing's +x edge at r >= 20 and turns with it, so nothing
    outside the disc may be added at that height.
  * Its underside is 1 mm above the base SG90's case top; the horn arms sit in
    the Swing_v3 recess above the ring top.
  * Two legs carry the ring down to the wide foot. They keep out of the SG90
    (case + tabs, 1 mm clearance) and the base-wire lane (x 9..19 on the +y side,
    and the exit at y 0), and their feet follow the foot's plate, cross arms and
    buttresses exactly, so the part sits on the foot without rocking. Glue it.
  * Separate part: fit it after the base servo and its tab screws, before the
    Swing. It is lowered straight down over the servo.

Run:  python3 make_swing_track.py      -> ../stl/SwingTrack_v1.stl + checks
AI-assisted (Claude Code). CAD only: dry-fit before relying on it.
"""
import math
import sys
from pathlib import Path

import numpy as np
import trimesh
from shapely.geometry import Point, Polygon, box
from shapely.ops import unary_union

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "sim_model"))
import arm_model as am  # noqa: E402

# v1 is superseded by twist_lock/SwingTrack_v2_twistlock; its STL is kept in old_data
OUT = HERE.parents[2] / "old_data" / "other_designs" / "superseded_parts" / "SwingTrack_v1.stl"

R_IN, R_OUT = 14.0, 19.0       # ring radii (inside the Swing disc, r 20)
TRACK_GAP = 0.3                # ring top below the Swing_v3 disc underside
SWING_V3_DROP = 1.8            # Swing_v3 disc underside is this far below SWING_Z
BAND_BOTTOM_CLEAR = 1.0        # ring underside above the SG90 case top
SERVO_CLEAR = 1.0              # legs keep this far from the SG90 case and tabs (plan)
LANE = [box(9.0, -6.0, 19.5, 100.0), box(4.0, -6.0, 19.5, 6.0)]   # base wire lane + exit


def extrude(poly, z0, z1):
    ms = []
    for g in getattr(poly, "geoms", [poly]):
        m = trimesh.creation.extrude_polygon(g, z1 - z0)
        m.apply_translation([0, 0, z0])
        ms.append(m)
    return ms[0] if len(ms) == 1 else trimesh.boolean.union(ms, engine="manifold")


def parts_world():
    d = [x for x in am.DESIGNS if x.key == "D6"][0]
    if not d.parts:
        d.build()
    P = {p.name: p for p in d.parts}
    assert P["Foot_v2_wide"].link == P["servo_base"].link == "foot"   # foot frame = world frame
    return d, P


def make():
    d, P = parts_world()
    foot = P["Foot_v2_wide"].mesh.copy()                 # foot link = world frame
    servo = P["servo_base"].mesh.copy()
    sv = servo.vertices                                   # case top, not the boss/spline
    r = np.hypot(sv[:, 0], sv[:, 1])
    case_top = sv[r > am.SG90["boss_r"] + 0.5][:, 2].max()
    disc_under = am.SWING_Z - SWING_V3_DROP
    top = disc_under - TRACK_GAP
    bottom = case_top + BAND_BOTTOM_CLEAR

    ring = Point(0, 0).buffer(R_OUT, 256).difference(Point(0, 0).buffer(R_IN, 256))
    # servo footprint in plan (case + tabs), grown by the clearance
    sb = servo.bounds
    keep = box(sb[0][0], sb[0][1], sb[1][0], sb[1][1]).buffer(SERVO_CLEAR, join_style=2)
    legs2d = ring.difference(unary_union([keep] + LANE))
    legs2d = unary_union([g for g in getattr(legs2d, "geoms", [legs2d]) if g.area > 20])
    band = extrude(ring, bottom, top)
    legs = extrude(legs2d, am.FOOT_TOP - 0.6, bottom + 0.01)
    track = trimesh.boolean.union([band, legs], engine="manifold")
    track = trimesh.boolean.difference([track, foot], engine="manifold")   # feet follow the foot
    info = dict(top=top, bottom=bottom, case_top=case_top, disc_under=disc_under,
                legs_area=legs2d.area, leg_angles=leg_angles(legs2d))
    return track, info, P


def leg_angles(poly):
    out = []
    for g in getattr(poly, "geoms", [poly]):
        a = np.degrees(np.arctan2(*np.array(g.exterior.coords)[:, ::-1].T)) % 360
        out.append((round(float(a.min()), 0), round(float(a.max()), 0)))
    return out


def overlap(a, b):
    m = trimesh.boolean.intersection([a, b], engine="manifold")
    return 0.0 if len(m.faces) == 0 else m.volume


def checks(track, info, P):
    print(f"  ring top z {info['top']:.2f} (Swing_v3 disc underside {info['disc_under']:.2f}, gap {TRACK_GAP})")
    print(f"  ring underside z {info['bottom']:.2f} (SG90 case top {info['case_top']:.2f})")
    print(f"  legs: {info['legs_area']:.0f} mm^2 in plan, angles {info['leg_angles']}")
    print(f"  watertight {track.is_watertight}, volume {track.volume:.0f} mm^3 "
          f"(~{track.volume * am.PLA_DENSITY:.1f} g solid), max r {np.hypot(*track.vertices[:, :2].T).max():.2f}")
    foot = P["Foot_v2_wide"].mesh
    servo = P["servo_base"].mesh
    print(f"  overlap with Foot_v2_wide : {overlap(track, foot):.3f} mm^3")
    print(f"  overlap with base SG90    : {overlap(track, servo):.3f} mm^3")
    # Swing parts turning a full circle above it
    sw = [p for p in P.values() if p.link == "swing"]
    worst = 0.0
    for yaw in range(0, 360, 5):
        Tsw = am.rz(yaw) @ am.tr(0, 0, am.SWING_Z)
        for p in sw:
            m = p.mesh.copy(); m.apply_transform(Tsw)
            worst = max(worst, overlap(track, m))
    print(f"  overlap with the Swing parts over a full turn (5 deg steps): {worst:.3f} mm^3")
    lane = unary_union(LANE)
    feet = track.section(plane_origin=[0, 0, am.FOOT_TOP + 0.3], plane_normal=[0, 0, 1])
    if feet is not None:
        fp, _ = feet.to_2D(to_2D=np.eye(4))
        hit = sum(lane.intersection(g).area for g in fp.polygons_full)
        print(f"  footprint on the plate inside the base-wire lane: {hit:.2f} mm^2")


if __name__ == "__main__":
    track, info, P = make()
    track.export(OUT)
    print(f"wrote {OUT.relative_to(HERE.parents[2])}")
    checks(track, info, P)
