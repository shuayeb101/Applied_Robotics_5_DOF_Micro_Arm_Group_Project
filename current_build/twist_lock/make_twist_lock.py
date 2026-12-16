"""Twist lock: SwingTrack_v2_twistlock + Swing_v4_counterweight_twistlock.

Problem
-------
SwingTrack_v1 stops the Swing tipping DOWN onto the base servo, but nothing but
the horn screw stops the opposite side lifting UP. The rotating group (Swing,
counterweight, arm, ~137 g) pivots on the ring edge and pulls up on the horn
screw: ~80 g with the arm straight out forward, ~390 g with the arm folded all
the way over the back (sim_model, 5 g payload). That pull is what takes the
Swing off the servo.

Change
------
A bayonet ("twist lock") between the Swing and the track:

  * Track v2: the v1 ring with an outward LIP at the top (r 14..19.5,
    LIP_T thick) over a slimmer band (r 14..17.3). Four NOTCHES are cut in the
    lip. Legs, feet, servo and wire-lane clearances are the same as v1.
    GLUE it to the foot (2-part epoxy on the leg feet): the hooks pull up on it.
  * Swing v4: Swing_v3 plus four HOOKS hanging under the disc rim: a wall
    outside the lip and a tooth that reaches in UNDER the lip (TOOTH_IN..r).
    Two at +-40 deg (front, clear of the arm's wire drop at +x) and two at
    180 +-20 deg (back). The rotating load always acts along the Swing's own
    x axis, so a front pair and a back pair cover every arm pose.
  * Fitting: turn the base servo to the END of its travel where the Swing's
    front points to -y (yaw -90). Only there do all four hooks line up with
    the four notches, so the Swing + horn drops straight down onto the
    spline. Drive the horn screw, then move the servo away from that end:
    the hooks turn under the lip and the Swing can no longer lift.
  * The notches line up again ONLY at that one end. Keep the firmware base
    limit 20 deg away from it (see README); from 20 deg on, each pair has at
    least 25 deg of tooth under the lip at every angle.
  * Removal: unscrew the horn screw, run the servo to that end, lift.

Run:  python3 make_twist_lock.py   -> ../stl/*.stl + checks
AI-assisted (Claude Code). CAD only: print and dry-fit before relying on it.
"""
import math
import sys
from pathlib import Path

import numpy as np
import trimesh
from shapely.geometry import Point, Polygon, box
from shapely.ops import unary_union

HERE = Path(__file__).resolve().parent
D6 = HERE.parent
sys.path.insert(0, str(D6 / "sim_model"))
sys.path.insert(0, str(D6 / "swing_track"))
import arm_model as am            # noqa: E402
import make_swing_track as t1     # noqa: E402

STL = D6 / "stl"
OUT_TRACK = STL / "SwingTrack_v2_twistlock.stl"
OUT_SWING = STL / "Swing_v4_counterweight_twistlock.stl"
SWING_V3 = STL / "Swing_v3_counterweight_hornlock.stl"

# --- heights (world = foot frame) -------------------------------------------
DISC_UNDER = am.SWING_Z - t1.SWING_V3_DROP      # 31.9, Swing_v3 disc underside
GAP = 0.3                                        # every running clearance
LIP_TOP = DISC_UNDER - GAP                       # 31.6 (same as v1 ring top)
LIP_T = 1.6
LIP_BOT = LIP_TOP - LIP_T                        # 30.0
TOOTH_T = 1.8
TOOTH_TOP = LIP_BOT - GAP                        # 29.7
TOOTH_BOT = TOOTH_TOP - TOOTH_T                  # 27.9

# --- radii -------------------------------------------------------------------
R_IN = t1.R_IN                 # 14.0
BAND_R = 17.3                  # band under the lip
LIP_R = 19.5                   # lip outer edge (static parts stay inside r 20)
TOOTH_IN = 17.8                # tooth inner edge (0.5 mm off the band)
WALL_IN, WALL_OUT = 20.0, 22.2 # hook wall, outside the lip
NOTCH_IN = 17.5                # notches remove the lip from here outward
NOTCH_CLEAR = 3.0              # deg, each side of a hook

# --- hooks (Swing frame angles, deg) -----------------------------------------
HOOKS = [(40.0, 25.0, "front"), (-40.0, 25.0, "front"),
         (160.0, 25.0, "back"), (200.0, 25.0, "back")]     # (centre, arc, group)
ASSY_YAW = -90.0               # the only yaw where hooks and notches line up
KEEP_OUT = 20.0                # firmware keeps the base this far from ASSY_YAW
YAW_MAX = 90.0                 # other end of the base travel


def sector(r0, r1, a0, a1, n=96):
    a = np.radians(np.linspace(a0, a1, n))
    outer = np.c_[r1 * np.cos(a), r1 * np.sin(a)]
    inner = np.c_[r0 * np.cos(a[::-1]), r0 * np.sin(a[::-1])]
    return Polygon(np.r_[outer, inner])


def ring(r0, r1):
    return Point(0, 0).buffer(r1, 256).difference(Point(0, 0).buffer(r0, 256))


def notches():
    return [(c + ASSY_YAW - (w / 2 + NOTCH_CLEAR), c + ASSY_YAW + (w / 2 + NOTCH_CLEAR))
            for c, w, _ in HOOKS]


def make_track():
    d, P = t1.parts_world()
    foot, servo = P["Foot_v2_wide"].mesh, P["servo_base"].mesh
    sv = servo.vertices
    r = np.hypot(sv[:, 0], sv[:, 1])
    case_top = sv[r > am.SG90["boss_r"] + 0.5][:, 2].max()
    bottom = case_top + t1.BAND_BOTTOM_CLEAR                       # 27.0
    sb = servo.bounds
    keep = box(sb[0][0], sb[0][1], sb[1][0], sb[1][1]).buffer(t1.SERVO_CLEAR, join_style=2)
    legs2d = ring(R_IN, t1.R_OUT).difference(unary_union([keep] + t1.LANE))
    legs2d = unary_union([g for g in getattr(legs2d, "geoms", [legs2d]) if g.area > 20])
    lip2d = ring(R_IN, LIP_R).difference(
        unary_union([sector(NOTCH_IN, LIP_R + 1, a0, a1) for a0, a1 in notches()]))
    parts = [t1.extrude(ring(R_IN, BAND_R), bottom, LIP_BOT + 0.01),
             t1.extrude(lip2d, LIP_BOT, LIP_TOP),
             t1.extrude(legs2d, am.FOOT_TOP - 0.6, bottom + 0.01)]
    track = trimesh.boolean.union(parts, engine="manifold")
    track = trimesh.boolean.difference([track, foot], engine="manifold")
    return track, P, bottom


def make_hooks():
    """Hooks in the Swing frame (z = 0 at the v2 disc underside, SWING_Z)."""
    z = lambda w: w - am.SWING_Z
    ms = []
    for c, w, _ in HOOKS:
        a0, a1 = c - w / 2, c + w / 2
        ms += [t1.extrude(sector(19.0, WALL_OUT, a0, a1), z(DISC_UNDER), 0.0),   # roof, ties into disc
               t1.extrude(sector(WALL_IN, WALL_OUT, a0, a1), z(TOOTH_BOT), z(DISC_UNDER) + 0.01),
               t1.extrude(sector(TOOTH_IN, WALL_OUT, a0, a1), z(TOOTH_BOT), z(TOOTH_TOP))]
    return trimesh.boolean.union(ms, engine="manifold")


def make_swing():
    v3 = trimesh.load(SWING_V3)
    return trimesh.boolean.union([v3, make_hooks()], engine="manifold")


def overlap(a, b):
    m = trimesh.boolean.intersection([a, b], engine="manifold")
    return 0.0 if len(m.faces) == 0 else m.volume


def swing_at(m, yaw, lift=0.0):
    m = m.copy()
    m.apply_transform(am.rz(yaw) @ am.tr(0, 0, am.SWING_Z + lift))
    return m


def engaged(yaw):
    """deg of tooth under the lip, per group, at this yaw."""
    res = 0.25
    ang = np.arange(0, 360, res)
    inside = lambda a0, a1: ((ang - a0) % 360) < ((a1 - a0) % 360)
    notch = np.zeros_like(ang, bool)
    for a0, a1 in notches():
        notch |= inside(a0, a1)
    out = {"front": 0.0, "back": 0.0}
    for c, w, g in HOOKS:
        out[g] += (inside(c + yaw - w / 2, c + yaw + w / 2) & ~notch).sum() * res
    return out


def checks(track, swing, P, bottom):
    foot, servo = P["Foot_v2_wide"].mesh, P["servo_base"].mesh
    print(f"  track: lip z {LIP_BOT:.1f}..{LIP_TOP:.1f} r {R_IN}..{LIP_R}, band r {R_IN}..{BAND_R} "
          f"z {bottom:.1f}..{LIP_BOT:.1f}, {track.volume * am.PLA_DENSITY:.1f} g solid, "
          f"watertight {track.is_watertight}")
    print(f"  swing v4: {swing.volume * am.PLA_DENSITY:.1f} g solid "
          f"(+{(swing.volume - trimesh.load(SWING_V3).volume) * am.PLA_DENSITY:.1f} g), "
          f"watertight {swing.is_watertight}")
    print(f"  notches (foot frame, deg): {[(round(a0 % 360), round(a1 % 360)) for a0, a1 in notches()]}")
    print(f"  track vs Foot_v2_wide {overlap(track, foot):.3f} mm^3, vs base SG90 {overlap(track, servo):.3f} mm^3")
    print(f"  hooks vs foot / SG90 (full turn, 15 deg): "
          f"{max(overlap(swing_at(make_hooks(), y), foot) + overlap(swing_at(make_hooks(), y), servo) for y in range(0, 360, 15)):.3f} mm^3")
    worst = max(overlap(track, swing_at(swing, y)) for y in range(0, 360, 5))
    print(f"  Swing v4 vs track, full turn (5 deg): {worst:.3f} mm^3")
    # other Swing-frame parts unchanged: only the hooks are new; check them against link 1
    hk = make_hooks()
    w1 = 0.0
    for sh in range(-10, 181, 5):   # below -10 link 1 already runs into the Swing disc itself
        T = am.link_transforms((0, sh, 0, 0))
        for p in P.values():
            if p.link == "link1":
                m = p.mesh.copy(); m.apply_transform(np.linalg.inv(T["swing"]) @ T["link1"])
                pts = np.r_[m.vertices, m.sample(20000)]     # supplied ArmSpring is not watertight
                w1 = max(w1, int(hk.contains(pts).sum()))
    print(f"  hooks vs link 1 (shoulder -10..180): {w1} link-1 points inside a hook")
    # fitting: straight drop at ASSY_YAW is free, at the home yaw it is blocked
    drop = lambda y: max(overlap(track, swing_at(swing, y, lift)) for lift in np.arange(0.0, 6.01, 0.5))
    print(f"  drop-in at yaw {ASSY_YAW:.0f} (assembly end): worst overlap {drop(ASSY_YAW):.3f} mm^3  (0 = goes in)")
    print(f"  drop-in at yaw 0 (home): worst overlap {drop(0):.1f} mm^3  (>0 = blocked)")
    # lock: lifting 1 mm is blocked across the working range
    lifts = [overlap(track, swing_at(swing, y, 1.0)) for y in range(int(ASSY_YAW + KEEP_OUT), int(YAW_MAX) + 1, 10)]
    print(f"  lift 1 mm, yaw {ASSY_YAW + KEEP_OUT:.0f}..{YAW_MAX:.0f}: min overlap {min(lifts):.1f} mm^3 (>0 = locked)")
    e = [engaged(y) for y in np.arange(ASSY_YAW + KEEP_OUT, YAW_MAX + 0.1, 1.0)]
    print(f"  tooth under the lip over the working range: front >= {min(x['front'] for x in e):.0f} deg, "
          f"back >= {min(x['back'] for x in e):.0f} deg (each hook {HOOKS[0][1]:.0f} deg)")


if __name__ == "__main__":
    track, P, bottom = make_track()
    swing = make_swing()
    track.export(OUT_TRACK)
    swing.export(OUT_SWING)
    print(f"wrote {OUT_TRACK.name}, {OUT_SWING.name}")
    checks(track, swing, P, bottom)
