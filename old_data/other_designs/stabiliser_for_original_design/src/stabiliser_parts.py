"""OLD DATA: made for the original design, not D6. Do not print.

Generate the base-stabiliser and gripper-retention parts for the micro arm.

Run from the repository root:

    pip install trimesh manifold3d shapely scipy networkx
    python old_data/other_designs/stabiliser_for_original_design/src/stabiliser_parts.py

Writes STLs to ../stl/. The supplied parts in old_data/original_design/3d_models/ are only
read, never changed. All dimensions are in mm. Change the parameters below and
re-run to regenerate.

Parts
-----
BasePlate_v1        Heavy plate the Foot drops into (2 mm recess), M3 nut traps.
FootClamp_v1        Strap screwed over each Foot leg (print 4).
SwingSupport_v1     Arc pad under the Swing disc rim (print 2). Stops the arm
                    tipping and levering the Swing off the base servo spline.
Swing_v2_horn-recess  Swing with a recess under the disc so the SG90 horn keys in
                    and can be screwed to it, instead of resting on the spline.
GripperRack_v2_thick-neck  Rack with the T-tab neck 1.0 -> 1.2 mm (less wobble
                    in the 1.4 mm finger slot). Print 2 (top and bottom are the
                    same part).
GripperLockKey_v1   Plug for the wide half of the finger keyhole, fitted after the
                    rack T-tab has been slid into the narrow slot, so the tab
                    cannot slide back out. Print 2 (+ spares).
"""
from pathlib import Path

import numpy as np
import trimesh
from shapely.geometry import Point, Polygon, box
from shapely.ops import unary_union

ROOT = Path(__file__).resolve().parents[3]
BASE = ROOT / "old_data" / "original_design" / "3d_models"
OUT = Path(__file__).resolve().parents[1] / "stl"

# ---------------------------------------------------------------- parameters
FIT = 0.3                  # clearance around printed mating parts
PLATE = 160.0              # base plate side
PLATE_T = 6.0              # base plate thickness (print 100 % infill for mass)
FOOT_RECESS = 2.0          # depth the Foot legs sink into the plate (legs are 3 mm)
CORNER_HOLE = 4.5          # screw / clamp holes to fix the plate to a board
CORNER_INSET = 10.0
COIN_POCKET_D = 26.5       # optional ballast pockets (2p coins, M10 washers ...)
COIN_POCKET_T = 3.0
M3_CLEAR = 3.4
M3_NUT_AF = 5.5            # across flats
M3_NUT_DEPTH = 2.6
CLAMP_R = 40.0             # distance of foot clamps from the centre
CLAMP_SCREW_OFFSET = 11.0  # screw offset either side of the leg centreline

# Height of the UNDERSIDE of the Swing disc above the BOTTOM of the Foot, measured
# with Swing_v2 and its horn fitted, base servo at 90 deg. ESTIMATE from SG90
# datasheet values: MEASURE WITH CALIPERS AND CHANGE THIS before printing the pads.
DISC_UNDERSIDE_H = 30.0
PAD_GAP = 0.4              # pads sit just below the disc: no rubbing in normal use
PAD_R_IN, PAD_R_OUT = 15.5, 19.5
PAD_HALF_ANGLE = 35.0      # pad spans +/- this about the +Y axis
PAD_FLANGE_R_IN, PAD_FLANGE_R_OUT = 12.0, 31.0
PAD_FLANGE_T = 3.0
PAD_SCREW_R = 25.5
PAD_SCREW_ANGLE = 24.0
LEG_W = 10.0               # Foot leg width
FOOT_LEG_T = 3.0           # Foot leg thickness

# SG90 double-arm horn (the long two-sided one in the servo bag)
HORN_HUB_D = 7.6
HORN_ROOT_W = 6.4
HORN_TIP_W = 4.4
HORN_TIP_R = 16.0          # centre of the round tip from the shaft axis
HORN_RECESS = 1.8

# Gripper finger keyhole, measured from GripperLeft.stl (side wall y = 0..1.5):
#   narrow slot  x 19.5..23.2  z 3.0..4.4
#   wide opening x 23.5..27.4  z 2.0..6.4   (0.3 mm web between them)
KEY_W, KEY_H = 3.9 - 0.2, 4.4 - 0.2       # 0.1 mm clearance per side
KEY_DEPTH = 3.0            # 1.5 mm wall + 1.5 mm inside the finger
KEY_CAP_T = 0.6
NECK_W_NEW = 1.2           # rack T-tab neck (was 1.0)


# ---------------------------------------------------------------- helpers
def extrude(poly, h, z0=0.0):
    m = trimesh.creation.extrude_polygon(poly, h)
    m.apply_translation([0, 0, z0])
    return m


def cyl(d, h, x=0.0, y=0.0, z0=0.0, sections=48):
    m = trimesh.creation.cylinder(radius=d / 2, height=h, sections=sections)
    m.apply_translation([x, y, z0 + h / 2])
    return m


def hexprism(af, h, x, y, z0):
    r = af / np.sqrt(3)
    pts = [(x + r * np.cos(np.radians(a)), y + r * np.sin(np.radians(a))) for a in range(0, 360, 60)]
    return extrude(Polygon(pts), h, z0)


def union(*ms):
    return trimesh.boolean.union(list(ms), engine="manifold")


def diff(a, *bs):
    return trimesh.boolean.difference([a, *bs], engine="manifold")


def sector(r_in, r_out, a_from, a_to, n=64):
    a = np.radians(np.linspace(a_from, a_to, n))
    outer = [(r_out * np.cos(t), r_out * np.sin(t)) for t in a]
    inner = [(r_in * np.cos(t), r_in * np.sin(t)) for t in a[::-1]]
    return Polygon(outer + inner)


def foot_outline():
    """Footprint of the supplied Foot (cross of 10 mm legs + servo frame)."""
    foot = trimesh.load(BASE / "Foot.stl")
    sec = foot.section(plane_origin=[0, 0, 0.5], plane_normal=[0, 0, 1])
    paths, _ = sec.to_2D(to_2D=np.eye(4))
    return unary_union(list(paths.polygons_full))


def rotz(m, deg):
    m = m.copy()
    m.apply_transform(trimesh.transformations.rotation_matrix(np.radians(deg), [0, 0, 1]))
    return m


# ---------------------------------------------------------------- base parts
def clamp_screw_xy():
    pts = []
    for ang in (0, 90, 180, 270):
        t = np.radians(ang)
        c = np.array([CLAMP_R * np.cos(t), CLAMP_R * np.sin(t)])
        n = np.array([-np.sin(t), np.cos(t)])
        pts += [tuple(c + CLAMP_SCREW_OFFSET * n), tuple(c - CLAMP_SCREW_OFFSET * n)]
    return pts


def pad_screw_xy():
    pts = []
    for side in (1, -1):                       # pad on +Y and on -Y
        for s in (1, -1):
            a = np.radians(90 * side + s * PAD_SCREW_ANGLE)
            pts.append((PAD_SCREW_R * np.cos(a), PAD_SCREW_R * np.sin(a)))
    return pts


def base_plate():
    h = PLATE / 2
    plate = extrude(box(-h, -h, h, h), PLATE_T)
    recess = extrude(foot_outline().buffer(FIT, join_style=2), FOOT_RECESS + 1, PLATE_T - FOOT_RECESS)
    cuts = [recess]
    for sx in (1, -1):
        for sy in (1, -1):
            c = h - CORNER_INSET
            cuts.append(cyl(CORNER_HOLE, PLATE_T + 2, sx * c, sy * c, -1))
            p = 48.0
            cuts.append(cyl(COIN_POCKET_D, COIN_POCKET_T + 1, sx * p, sy * p, PLATE_T - COIN_POCKET_T))
    for x, y in clamp_screw_xy() + pad_screw_xy():
        cuts.append(cyl(M3_CLEAR, PLATE_T + 2, x, y, -1))
        cuts.append(hexprism(M3_NUT_AF + 0.3, M3_NUT_DEPTH, x, y, -0.01))
    return diff(plate, *cuts)


def foot_clamp():
    L, W, T = 2 * CLAMP_SCREW_OFFSET + 8, 8.0, 3.5
    strap = extrude(box(-L / 2, -W / 2, L / 2, W / 2), T)
    # channel over the leg: leg stands 1 mm proud of the plate; channel 0.8 deep
    # so the strap ends stay 0.2 mm off the plate and the screws clamp the leg.
    channel = extrude(box(-(LEG_W + 0.6) / 2, -W, (LEG_W + 0.6) / 2, W), 0.8, -0.01)
    holes = [cyl(M3_CLEAR, T + 2, s * CLAMP_SCREW_OFFSET, 0, -1) for s in (1, -1)]
    return diff(strap, channel, *holes)


def swing_support():
    """One arc pad, modelled on the +Y side, plate top at z = 0."""
    pad_top = DISC_UNDERSIDE_H - FOOT_RECESS - PAD_GAP
    a0, a1 = 90 - PAD_HALF_ANGLE, 90 + PAD_HALF_ANGLE
    wall = extrude(sector(PAD_R_IN, PAD_R_OUT, a0, a1), pad_top)
    flange = extrude(sector(PAD_FLANGE_R_IN, PAD_FLANGE_R_OUT, a0 - 5, a1 + 5), PAD_FLANGE_T)
    # outer fillet ring stiffens the wall-to-flange joint
    fillet = extrude(sector(PAD_R_IN, PAD_R_OUT + 3, a0, a1), 6)
    body = union(wall, flange, fillet)
    # leg tunnel: the Foot leg along Y passes under the pad
    leg_proud = FOOT_LEG_T - FOOT_RECESS
    tunnel = extrude(box(-(LEG_W / 2 + FIT + 0.2), 0, LEG_W / 2 + FIT + 0.2, 40),
                     1 + leg_proud + FIT + 0.5, -1)
    holes = []
    for s in (1, -1):
        a = np.radians(90 + s * PAD_SCREW_ANGLE)
        x, y = PAD_SCREW_R * np.cos(a), PAD_SCREW_R * np.sin(a)
        holes.append(cyl(M3_CLEAR, 40, x, y, -1))
        holes.append(cyl(6.5, 40, x, y, PAD_FLANGE_T))        # screw-head clearance
    return diff(body, tunnel, *holes)


def horn_recess_outline():
    def arm(sign):
        x1 = sign * HORN_TIP_R
        return Polygon([(0, HORN_ROOT_W / 2), (x1, HORN_TIP_W / 2),
                        (x1, -HORN_TIP_W / 2), (0, -HORN_ROOT_W / 2)])
    shapes = [Point(0, 0).buffer(HORN_HUB_D / 2, 64), arm(1), arm(-1),
              Point(HORN_TIP_R, 0).buffer(HORN_TIP_W / 2, 32),
              Point(-HORN_TIP_R, 0).buffer(HORN_TIP_W / 2, 32)]
    return unary_union(shapes).buffer(FIT / 2)


def swing_v2():
    swing = trimesh.load(BASE / "Swing.stl")
    recess = extrude(horn_recess_outline(), HORN_RECESS + 1, -1)
    return diff(swing, recess)


# ---------------------------------------------------------------- gripper parts
def rack_v2():
    rack = trimesh.load(BASE / "GripperRackTop.stl")
    neck = extrude(box(-2.4, 4.5 - NECK_W_NEW / 2, 0.05, 4.5 + NECK_W_NEW / 2), 3.5)
    return union(rack, neck)


def lock_key():
    """Printed cap-down. Local x = finger x, local y = finger z, z = into the finger."""
    body = extrude(box(0, 0, KEY_W, KEY_H), KEY_DEPTH + KEY_CAP_T)
    # cap grows towards +x / +-z only, so it never sits over the rack (finger x < 23.2)
    cap = extrude(box(-0.2, -0.8, KEY_W + 1.6, KEY_H + 0.8), KEY_CAP_T)
    return union(body, cap)


# ---------------------------------------------------------------- checks
def overlap(a, b):
    m = trimesh.boolean.intersection([a, b], engine="manifold")
    return 0.0 if len(m.faces) == 0 else m.volume


def finger_fit_check():
    """Place rack_v2 and the key in the finger's frame and report overlaps."""
    finger = trimesh.load(BASE / "GripperLeft.stl")
    rack = rack_v2()
    # rack_x -> -finger_y, rack_y -> -finger_z, rack_z -> finger_x  (proper rotation)
    T = np.array([[0, 0, 1, 19.6], [-1, 0, 0, -0.9], [0, -1, 0, 8.2], [0, 0, 0, 1]], float)
    rack.apply_transform(T)
    key = lock_key()
    # key local (x, y, z) -> finger (x + 23.6, z - cap_t, y + 2.1); the key is
    # symmetric, so the mirror in this placement does not matter for the check
    K = np.array([[1, 0, 0, 23.6], [0, 0, 1, -KEY_CAP_T], [0, 1, 0, 2.1], [0, 0, 0, 1]], float)
    key.apply_transform(K)
    inter = overlap
    print(f"  rack_v2 / finger overlap : {inter(rack, finger):.3f} mm^3")
    print(f"  key / finger overlap     : {inter(key, finger):.3f} mm^3")
    print(f"  key / rack overlap       : {inter(key, rack):.3f} mm^3")
    # slide test: rack moved +x (towards the wide opening) must now hit the key
    slid = rack.copy(); slid.apply_translation([1.0, 0, 0])
    print(f"  rack slid 1 mm to release, overlap with key: {inter(slid, key):.2f} mm^3 (>0 = blocked)")
    return finger, rack, key


def base_fit_check(plate, pad):
    foot = trimesh.load(BASE / "Foot.stl")
    foot.apply_translation([0, 0, PLATE_T - FOOT_RECESS])
    pads = []
    for ang in (0, 180):
        p = rotz(pad, ang); p.apply_translation([0, 0, PLATE_T]); pads.append(p)
    swing = swing_v2(); swing.apply_translation([0, 0, PLATE_T - FOOT_RECESS + DISC_UNDERSIDE_H])
    inter = overlap
    for i, p in enumerate(pads):
        print(f"  pad {i} / foot overlap   : {inter(p, foot):.3f} mm^3")
        print(f"  pad {i} / plate overlap  : {inter(p, plate):.3f} mm^3")
        print(f"  pad {i} / swing overlap  : {inter(p, swing):.3f} mm^3")
    print(f"  foot / plate overlap     : {inter(foot, plate):.3f} mm^3")
    return foot, pads, swing


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    parts = {
        "BasePlate_v1": base_plate(),
        "FootClamp_v1_print4": foot_clamp(),
        "SwingSupport_v1_print2": swing_support(),
        "Swing_v2_horn-recess": swing_v2(),
        "GripperRack_v2_thick-neck_print2": rack_v2(),
        "GripperLockKey_v1_print2": lock_key(),
    }
    for name, m in parts.items():
        m.export(OUT / f"{name}.stl")
        print(f"{name:36s} {m.extents.round(1)}  watertight={m.is_watertight}  "
              f"~{m.volume * 1.24e-3:.1f} g PLA solid")
    print("Base fit check:")
    base_fit_check(parts["BasePlate_v1"], parts["SwingSupport_v1_print2"])
    print("Gripper fit check:")
    finger_fit_check()


if __name__ == "__main__":
    main()
