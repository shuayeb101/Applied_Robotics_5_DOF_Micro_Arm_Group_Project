"""Build an assembled STL of the arm the group is building: design D6
(spanner gripper v2 + swing counterweight + wide base, see current_build/spanner_build/
on the design branch), in a straight pose.

Pose: every pitch joint straight, arm laid out horizontally along +X, gripper at
a 13.5 mm gap. Units mm. World frame: origin on the table under the base axis,
+Z up, +X along the arm, +Y along the pitch axes.

Placement follows the group's own model (current_build/sim_model/arm_model.py), and
every step is also checked here against features in the STLs:
- Every arm link (ArmSpring, Arm, ArmFront) has a fork at its own x=0, z=8. The
  fork pivots on the output shaft of the servo carried by the previous part.
  Shafts: Swing (0, z=12.9), ArmSpring/Arm (x=49.5, z=8), all along +Y.
- Servo shaft = ear-hole midpoint + 5.5 mm (SG90). Ear holes 30.25/57.75 -> 49.5
  (Arm); -19.25/8.25 -> 0 (Swing, Foot).
- SG90 envelope: tab underside 15.9 above the case bottom, boss top 26.7, spline
  top 29.4. Arm cradle check: tab seat y=4.7 + 10.8 puts the boss top at y=15.5,
  which is the next fork's inner face.
- Swing underside 33.7 mm above the table (base servo + horn stack, arm_model.py).
- FrontPlate on the ArmFront face (x 43.3-45.3). The gripper servo goes through
  its window with its tabs on the plate's front face (x=45.3). The spanner STLs
  are drawn in that plate frame (FPS): FPS z=0 is the plate's front face.

Run: python3 build_assembly.py  (needs numpy only)
"""
import os, struct
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
# All 11 D6 parts, including the four supplied parts D6 uses unchanged
PARTS = os.path.join(HERE, '..', 'stl')
NEW = PARTS


def load(name, folder=PARTS):
    d = open(os.path.join(folder, name), 'rb').read()
    if d[:5] == b'solid' and b'facet' in d[:300]:
        v = [list(map(float, l.split()[1:4])) for l in d.decode().splitlines()
             if l.strip().startswith('vertex')]
        return np.array(v).reshape(-1, 3, 3)
    n = struct.unpack('<I', d[80:84])[0]
    a = np.frombuffer(d[84:84 + n * 50], dtype=np.dtype(
        [('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    return a['v'].astype(float)


def box(x0, x1, y0, y1, z0, z1):
    c = np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])
    f = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
         (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return c[np.array(f)]


def cyl(r, h, n=32):
    """Cylinder along +Z from z=0 to h, centred on the Z axis."""
    a = np.linspace(0, 2 * np.pi, n + 1)
    p = np.c_[r * np.cos(a), r * np.sin(a)]
    t = []
    for i in range(n):
        p0, p1 = p[i], p[i + 1]
        t += [[[0, 0, 0], [p1[0], p1[1], 0], [p0[0], p0[1], 0]],
              [[0, 0, h], [p0[0], p0[1], h], [p1[0], p1[1], h]],
              [[p0[0], p0[1], 0], [p1[0], p1[1], 0], [p1[0], p1[1], h]],
              [[p0[0], p0[1], 0], [p1[0], p1[1], h], [p0[0], p0[1], h]]]
    return np.array(t, float)


def sg90():
    """Simplified SG90 in servo frame: base at z=0, shaft on +Z at x=y=0,
    body extends towards -X (shaft is 5.5 mm off the body centre)."""
    cx = -5.5
    return np.concatenate([
        box(cx - 11.25, cx + 11.25, -5.9, 5.9, 0, 22.7),          # body
        box(cx - 16.1, cx + 16.1, -5.9, 5.9, 15.9, 18.4),          # ears
        cyl(5.9, 26.7 - 22.7) + [0, 0, 22.7],                      # top boss
        cyl(2.4, 29.4 - 26.7) + [0, 0, 26.7]])                             # spline


def place(t, R=np.eye(3), T=(0, 0, 0)):
    return t @ np.asarray(R, float).T + np.asarray(T, float)


# Rotations: each listed row is where the part's X, Y, Z axis goes in the world
R_SHAFT_Y = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]]).T  # servo +Z -> +Y, body -X -> -X

# Key positions (world)
SWING_Z = 33.7                  # swing underside above the table (arm_model.py)
SHOULDER0_Z = SWING_Z + 12.9    # Swing servo shaft (swing joint)
LINK_Z = SHOULDER0_Z - 8.0      # offset applied to every link (pivot at link z=8)
X_ARMSPRING, X_ARM, X_FRONT = 0.0, 49.5, 99.0

# Spanner gripper frame (FPS) -> ArmFront frame: FPS z -> +X (plate front face at
# x=45.3), FPS y -> +Y (minus 16.95), FPS x -> -Z (minus 2). Same as arm_model.py.
R_FPS = np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]]).T
T_FPS = np.array([43.3 + 2.0, -16.95, -2.0])
GAP = 13.5                      # jaw gap used for the TCP (spanner README default)
FIXED_FACE_Y = 10.75            # fixed (datum) jaw face, FPS y
TCP_FPS = np.array([-10.0, FIXED_FACE_Y + GAP / 2, 39.3])   # grasp centre (spanner README)
T_FPS_PT = np.array([-10.0, FIXED_FACE_Y, 39.3])            # same depth, on the fixed jaw face
JAW_TIP_FPS_Z = 46.3


def fps_to_world(p):
    F = np.array([X_FRONT, 0, LINK_Z])
    return np.asarray(p, float) @ R_FPS.T + T_FPS + F


def build():
    parts = {}
    parts['Foot_v2_wide'] = load('Foot_v2_wide.stl', NEW)
    parts['Servo_Base'] = place(sg90(), np.eye(3), (0, 0, 3.3))
    parts['SwingTrack_v2_twistlock'] = load('SwingTrack_v2_twistlock.stl', NEW)   # foot frame = world frame
    parts['Swing_v4_counterweight_twistlock'] = place(load('Swing_v4_counterweight_twistlock.stl', NEW), np.eye(3), (0, 0, SWING_Z))
    parts['Swing_v2_counterweight_lid'] = place(load('Swing_v2_counterweight_lid.stl', NEW), np.eye(3), (0, 0, SWING_Z + 2.5))
    parts['Servo_Swing'] = place(sg90(), R_SHAFT_Y, (0, -11.2, SHOULDER0_Z))
    parts['ArmSpring'] = place(load('ArmSpring.stl'), np.eye(3), (X_ARMSPRING, 0, LINK_Z))
    parts['Servo_Arm1'] = place(sg90(), R_SHAFT_Y, (X_ARMSPRING + 49.5, -11.2, LINK_Z + 8))
    parts['Arm'] = place(load('Arm.stl'), np.eye(3), (X_ARM, 0, LINK_Z))
    parts['Servo_Arm2'] = place(sg90(), R_SHAFT_Y, (X_ARM + 49.5, -11.2, LINK_Z + 8))
    parts['ArmFront'] = place(load('ArmFront.stl'), np.eye(3), (X_FRONT, 0, LINK_Z))
    # FrontPlate.stl is z 0..2; in FPS it sits at z -2..0
    parts['FrontPlate'] = fps_to_world(load('FrontPlate.stl') - [0, 0, 2.0])
    # gripper servo: shaft at FPS (-10, 22.85), tabs on the plate front face, body towards -FPS y
    sv = place(sg90(), np.array([[0, 1, 0], [-1, 0, 0], [0, 0, 1]]).T, (-10.0, 22.85, -15.9))
    parts['Servo_Gripper'] = fps_to_world(sv)
    for nm in ('GripperSpannerHead_v4', 'GripperSpannerSlider_v4', 'GripperSpannerJaw_v2',
               'GripperSpannerPinion_v4'):
        m = load(nm + '.stl', NEW)
        if nm == 'GripperSpannerJaw_v2':        # gripper v4: jaw sits 2 mm further in +x
            m = m + [2.0, 0, 0]
        parts[nm] = fps_to_world(m)
    return parts


def key_points():
    return {
        'base_axis': np.array([0, 0, 0.0]),
        'swing_axis': np.array([0, 0, SHOULDER0_Z]),
        'shoulder_O_arm1_axis': np.array([X_ARM, 0, LINK_Z + 8]),
        'elbow_E_arm2_axis': np.array([X_FRONT, 0, LINK_Z + 8]),
        'tool_T_fixed_jaw': fps_to_world(T_FPS_PT),
        'tcp_grasp_centre': fps_to_world(TCP_FPS),
        'jaw_tips': fps_to_world([-10.0, FIXED_FACE_Y, JAW_TIP_FPS_Z]),
    }


def write_stl(path, tris):
    tris = np.asarray(tris, np.float32)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
    rec = np.zeros(len(tris), dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    rec['n'], rec['v'] = n, tris
    with open(path, 'wb') as f:
        f.write(b'MicroArm D6 assembly (straight pose), mm'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        f.write(rec.tobytes())


if __name__ == '__main__':
    parts = build()
    write_stl(os.path.join(HERE, 'D6_assembly_straight.stl'), np.concatenate(list(parts.values())))
    k = key_points()
    for name, p in k.items():
        print(f'{name:22s} x={p[0]:7.2f} y={p[1]:6.2f} z={p[2]:6.2f}')
    O, E, T = k['shoulder_O_arm1_axis'], k['elbow_E_arm2_axis'], k['tool_T_fixed_jaw']
    print(f"L1 (O->E)            = {np.linalg.norm((E - O)[[0, 2]]):.1f} mm")
    print(f"L2 (E->T, in plane)  = {np.linalg.norm((T - E)[[0, 2]]):.1f} mm  (offset normal to link: {(T - E)[2]:+.1f} mm)")
    print(f"E->jaw tips          = {k['jaw_tips'][0] - E[0]:.1f} mm")
    print(f"Swing axis height    = {k['swing_axis'][2]:.1f} mm above table")
