"""Build an assembled STL of the 5-DOF micro arm from the supplied part STLs.

Pose: all joints straight, arm laid out horizontally along +X (the same pose as
the Fusion 360 "Micro Robot V2 v2" screenshot in the case-study brief), gripper
closed. Units mm. World frame: origin on the table under the base axis,
+Z up, +X along the arm, +Y along the shoulder/elbow axes.

How each part is placed (all values come from features measured in the STLs):
- Every arm link (ArmSpring, Arm, ArmFront) has a fork at its own x=0, z=8.
  The fork pivots on the output shaft of the servo carried by the previous
  part, so the next link's (0, 8) is placed on that shaft. Shaft positions:
  Swing (0, z=12.9), ArmSpring/Arm (x=49.5, z=8), all pointing +Y.
- Servo shaft = ear-hole midpoint + 5.5 mm, the SG90 shaft offset. Check:
  ear holes 30.25/57.75 -> 49.5 (Arm); -19.25/8.25 -> 0 (Swing, Foot).
- SG90 envelope used: body 22.5 x 11.8 x 22.7, ear seat 15.9 above the base,
  top boss to 26.7, spline to 29.7. Check: the ear plate top (y=4.7) + 10.8 puts
  the boss top at y=15.5, exactly the next fork's inner face (y=15.5).
- FrontPlate (2 mm) sits between the ArmFront face (x=43.3) and the gripper
  servo ears: 43.3 + 2 + ... puts the servo base at x=29.4, against the cradle
  floor (x=29.0). In the Arm cradle the same 15.9 mm gives a base at y=-11.2
  against its floor (-11.5).
- Fingers slide on the FrontPlate: the 2.4 mm notches in each finger's C-frame,
  20.4 mm apart, ride on the plate's 2 mm thick, 20 mm tall edges. This locates
  the finger along the arm to about +/-0.3 mm, independent of the servo model.
- Gear on the gripper-servo spline; racks mesh above and below it. Each rack's
  hook is locked in the keyhole slot in a finger's top wall.

Run: python3 build_assembly.py  (needs numpy only)
"""
import os, struct
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PARTS = os.path.join(HERE, '..', '..', '00_baseline', '3d_models')


def load(name):
    d = open(os.path.join(PARTS, name), 'rb').read()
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
        cyl(2.4, 3.0) + [0, 0, 26.7]])                             # spline


def place(t, R=np.eye(3), T=(0, 0, 0)):
    return t @ np.asarray(R, float).T + np.asarray(T, float)


def Rx180():
    return np.diag([1, -1, -1])


# Rotations: each listed row is where the part's X, Y, Z axis goes in the world
R_SHAFT_Y = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]]).T  # servo +Z -> +Y, body -X -> -X
R_SHAFT_X = np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]]).T # servo +Z -> +X, body -X -> +Y
R_PLATE = np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]]).T    # plate z(thick)->X, y->Y, x->-Z
R_RACK = np.array([[0, 0, -1], [0, 1, 0], [1, 0, 0]]).T     # rack x(teeth)->-Z, y->Y, z->X
R_FINGER = np.array([[-1, 0, 0], [0, 0, -1], [0, -1, 0]]).T # finger x->-X, y->-Z, z->-Y

# Key positions (world)
SWING_Z = 3.3 + 26.7            # base servo boss top (servo base on Foot floor 3.0 + ear seat)
SHOULDER0_Z = SWING_Z + 12.9    # Swing servo shaft (Swing joint)
LINK_Z = SHOULDER0_Z - 8.0      # offset applied to every link (pivot at link z=8)
X_ARMSPRING, X_ARM, X_FRONT = 0.0, 49.5, 99.0

# Gripper, in ArmFront coordinates
SERVO_G_BASE = 43.3 + 2.0 - 15.9   # 29.4: plate (2 mm) between face and servo ears
YS = 0.55 - 5.5                    # gripper servo shaft lateral position (shaft side not
                                   # fixed by the STLs; it does not affect L2)
# Fingers: each finger has a notch at x 35.6-38 (2.4 mm) in both arms of its "C",
# 20.4 mm apart (y 1.6 and 22.0). They slide on the 2 mm x 20 mm FrontPlate edges,
# so the plate (x 43.3-45.3, z -2..18) locates the finger: notch centre 36.8 on
# plate centre 44.3, top notch on plate top edge z=18.
FINGER_X0 = 44.3 + 36.8            # 81.1: world x of finger x=0 (fingertip front)
FINGER_ZTOP = 19.8                 # finger y=0 face; finger centre (y=11.8) lands on z=8
# Racks: the hook neck sits in the narrow keyhole slot of the finger (x 19.5-23.2),
# with the hook head locked above the finger's top wall.
RACK_XC = FINGER_X0 - 21.35        # 59.75
GEAR_X0 = RACK_XC - 1.5            # gear (3 mm) centred on the rack thickness
RACK_TOP_Z0 = 17.4                 # rack back face; neck straddles the finger top wall
RACK_Y0 = 8.2                      # rack y of the gear centre (hook centred on slot)
T_FX, T_FY = 4.5, 11.8             # chosen tool point: centre of fixed-finger tip pad


def build():
    parts = {}
    parts['Foot'] = load('Foot.stl')
    parts['Servo_Base'] = place(sg90(), np.eye(3), (0, 0, 3.3))
    parts['Swing'] = place(load('Swing.stl'), np.eye(3), (0, 0, SWING_Z))
    parts['Servo_Swing'] = place(sg90(), R_SHAFT_Y, (0, -11.2, SHOULDER0_Z))
    parts['ArmSpring'] = place(load('ArmSpring.stl'), np.eye(3), (X_ARMSPRING, 0, LINK_Z))
    parts['Servo_Arm1'] = place(sg90(), R_SHAFT_Y, (X_ARMSPRING + 49.5, -11.2, LINK_Z + 8))
    parts['Arm'] = place(load('Arm.stl'), np.eye(3), (X_ARM, 0, LINK_Z))
    parts['Servo_Arm2'] = place(sg90(), R_SHAFT_Y, (X_ARM + 49.5, -11.2, LINK_Z + 8))
    parts['ArmFront'] = place(load('ArmFront.stl'), np.eye(3), (X_FRONT, 0, LINK_Z))
    F = np.array([X_FRONT, 0, LINK_Z])           # ArmFront frame -> world
    parts['FrontPlate'] = place(load('FrontPlate.stl'), R_PLATE, F + (43.3, -16.9, -2.0))
    parts['Servo_Gripper'] = place(sg90(), R_SHAFT_X, F + (SERVO_G_BASE, YS, 8))
    gear = place(load('GripperGear.stl'), np.array([[0, 1, 0], [0, 0, 1], [1, 0, 0]]).T,
                 F + (GEAR_X0, YS, 8))
    parts['GripperGear'] = gear
    rack_top = place(load('GripperRackTop.stl'), R_RACK, F + (RACK_XC - 1.75, YS - RACK_Y0, RACK_TOP_Z0))
    parts['GripperRackTop'] = rack_top
    finger_l = place(load('GripperLeft.stl'), R_FINGER, F + (FINGER_X0, YS, FINGER_ZTOP))
    parts['GripperLeft'] = finger_l
    # opposite rack + finger: 180 deg about the gear axis (line y=YS, z=8 in ArmFront)
    axis = F + (0, YS, 8)
    def flip(t):
        return place(t - axis, Rx180()) + axis
    parts['GripperRackBottom'] = flip(place(load('GripperRackBottom.stl'), R_RACK,
                                            F + (RACK_XC - 1.75, YS - RACK_Y0, RACK_TOP_Z0)))
    parts['GripperRight'] = flip(place(load('GripperRight.stl'), R_FINGER,
                                       F + (FINGER_X0, YS, FINGER_ZTOP)))
    return parts


def key_points():
    F = np.array([X_FRONT, 0, LINK_Z])
    return {
        'base_axis': np.array([0, 0, 0.0]),
        'swing_axis': np.array([0, 0, SHOULDER0_Z]),
        'shoulder_O_arm1_axis': np.array([X_ARM, 0, LINK_Z + 8]),
        'elbow_E_arm2_axis': np.array([X_FRONT, 0, LINK_Z + 8]),
        'tool_T_fixed_finger_pad': F + (FINGER_X0 - T_FX, YS, FINGER_ZTOP - T_FY),
        'fingertip_front': F + (FINGER_X0, YS, FINGER_ZTOP - T_FY),
    }


def write_stl(path, tris):
    tris = np.asarray(tris, np.float32)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.linalg.norm(n, axis=1)[:, None] + 1e-12
    rec = np.zeros(len(tris), dtype=np.dtype([('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]))
    rec['n'], rec['v'] = n, tris
    with open(path, 'wb') as f:
        f.write(b'MicroArm assembly (straight pose), mm'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        f.write(rec.tobytes())


if __name__ == '__main__':
    parts = build()
    write_stl(os.path.join(HERE, 'MicroArm_assembly_straight.stl'), np.concatenate(list(parts.values())))
    k = key_points()
    for name, p in k.items():
        print(f'{name:28s} x={p[0]:7.2f} y={p[1]:6.2f} z={p[2]:6.2f}')
    O, E, T = k['shoulder_O_arm1_axis'], k['elbow_E_arm2_axis'], k['tool_T_fixed_finger_pad']
    print(f"L1 (O->E)            = {np.linalg.norm((E - O)[[0, 2]]):.1f} mm")
    print(f"L2 (E->T, in plane)  = {np.linalg.norm((T - E)[[0, 2]]):.1f} mm  (offset normal to link: {(T - E)[2]:+.1f} mm)")
    print(f"E->fingertip front   = {k['fingertip_front'][0] - E[0]:.1f} mm")
    print(f"Swing axis height    = {k['swing_axis'][2]:.1f} mm above table")
