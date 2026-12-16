# Swing counterweight (CAD change proposal)

> **Print `Swing_v4_counterweight_twistlock.stl` (v3 + twist-lock hooks, see [`../twist_lock/`](../twist_lock/README.md)).** v3 below is its source. **v3 (`Swing_v3_counterweight_hornlock.stl`, 9 Dec 2026):** On the build the counterweight Swing **came off the base servo**. v2 just sits on the horn: the Ø6 hub pocket under the disc is closed on top by the shoulder-bay floor, so the horn screw is hidden under the Swing, and nothing ties the Swing to the horn. The counterweight's moment (≈ 57 g at 52 mm) and the higher base inertia then lever it off.
>
> v3 (`make_swing_v3_hornlock.py`) is v2 with: (1) the disc thickened **1.8 mm downward** with a **+ horn recess** in it, so the horn keys in and its top stays at the old disc underside (Swing height, shoulder axis and every D6 dimension unchanged); (2) the horn fixed to the Swing with **2 × M2 × 6 self-tapping screws from below**; (3) a **Ø5 screwdriver hole** through the bay floor so the SG90 horn screw goes into the spline after the Swing is on; (4) the hub pocket opened from Ø6.0 to Ø7.9 (flaw log: the 6.0 seat was too small). `spanner_build/fit_check.py` passes with v3. Clearance under the disc extension: 1.9 mm to the top of the base servo's gear boss (the same level as the horn arms) and 12.7 mm to the wide Foot. v2 is kept in `old_data/other_designs/superseded_parts/` as v3's source.
>
> ![Swing v3 horn lock](swing_v3_hornlock.png)
>
> **The real fix for the load is the track under the disc rim, now [`SwingTrack_v2_twistlock`](../twist_lock/README.md) (v1 in `../swing_track/`)**: a ring on the base under the disc rim, so the base carries the arm and the base servo only turns it. The horn lock keeps the Swing tied to the horn so it can't lift on the far side.
>
> **Fitting v3:** (a) push the horn into the recess, drill Ø1.5 pilots ~5 mm deep through two opposite arm holes, open those horn holes to Ø2.0, and screw the horn on from below; (b) base servo to neutral, lower Swing + horn onto the spline, front arrow forward; (c) drive the SG90 horn screw into the spline down through the Ø5 hole in the bay floor; (d) then fit the shoulder servo. Clear any support out of the recess first.

**Problem:** the foot is a light 110 mm "+" shape. With the arm stretched out, especially toward a gap between two foot arms where the support edge is only ~39 mm from the yaw axis, the arm's weight can tip the whole robot forward. It also puts a large side load on the base SG90's output shaft.

**Change:** `Swing_v2_counterweight.stl` is the baseline `Swing.stl` with a weight pocket fused on **behind** the arm (−x, 52 mm from the yaw axis). The Swing is the part the base servo rotates, so the weight turns with it. Whichever way the arm swivels, the weight always points the opposite way. No extra mechanism or servo is needed.

![preview](preview.png)

## Parts and hardware

| Item | Notes |
| --- | --- |
| `current_build/stl/Swing_v3_counterweight_hornlock.stl` | Replaces `Swing.stl` (and v2). Print with the disc face down; the pocket hangs below it, so support it from the build plate. Keep support out of the horn recess. |
| 2 × M2 × 6 self-tapping screws | Horn to Swing (v3 horn lock). |
| `current_build/stl/Swing_v2_counterweight_lid.stl` | 1.5 mm lid. Print flat. |
| 7 × UK 2p coins (≈ 50 g) | 25.9 mm coins in a 26.6 mm bore. Fill the 1.3 mm gap with a paper or felt shim so they don't rattle. Any ~50 g of dense filler works: M8 nuts, steel BBs, a lead-free fishing weight. |
| M3 × 10 self-tapping screw | Holds the lid (2.6 mm pilot hole in a boss). Unscrew and lift the lid to change the weight. The Ø10 hole in the floor lets you push the coins out. |

## Clearances checked against the STLs

- **Arm:** the top of the pocket and lid is at z = 4 mm (swing frame), the same height as the original tail tab. The arm's shoulder boss bottoms out at about z = 5 mm even when tilted fully back, so it passes over.
- **Foot post:** the pocket hangs 14.5 mm below the swing disc, at radius 36.5–67.5 mm. The static foot post reaches only r ≈ 23.4 mm, and the swing sits about 10 mm above the post top, so the foot's 3 mm cross arms are well below it. The stiffening ribs start at r = 24 mm.
- **Tail tab:** the original tab (y 16–19 mm) is kept. The pocket clears it by at least 2 mm.
- **To check on the real build:** cable routing from the arm servos down past the swing, and the swing height above the foot post (assumed ≥ 8 mm).

## Sizing (`counterweight_calc.py`)

The masses in the script are **estimates** (STL volumes and 9 g SG90s). Weigh the real parts and edit the list. With the estimates:

| Case | Without counterweight | With 7 × 2p |
| --- | --- | --- |
| Forward tip margin (arm out, diagonal) | −2195 g·mm → **tips over** | +2922 g·mm → stable |
| Backward tip margin (arm tucked) | — | +3364 g·mm → stable |
| Side moment on base servo shaft, arm out | 5695 g·mm | 2788 g·mm |

- About 3 coins is the minimum to stop forward tipping.
- About 54 g balances the servo shaft best across the range between arm out and arm tucked.
- **Trade-off:** yaw inertia rises by about 21 %, so the base accelerates more slowly. Keep the base speed limit, or retune it in the SPD tests. Total added mass is about 57 g.
- This balances the base. It does **not** reduce shoulder-servo torque, which would need a counterweight or spring on link 1 itself.

## Regenerate

```
pip install trimesh manifold3d
python3 current_build/counterweight/make_swing_counterweight.py   # rebuild STLs (parameters at the top)
python3 current_build/counterweight/counterweight_calc.py         # re-run sizing with measured masses
```

The design is AI-assisted (Claude Code). Disclose this in the report per the brief.
