# Swing support track (`SwingTrack_v1`)

> **Superseded (9 Dec 2026) by [`../twist_lock/`](../twist_lock/README.md):** `SwingTrack_v2_twistlock` + `Swing_v4_counterweight_twistlock`. v1 stops the Swing tipping down but not the far side lifting up (up to ~390 g pull on the horn screw with the arm folded over the back). v1's STL is now in `old_data/other_designs/superseded_parts/`. **Don't print from this folder.** It stays in `current_build/` only because `twist_lock/make_twist_lock.py` imports `make_swing_track.py` to build the v2 track's legs.

**Problem.** In D6 the whole arm is carried by the base servo. The arm, the Swing, the counterweight and the coins (about 150 g) hang on the SG90 horn and its small output shaft, which runs in a plastic bushing. When the arm reaches out or moves fast, the tipping moment (several kg·mm) bends that shaft. The Swing rocks, the horn works loose and the Swing comes off. The counterweight reduces the moment but can't remove it: it changes with every pose.

**Change.** A ring fixed to the wide foot, directly under the rim of the Swing disc, so the Swing bears on the **base** and the servo only has to **turn** it.

![sections](swing_track.png)

| | |
| --- | --- |
| Ring | r 14–19 mm, top 0.3 mm below the `Swing_v3` disc underside, underside 1 mm above the SG90 case |
| Legs | Two, at 50–158° and 202–342°. They keep out of the SG90 case and tabs (1 mm) and the base-wire lane. Their feet follow the foot's plate, cross arms and buttresses, so the part sits without rocking and the cross arms key it against turning |
| Load path | Arm leans → disc rim lands on the ring on that side → load goes into the foot. The horn screw only has to stop the opposite side lifting, which is a small axial pull and no bending. With light contact (below) the ring also carries the weight |
| Why it stays inside r 19 | The arm's wire bundle drops off the Swing's +x edge at r ≥ 20 and turns with it, so nothing static can stand outside the disc at that height |
| Works with | `Swing_v3_counterweight_hornlock` (its heights). The horn lock is still needed: it ties the Swing to the horn so the side opposite the contact can't lift |

**Checks** (`python3 make_swing_track.py`): 0.000 mm³ overlap with `Foot_v2_wide`, with the base SG90 envelope, and with every Swing part at 5° steps through a full turn. 0.00 mm² of its footprint in the base-wire lane. Watertight, about 10 g.

## Fitting

1. Base servo into the cradle and its two tab screws, as before.
2. Lower the track straight down over the servo until the legs sit on the foot, straddling the cross arms. It's held by the foot's shape and by the Swing pressing on it. A dab of hot glue is optional; it lets you lift it off later to change the servo.
3. **Set the contact.** Stick one layer of PTFE (plumber's) tape on the ring top. Fit the Swing (horn lock steps) and slide paper between disc and ring all round:
   - paper drags everywhere → good, light contact: the ring carries the weight;
   - the Swing lifts off the horn or binds → too high: remove the tape or sand the ring top;
   - big gap anywhere → add a second layer of tape.
4. Sweep the base slowly through its full range at the firmware's slowest speed. Watch the servo for buzzing or stalling. A small grease dab on the tape helps.

Friction cost with contact: about 150 g × μ 0.25 (PTFE) × 16.5 mm ≈ 0.6 kg·mm, about 3 % of SG90 stall torque.

## Print

Flipped (ring top on the bed, legs up), no supports, 4 perimeters. The ring top is the bearing surface: keep it clean and flat (no brim on it, no elephant's foot; chamfer the edge lightly if it has one).

## What to measure

- The real gap between the disc and the ring. It depends on the base servo and horn stack (model: Swing underside 33.7 mm above the table, `Swing_v3` disc underside 31.9 mm). If it's off by more than tape can fix, change `TRACK_GAP` or the height in `make_swing_track.py` and reprint.
- Base servo current with and without the track, the arm stretched out, for the report's before/after evidence.
